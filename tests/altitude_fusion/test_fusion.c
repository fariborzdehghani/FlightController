#include "AltitudeFusion.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define G 9.80665f
#define DEG 0.01745329252f
#define CHECK(condition) do { if (!(condition)) { \
  fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); exit(EXIT_FAILURE); \
} } while (0)

static AltitudeFusionImu_t Imu(uint32_t tick, float acceleration)
{
  return (AltitudeFusionImu_t){
    .timestamp_ms = tick, .sequence = tick, .az_ms2 = G + acceleration,
    .valid = true, .stationary = acceleration == 0.0f
  };
}

static void Start(AltitudeFusion_t *f, uint32_t tick, bool calibrate, bool bmp)
{
  AltitudeFusion_Reset(f);
  for (unsigned i = 80U; i > 0U; --i)
  {
    uint32_t time = tick - 10U * i;
    if (calibrate)
    {
      const AltitudeFusionImu_t sample = Imu(time, 0.0f);
      AltitudeFusion_PreflightImu(f, &sample);
    }
    if (bmp && i % 10U == 0U)
      AltitudeFusion_PreflightBmp(f, i == 50U ? 25.0f : 5.0f, time);
  }
  AltitudeFusion_Arm(f, tick, 0.04f, true);
  AltitudeFusion_BeginFlight(f, tick);
}

static void Predict(AltitudeFusion_t *f, uint32_t time, float acceleration)
{
  const AltitudeFusionImu_t imu = Imu(time, acceleration);
  AltitudeFusion_Predict(f, time, &imu);
}

/* Verify PSD directly with a Cholesky factor, allowing float round-off. */
static void CheckCovariance(const AltitudeFusion_t *f)
{
  float l[ALTITUDE_FUSION_STATE_COUNT][ALTITUDE_FUSION_STATE_COUNT] = {{0}};
  for (unsigned i = 0U; i < ALTITUDE_FUSION_STATE_COUNT; ++i)
  {
    for (unsigned j = 0U; j <= i; ++j)
    {
      CHECK(f->covariance[i][j] == f->covariance[j][i]);
      float a = f->covariance[i][j];
      for (unsigned k = 0U; k < j; ++k) a -= l[i][k] * l[j][k];
      if (i == j)
      {
        CHECK(a >= -1e-6f);
        l[i][i] = sqrtf(fmaxf(a, 1e-10f));
      }
      else l[i][j] = a / l[j][j];
    }
  }
}

static void TestProjection(void)
{
  AltitudeFusionImu_t imu = Imu(0U, 0.0f);
  CHECK(fabsf(AltitudeFusion_ProjectAcceleration(&imu)) < 1e-5f);
  imu.pitch_deg = 23.0f;
  imu.roll_deg = -33.0f;
  imu.ax_ms2 = -G * cosf(imu.pitch_deg * DEG) * sinf(imu.roll_deg * DEG);
  imu.ay_ms2 = G * sinf(imu.pitch_deg * DEG);
  imu.az_ms2 = G * cosf(imu.pitch_deg * DEG) * cosf(imu.roll_deg * DEG);
  CHECK(fabsf(AltitudeFusion_ProjectAcceleration(&imu)) < 1e-5f);
}

static void TestArmedWait(void)
{
  AltitudeFusion_t f;
  AltitudeFusion_Reset(&f);
  AltitudeFusion_Arm(&f, 100U, 0.04f, true);
  Predict(&f, 1000U, 1.0f);
  AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, 1000U, true);
  CHECK(AltitudeFusion_GetEstimate(&f, false).status == ALTITUDE_FUSION_ACQUIRING);
  CHECK(!AltitudeFusion_GetEstimate(&f, false).height_valid);
  CHECK(!AltitudeFusion_GetEstimate(&f, false).velocity_valid);
  CHECK(f.sonar_candidates == 0U && f.state[0] == 0.0f);
  AltitudeFusion_BeginFlight(&f, 4000U);
  Predict(&f, 4010U, 0.0f);
  CHECK(AltitudeFusion_GetEstimate(&f, false).status == ALTITUDE_FUSION_ACQUIRING);
  AltitudeFusion_BeginFlight(&f, 4100U);
  CHECK(f.flight_started_ms == 4000U && fabsf(f.offset_m - 0.04f) < 1e-6f);
}

static void TestFlight(void)
{
  AltitudeFusion_t f;
  Start(&f, 1000U, true, true);
  CHECK(fabsf(f.baro_reference - 5.0f) < 1e-6f);

  float h = 0.0f, v = 0.0f, worst_error = 0.0f, worst_speed_error = 0.0f;
  for (uint32_t t = 10U; t <= 3800U; t += 10U)
  {
    const float accel = t <= 400U ? 0.0f : t <= 900U ? 2.4f : t <= 1400U ? -2.4f :
        t <= 2200U ? 0.0f : t <= 2700U ? -2.4f : t <= 3200U ? 2.4f : 0.0f;
    h += 0.01f * v + 0.00005f * accel;
    v += 0.01f * accel;
    const uint32_t now = 1000U + t;
    Predict(&f, now, accel);
    if (t % 60U == 0U && h >= 0.08f)
      AltitudeFusion_CorrectSonar(&f, h + 0.04f + 0.007f * sinf((float)t), 1.0f, now, true);
    if (t % 100U == 0U)
      AltitudeFusion_CorrectBmp(&f, 5.0f + h + 0.12f * sinf((float)t) +
                                (t == 1800U ? 5.0f : 0.0f), now);

    const AltitudeFusionEstimate_t e = AltitudeFusion_GetEstimate(&f, false);
    if (t <= 400U) CHECK(e.status == ALTITUDE_FUSION_ACQUIRING && e.sonar_accepted == 0U);
    if (h >= 0.15f && t >= 900U && t <= 2700U) CHECK(e.status == ALTITUDE_FUSION_FULL_FUSION);
    if (e.status == ALTITUDE_FUSION_FULL_FUSION)
    {
      CHECK(e.height_valid);
      worst_error = fmaxf(worst_error, fabsf(h - e.height_m));
      worst_speed_error = fmaxf(worst_speed_error, fabsf(v - e.velocity_ms));
    }
    CheckCovariance(&f);
  }
  CHECK(f.sonar_accepted >= 22U && f.bmp_accepted >= 35U);
  printf("Synthetic tracked flight: maximum altitude error %.3f m, velocity error %.3f m/s\n",
         worst_error, worst_speed_error);
  CHECK(worst_error < 0.12f && worst_speed_error < 0.40f);
}

static void TestLossAndFalseEchoes(void)
{
  AltitudeFusion_t f;
  Start(&f, 1000U, true, true);

  for (uint32_t t = 1010U; t <= 1540U; t += 10U)
  {
    Predict(&f, t, 0.0f);
    if ((t - 1000U) % 60U == 0U)
      AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, t, true);
  }
  CHECK(AltitudeFusion_GetEstimate(&f, false).status == ALTITUDE_FUSION_FULL_FUSION);
  const uint32_t accepted = f.sonar_accepted;
  const float last_sigma = AltitudeFusion_GetEstimate(&f, false).sigma_height_m;

  for (uint32_t t = 1550U; t <= 3640U; t += 10U)
  {
    Predict(&f, t, 0.0f);
    if (t % 60U == 0U)
      AltitudeFusion_CorrectSonar(&f, 1.26f, 1.0f, t, true);
    if (t == 1850U)
    {
      const AltitudeFusionEstimate_t stale = AltitudeFusion_GetEstimate(&f, false);
      CHECK(stale.status == ALTITUDE_FUSION_DEGRADED);
      CHECK(!stale.height_valid && !stale.velocity_valid);
    }
  }

  AltitudeFusionEstimate_t e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(e.sonar_accepted == accepted && e.sonar_rejected > 20U);
  CHECK(e.sigma_height_m > last_sigma && e.status == ALTITUDE_FUSION_INVALID);
  CHECK(!e.height_valid && !e.velocity_valid);

  unsigned first_recovery = 0U;
  for (uint32_t t = 3650U; t <= 3910U; t += 10U)
  {
    Predict(&f, t, 0.0f);
    if ((t - 3650U) % 60U == 0U)
    {
      const float before = f.state[0];
      AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, t, false);
      if (f.sonar_decision == ALTITUDE_FUSION_ACCEPTED && first_recovery == 0U)
      {
        first_recovery = t;
        CHECK(fabsf(f.state[0] - before) <= 0.04001f);
      }
    }
  }
  CHECK(first_recovery == 3770U);
  CHECK(AltitudeFusion_GetEstimate(&f, false).status == ALTITUDE_FUSION_FULL_FUSION);
}

static void TestSonarHistoryAndHold(void)
{
  AltitudeFusion_t f;
  Start(&f, 1000U, false, false);
  for (uint32_t t = 1010U; t <= 1600U; t += 10U)
  {
    AltitudeFusion_Predict(&f, t, NULL);
    if ((t - 1000U) % 60U == 0U)
      AltitudeFusion_CorrectSonar(&f, 0.12f, 1.0f, t, true);
  }
  CHECK(f.sonar_history_count == ALTITUDE_FUSION_SONAR_HISTORY);
  CHECK(AltitudeFusion_GetEstimate(&f, true).height_valid);
  const uint32_t accepted = f.sonar_accepted;
  const uint32_t last_good_ms = f.sonar_accepted_ms;

  /* The first spike is within the original innovation and motion limits.
   * Continued spikes must neither move the tracked height nor renew its age. */
  for (uint32_t t = 1610U; t <= 1900U; t += 10U)
  {
    AltitudeFusion_Predict(&f, t, NULL);
    if ((t - 1600U) % 60U == 0U)
      CHECK(AltitudeFusion_CorrectSonar(&f, 0.27f, 1.0f, t, false) ==
            ALTITUDE_FUSION_REJECTED_INNOVATION);
    CHECK(f.sonar_accepted == accepted && f.sonar_accepted_ms == last_good_ms);
  }
  AltitudeFusionEstimate_t e = AltitudeFusion_GetEstimate(&f, true);
  CHECK(e.sonar_age_ms == 300U && e.height_valid && !e.sonar_coasting &&
        fabsf(e.height_m - 0.08f) < 0.03f);
  AltitudeFusion_Predict(&f, 1901U, NULL);
  e = AltitudeFusion_GetEstimate(&f, true);
  CHECK(e.sonar_age_ms == 301U && e.height_valid && e.velocity_valid && e.sonar_coasting);

  AltitudeFusion_t recovered = f;
  AltitudeFusion_Predict(&recovered, 1960U, NULL);
  CHECK(AltitudeFusion_CorrectSonar(&recovered, 0.12f, 1.0f, 1960U, false) ==
        ALTITUDE_FUSION_CONFIRMING);
  CHECK(AltitudeFusion_GetEstimate(&recovered, true).sonar_coasting);
  AltitudeFusion_Predict(&recovered, 2020U, NULL);
  CHECK(AltitudeFusion_CorrectSonar(&recovered, 0.12f, 1.0f, 2020U, false) ==
        ALTITUDE_FUSION_ACCEPTED);
  e = AltitudeFusion_GetEstimate(&recovered, true);
  CHECK(e.height_valid && !e.sonar_coasting && e.sonar_age_ms == 0U);
  CHECK(recovered.sonar_history_count == 1U && recovered.sonar_accepted_ms == 2020U);

  for (uint32_t t = 1910U; t <= 2100U; t += 10U)
    AltitudeFusion_Predict(&f, t, NULL);
  CHECK(AltitudeFusion_GetEstimate(&f, true).sonar_coasting);
  AltitudeFusion_Predict(&f, 2101U, NULL);
  e = AltitudeFusion_GetEstimate(&f, true);
  CHECK(e.sonar_age_ms == 501U && !e.height_valid && !e.velocity_valid && !e.sonar_coasting);
}

/* Replay the shape of the Dec 12 climb at 90 ms per echo. Use the same
 * two prediction steps as acquisition, with no IMU or pressure input. */
static AltitudeFusionDecision_t Ping(AltitudeFusion_t *f, float cm)
{
  const uint32_t now = f->last_prediction_ms + 90U;
  for (unsigned i = 0; i < 6; ++i)
  {
    AltitudeFusion_Predict(f, now - 76U + 15U * i, NULL);
    if (i < 5) AltitudeFusion_Predict(f, now - 75U + 15U * i, NULL);
  }
  const float before = f->state[0];
  const AltitudeFusionDecision_t decision =
      AltitudeFusion_CorrectSonar(f, cm * 0.01f, 1.0f, now - 12U, false);
  CHECK(fabsf(f->state[0] - before) <= 0.08001f);
  if (decision != ALTITUDE_FUSION_ACCEPTED) CHECK(f->state[0] == before);
  AltitudeFusion_Predict(f, now, NULL);
  CheckCovariance(f);
  return decision;
}

static void TestSonarManeuvers(void)
{
  AltitudeFusion_t f;
  AltitudeFusion_Reset(&f);
  AltitudeFusion_Arm(&f, 0U, 0.0f, false);
  AltitudeFusion_BeginFlight(&f, 0U);
  for (unsigned i = 0; i < 23; ++i)
    CHECK(Ping(&f, 110.0f) == ALTITUDE_FUSION_REJECTED_INNOVATION);
  CHECK(!AltitudeFusion_GetEstimate(&f, true).height_valid);
  const float climb[] = {11.3f, 10.5f, 12.9f, 13.1f, 17.4f};
  for (unsigned i = 0; i < sizeof(climb) / sizeof(climb[0]); ++i) Ping(&f, climb[i]);
  CHECK(AltitudeFusion_GetEstimate(&f, true).height_valid);
  CHECK(Ping(&f, 116.5f) == ALTITUDE_FUSION_REJECTED_INNOVATION);
  CHECK(Ping(&f, 26.8f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(Ping(&f, 35.1f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(fabsf(f.state[0] - 0.351f) < 0.025f);
  CHECK(Ping(&f, 122.3f) == ALTITUDE_FUSION_REJECTED_INNOVATION);
  const float crest[] = {37.7f, 42.3f, 44.1f, 46.0f, 49.1f, 49.8f, 50.3f,
                         49.4f, 48.6f, 47.9f, 45.9f, 40.3f, 45.2f};
  for (unsigned i = 0; i < sizeof(crest) / sizeof(crest[0]); ++i)
  {
    CHECK(Ping(&f, crest[i]) == ALTITUDE_FUSION_ACCEPTED);
    CHECK(AltitudeFusion_GetEstimate(&f, true).height_valid);
  }
  AltitudeFusion_t false_step = f;
  /* Two identical echoes cannot confirm acceleration. Later, the descending
   * prediction itself can reach the echo under the normal history gate. */
  CHECK(Ping(&false_step, 32.8f) == ALTITUDE_FUSION_CONFIRMING);
  CHECK(Ping(&false_step, 32.8f) == ALTITUDE_FUSION_CONFIRMING);
  CHECK(Ping(&false_step, 32.8f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(Ping(&f, 32.8f) == ALTITUDE_FUSION_CONFIRMING);
  CHECK(Ping(&f, 24.6f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(Ping(&f, 90.3f) == ALTITUDE_FUSION_REJECTED_INNOVATION);
  CHECK(Ping(&f, 15.3f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(f.state[0] < 0.22f && f.state[1] < 0.0f);

  /* Dec 11 reversal. The first low echo must not move the estimate alone.
   * Confirm the return, then reject a distant echo while rebuilding history. */
  AltitudeFusion_Reset(&f);
  AltitudeFusion_Arm(&f, 0U, 0.0f, false);
  AltitudeFusion_BeginFlight(&f, 0U);
  for (unsigned i = 0; i < 24; ++i) Ping(&f, 110.0f);
  const float rise[] = {9.8f, 9.3f, 11.9f, 19.3f, 18.2f, 22.1f, 27.8f, 113.6f,
                        32.0f, 34.1f, 34.6f, 37.1f, 36.6f, 38.3f, 42.9f, 45.4f};
  for (unsigned i = 0; i < sizeof(rise) / sizeof(rise[0]); ++i) Ping(&f, rise[i]);
  CHECK(Ping(&f, 33.6f) == ALTITUDE_FUSION_CONFIRMING);
  CHECK(Ping(&f, 32.1f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(Ping(&f, 32.9f) == ALTITUDE_FUSION_ACCEPTED);
  CHECK(f.state[1] < 0.0f);
  CHECK(Ping(&f, 136.3f) == ALTITUDE_FUSION_REJECTED_INNOVATION);
  CHECK(Ping(&f, 61.6f) == ALTITUDE_FUSION_REJECTED_INNOVATION);
}

static void TestControlValidity(void)
{
  AltitudeFusion_t f;
  Start(&f, 1000U, true, true);
  /* The unmeasured offset uses the same range reference as older builds. */
  f.offset_calibrated = false;
  f.offset_m = 0.0f;
  for (uint32_t t = 1010U; t <= 1600U; t += 10U)
  {
    Predict(&f, t, 0.0f);
    if ((t - 1000U) % 60U == 0U)
      AltitudeFusion_CorrectSonar(&f, 0.10f, 1.0f, t, true);
  }

  AltitudeFusionEstimate_t e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(e.status == ALTITUDE_FUSION_DEGRADED && e.height_valid && e.velocity_valid);
  Predict(&f, 1660U, 0.0f);
  const uint32_t last_accepted = f.sonar_accepted_ms;
  CHECK(AltitudeFusion_CorrectSonar(&f, 0.10f, 0.79f, 1660U, false) ==
        ALTITUDE_FUSION_REJECTED_TILT);
  e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(!e.height_valid && !e.velocity_valid && f.sonar_accepted_ms == last_accepted);
  Predict(&f, 1720U, 0.0f);
  CHECK(AltitudeFusion_CorrectSonar(&f, 1.26f, 1.0f, 1720U, false) ==
        ALTITUDE_FUSION_REJECTED_INNOVATION);
  CHECK(!AltitudeFusion_GetEstimate(&f, false).height_valid);
  Predict(&f, 1780U, 0.0f);
  CHECK(AltitudeFusion_CorrectSonar(&f, 0.10f, 1.0f, 1780U, false) ==
        ALTITUDE_FUSION_ACCEPTED);
  CHECK(AltitudeFusion_GetEstimate(&f, false).height_valid);

  for (uint32_t t = 1790U; t <= 2080U; t += 10U)
  {
    Predict(&f, t, 0.0f);
    if (t % 100U == 0U) AltitudeFusion_CorrectBmp(&f, 5.1f, t);
  }
  e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(e.height_valid && !e.baro_aided);
  Predict(&f, 2081U, 0.0f);
  e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(e.sonar_age_ms == 301U && e.height_valid && e.baro_aided);

  Predict(&f, 2100U, 0.0f);
  AltitudeFusion_CorrectBmp(&f, 6.6f, 2100U);
  e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(e.bmp_decision == ALTITUDE_FUSION_REJECTED_INNOVATION && e.bmp_age_ms == 100U);
  for (uint32_t t = 2110U; t <= 2250U; t += 10U) Predict(&f, t, 0.0f);
  CHECK(AltitudeFusion_GetEstimate(&f, false).baro_aided);
  Predict(&f, 2251U, 0.0f);
  e = AltitudeFusion_GetEstimate(&f, false);
  CHECK(!e.height_valid && !e.velocity_valid && !e.baro_aided);
}

static void TestOptionalSonarValidity(void)
{
  AltitudeFusion_t f;
  Start(&f, 1000U, true, true);
  for (uint32_t t = 1010U; t <= 1300U; t += 10U)
  {
    Predict(&f, t, 0.1f);
    if (t == 1100U || t == 1200U) AltitudeFusion_CorrectBmp(&f, 5.05f, t);
  }
  const AltitudeFusionEstimate_t degraded = AltitudeFusion_GetEstimate(&f, true);
  const AltitudeFusionEstimate_t previous = AltitudeFusion_GetEstimate(&f, false);
  CHECK(degraded.status == ALTITUDE_FUSION_DEGRADED && degraded.baro_aided);
  CHECK(degraded.height_valid && degraded.velocity_valid && degraded.sonar_accepted == 0U);
  CHECK(!previous.height_valid);
  CHECK(previous.height_m == degraded.height_m && previous.velocity_ms == degraded.velocity_ms);
  CHECK(previous.sigma_height_m == degraded.sigma_height_m &&
        previous.sigma_velocity_ms == degraded.sigma_velocity_ms);

  CHECK(AltitudeFusion_CorrectSonar(&f, 0.08f, 0.70f, 1300U, true) ==
        ALTITUDE_FUSION_REJECTED_TILT);
  CHECK(AltitudeFusion_GetEstimate(&f, true).baro_aided);
  for (uint32_t t = 1310U; t <= 1450U; t += 10U) Predict(&f, t, 0.0f);
  CHECK(AltitudeFusion_GetEstimate(&f, true).height_valid);
  Predict(&f, 1451U, 0.0f);
  CHECK(AltitudeFusion_GetEstimate(&f, true).status == ALTITUDE_FUSION_INVALID);
  AltitudeFusion_CorrectBmp(&f, 5.04f, 1451U);
  CHECK(!AltitudeFusion_GetEstimate(&f, true).height_valid);
  for (uint32_t t = 1461U; t <= 1551U; t += 10U) Predict(&f, t, 0.0f);
  AltitudeFusion_CorrectBmp(&f, 5.04f, 1551U);
  CHECK(AltitudeFusion_GetEstimate(&f, true).height_valid);

  for (uint32_t t = 1561U; t <= 1741U; t += 10U)
  {
    Predict(&f, t, 0.0f);
    if ((t - 1561U) % 60U == 0U) AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, t, true);
  }
  CHECK(AltitudeFusion_GetEstimate(&f, true).status == ALTITUDE_FUSION_FULL_FUSION);
}

static void TestTimingAndSensorOptions(void)
{
  AltitudeFusion_t f;
  Start(&f, UINT32_MAX - 69U, true, true);
  Predict(&f, UINT32_MAX - 9U, 0.0f);
  AltitudeFusion_CorrectBmp(&f, 5.0f, UINT32_MAX - 9U);
  Predict(&f, 0U, 0.0f);
  AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, 0U, true);
  CHECK(f.sonar_decision == ALTITUDE_FUSION_CONFIRMING);
  AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, 0U, true);
  CHECK(f.sonar_decision == ALTITUDE_FUSION_REJECTED_TIME && f.sonar_candidates == 1U);
  AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, UINT32_MAX, true);
  CHECK(f.sonar_decision == ALTITUDE_FUSION_REJECTED_TIME);
  Predict(&f, 100U, 0.0f);
  AltitudeFusion_CorrectBmp(&f, 5.0f, 100U);
  CHECK(f.bmp_accepted == 2U);
  AltitudeFusion_CorrectBmp(&f, 5.0f, 100U);
  CHECK(f.bmp_accepted == 2U && f.bmp_decision == ALTITUDE_FUSION_REJECTED_TIME);
  AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, 1U, true);
  CHECK(f.sonar_decision == ALTITUDE_FUSION_REJECTED_TIME);
  AltitudeFusion_CorrectSonar(&f, NAN, 1.0f, 100U, true);
  CHECK(f.sonar_decision == ALTITUDE_FUSION_REJECTED_INPUT);
  AltitudeFusion_CorrectBmp(&f, INFINITY, 101U);
  CHECK(f.bmp_decision == ALTITUDE_FUSION_REJECTED_TIME);
  AltitudeFusion_Predict(&f, 200U, NULL);
  AltitudeFusion_CorrectBmp(&f, INFINITY, 200U);
  CHECK(f.bmp_decision == ALTITUDE_FUSION_REJECTED_INPUT);
  CHECK(!AltitudeFusion_GetEstimate(&f, false).imu_used);

  float prior[ALTITUDE_FUSION_STATE_COUNT];
  memcpy(prior, f.state, sizeof(prior));
  Predict(&f, 199U, 3.0f);
  CHECK(memcmp(prior, f.state, sizeof(prior)) == 0);
  Predict(&f, 500U, 6.0f);
  CHECK(memcmp(prior, f.state, sizeof(prior)) == 0);

  for (unsigned mask = 0U; mask < 8U; ++mask)
  {
    Start(&f, 1000U, (mask & 1U) != 0U, (mask & 4U) != 0U);
    for (uint32_t t = 1010U; t <= 2800U; t += 10U)
    {
      const AltitudeFusionImu_t imu = Imu(t, 0.0f);
      AltitudeFusion_Predict(&f, t, (mask & 1U) ? &imu : NULL);
      if ((mask & 2U) && t % 60U == 0U)
        AltitudeFusion_CorrectSonar(&f, 0.08f, 1.0f, t, false);
      if ((mask & 4U) && t % 100U == 0U)
        AltitudeFusion_CorrectBmp(&f, 5.0f, t);
    }
    const AltitudeFusionEstimate_t e = AltitudeFusion_GetEstimate(&f, false);
    CHECK(e.imu_used == ((mask & 1U) != 0U));
    CHECK((e.bmp_accepted != 0U) == ((mask & 4U) != 0U));
    CHECK(e.status == ((mask & 2U) ? ((mask & 1U) ? ALTITUDE_FUSION_FULL_FUSION :
          ALTITUDE_FUSION_DEGRADED) : ALTITUDE_FUSION_INVALID));
    if (mask == 2U)
    {
      const AltitudeFusionEstimate_t sonar_only = AltitudeFusion_GetEstimate(&f, true);
      CHECK(sonar_only.status == ALTITUDE_FUSION_DEGRADED && sonar_only.height_valid);
    }
    CheckCovariance(&f);
  }
}

static void TestDelayedMeasurement(void)
{
  for (unsigned barometer = 0U; barometer <= 1U; ++barometer)
  {
    AltitudeFusion_t f;
    Start(&f, 1000U, true, true);
    /* With zero height-speed cross-covariance, only the measurement delay
     * couples the residual into the vertical speed. */
    f.last_prediction_ms = 1100U;
    f.state[0] = 0.12f;
    f.covariance[1][1] = 0.36f;
    float sigma = 0.04f + 0.02f * 0.12f + 0.08f;
    float projected = f.covariance[0][0] + 0.04f * 0.04f * f.covariance[1][1];
    if (barometer)
    {
      sigma = 0.50f + 0.08f;
      projected += f.covariance[3][3];
      AltitudeFusion_CorrectBmp(&f, 5.14f, 1060U);
      CHECK(f.bmp_decision == ALTITUDE_FUSION_ACCEPTED);
    }
    else
    {
      f.sonar_accepted = 1U;
      f.sonar_accepted_ms = 1000U;
      f.last_sonar_m = 0.12f;
      CHECK(AltitudeFusion_CorrectSonar(&f, 0.18f, 1.0f, 1060U, false) ==
            ALTITUDE_FUSION_ACCEPTED);
    }
    const float expected_speed = -0.04f * 0.36f * 0.02f / (projected + sigma * sigma);
    CHECK(fabsf(f.state[1] - expected_speed) < 1e-6f);
    CheckCovariance(&f);
  }
}

int main(void)
{
  TestProjection();
  TestArmedWait();
  TestFlight();
  TestLossAndFalseEchoes();
  TestSonarHistoryAndHold();
  TestSonarManeuvers();
  TestControlValidity();
  TestOptionalSonarValidity();
  TestTimingAndSensorOptions();
  TestDelayedMeasurement();
  puts("Altitude fusion host tests passed.");
  return EXIT_SUCCESS;
}
