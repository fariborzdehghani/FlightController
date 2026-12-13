#include "AltitudeFusion.h"

#include <math.h>
#include <string.h>

enum { HEIGHT, SPEED, ACCEL_BIAS, BARO_BIAS };
#define N ALTITUDE_FUSION_STATE_COUNT
#define GRAVITY_MS2 9.80665f
#define DEG_TO_RAD 0.01745329252f
#define IMU_MAX_AGE_MS 40U
#define PREDICTION_MAX_STEP_MS 100U
#define SONAR_MAX_DELAY_MS 45U
#define SONAR_CONFIRM_MS 100U
#define SONAR_MAX_CONFIRM_GAP_MS 110U
#define SONAR_LOCAL_RECOVERY_MS 1000U
#define SONAR_HISTORY_MIN_SAMPLES 3U
#define SONAR_HISTORY_BASE_GATE_M 0.06f
#define SONAR_HISTORY_MOTION_ALLOWANCE_S 0.10f
#define SONAR_HISTORY_GAP_ALLOWANCE_MPS 0.10f
#define BARO_COAST_MAX_SONAR_AGE_MS 2000U
#define BARO_COAST_MAX_BMP_AGE_MS 250U
#define BARO_COAST_MAX_HEIGHT_SIGMA_M 0.65f
#define BARO_COAST_MAX_SPEED_SIGMA_MS 0.90f
#define BARO_COAST_MAX_RESIDUAL_M 0.90f
#define CONTROL_MAX_HEIGHT_SIGMA_M 0.15f
#define CONTROL_MAX_SPEED_SIGMA_MS 0.50f
#define SONAR_COAST_MAX_HEIGHT_SIGMA_M 0.20f
#define INITIAL_ACQUISITION_MS 1500U
#define BARO_REFERENCE_MAX_AGE_MS 300U

static bool Newer(uint32_t timestamp, uint32_t previous)
{
  const uint32_t elapsed = timestamp - previous;
  return elapsed != 0U && elapsed <= INT32_MAX;
}

void AltitudeFusion_Reset(AltitudeFusion_t *f)
{
  memset(f, 0, sizeof(*f));
  f->sonar_residual_m = NAN;
  f->bmp_residual_m = NAN;
  f->bmp_relative_m = NAN;
  f->baro_reference = NAN;
}

float AltitudeFusion_ProjectAcceleration(const AltitudeFusionImu_t *imu)
{
  const float pitch = imu->pitch_deg * DEG_TO_RAD;
  const float roll = imu->roll_deg * DEG_TO_RAD;
  const float cos_pitch = cosf(pitch);
  return -cos_pitch * sinf(roll) * imu->ax_ms2
      + sinf(pitch) * imu->ay_ms2
      + cos_pitch * cosf(roll) * imu->az_ms2 - GRAVITY_MS2;
}

void AltitudeFusion_PreflightImu(AltitudeFusion_t *f, const AltitudeFusionImu_t *imu)
{
  if (f->armed || (f->imu_seen && !Newer(imu->timestamp_ms, f->imu_ms))) return;

  const float acceleration = imu->valid && imu->stationary
      ? AltitudeFusion_ProjectAcceleration(imu) : NAN;
  const bool continuous = f->imu_seen &&
      imu->timestamp_ms - f->imu_ms <= PREDICTION_MAX_STEP_MS;
  if (!continuous || !isfinite(acceleration) || fabsf(acceleration) > 1.5f)
  {
    f->preflight_accel_count = 0U;
    f->preflight_baro_count = 0U;
    f->preflight_baro_next = 0U;
    f->preflight_accel = 0.0f;
  }

  f->imu_seen = true;
  f->imu_ms = imu->timestamp_ms;
  if (!isfinite(acceleration) || fabsf(acceleration) > 1.5f) return;

  if (f->preflight_accel_count < ALTITUDE_FUSION_IMU_BIAS_SAMPLE_COUNT) ++f->preflight_accel_count;
  f->preflight_accel += (acceleration - f->preflight_accel) / f->preflight_accel_count;
  f->preflight_accel_ms = imu->timestamp_ms;
}

void AltitudeFusion_PreflightBmp(AltitudeFusion_t *f, float altitude_m, uint32_t now_ms)
{
  if (f->armed || !isfinite(altitude_m) ||
      (f->preflight_baro_count && !Newer(now_ms, f->preflight_baro_ms))) return;
  if (f->preflight_baro_count && now_ms - f->preflight_baro_ms > BARO_REFERENCE_MAX_AGE_MS)
  {
    f->preflight_baro_count = 0U;
    f->preflight_baro_next = 0U;
  }
  else if (f->preflight_baro_count &&
           now_ms - f->preflight_baro_ms < ALTITUDE_FUSION_BMP_INTERVAL_MS) return;

  f->preflight_baro[f->preflight_baro_next] = altitude_m;
  f->preflight_baro_next = (f->preflight_baro_next + 1U) % 7U;
  if (f->preflight_baro_count < 7U) ++f->preflight_baro_count;
  f->preflight_baro_ms = now_ms;
}

void AltitudeFusion_Arm(AltitudeFusion_t *f, uint32_t now_ms,
                        float offset_m, bool offset_calibrated)
{
  if (f->armed) return;
  f->accel_calibrated = f->preflight_accel_count == ALTITUDE_FUSION_IMU_BIAS_SAMPLE_COUNT &&
      now_ms - f->preflight_accel_ms <= PREDICTION_MAX_STEP_MS;
  f->accel_zero = f->accel_calibrated ? f->preflight_accel : 0.0f;
  f->offset_calibrated = offset_calibrated && isfinite(offset_m) &&
      offset_m >= 0.0f && offset_m < 4.0f;
  f->offset_m = f->offset_calibrated ? offset_m : 0.0f;

  if (f->preflight_baro_count >= 5U &&
      now_ms - f->preflight_baro_ms <= BARO_REFERENCE_MAX_AGE_MS)
  {
    /* Trim the highest and lowest pre-arm pressure-derived heights. */
    float sum = 0.0f, low = INFINITY, high = -INFINITY;
    for (uint8_t i = 0U; i < f->preflight_baro_count; ++i)
    {
      const float sample = f->preflight_baro[i];
      sum += sample;
      low = fminf(low, sample);
      high = fmaxf(high, sample);
    }
    f->baro_reference = (sum - low - high) / (f->preflight_baro_count - 2U);
  }

  f->covariance[HEIGHT][HEIGHT] = 0.025f * 0.025f;
  f->covariance[SPEED][SPEED] = 0.12f * 0.12f;
  f->covariance[ACCEL_BIAS][ACCEL_BIAS] = 0.5f * 0.5f;
  f->covariance[BARO_BIAS][BARO_BIAS] = 0.40f * 0.40f;
  f->last_prediction_ms = now_ms;
  f->imu_seen = false;
  f->armed = f->prediction_good = true;
}

void AltitudeFusion_BeginFlight(AltitudeFusion_t *f, uint32_t now_ms)
{
  if (!f->armed || f->flying) return;
  /* Keep pre-arm calibration and references across TAKEOFF. No acceleration
   * from idle motor spin-up entered the integrator while waiting for takeoff. */
  f->flight_started_ms = f->last_prediction_ms = now_ms;
  f->flying = true;
}

/* All candidate state/covariance writes go through this check. */
static bool Commit(AltitudeFusion_t *f, const float x[N], float p[N][N])
{
  if (fabsf(x[HEIGHT]) > 100.0f || fabsf(x[SPEED]) > 15.0f ||
      fabsf(x[ACCEL_BIAS]) > 6.0f || fabsf(x[BARO_BIAS]) > 20.0f) return false;

  for (unsigned i = 0U; i < N; ++i)
  {
    if (!isfinite(x[i]) || !isfinite(p[i][i]) || p[i][i] < 0.0f || p[i][i] > 10000.0f)
      return false;
    for (unsigned j = i + 1U; j < N; ++j)
    {
      const float symmetric = 0.5f * (p[i][j] + p[j][i]);
      if (!isfinite(symmetric)) return false;
      p[i][j] = p[j][i] = symmetric;
    }
  }
  memcpy(f->state, x, sizeof(f->state));
  memcpy(f->covariance, p, sizeof(f->covariance));
  return true;
}

void AltitudeFusion_Predict(AltitudeFusion_t *f, uint32_t now_ms,
                            const AltitudeFusionImu_t *imu)
{
  if (!f->flying || !Newer(now_ms, f->last_prediction_ms)) return;
  const uint32_t elapsed = now_ms - f->last_prediction_ms;
  f->last_prediction_ms = now_ms;

  if (imu && (!f->imu_seen || (Newer(imu->timestamp_ms, f->imu_ms) &&
      Newer(imu->sequence, f->imu_sequence))) && now_ms - imu->timestamp_ms <= IMU_MAX_AGE_MS)
  {
    const uint32_t imu_dt = f->imu_seen ? imu->timestamp_ms - f->imu_ms : elapsed;
    const float raw = imu->valid && f->accel_calibrated
        ? AltitudeFusion_ProjectAcceleration(imu) - f->accel_zero : NAN;
    const bool valid = isfinite(raw) && fabsf(raw) <= 6.0f;
    if (valid)
    {
      const float dt = (float)imu_dt * 0.001f;
      f->accel_filtered = f->imu_good && imu_dt <= IMU_MAX_AGE_MS
          ? f->accel_filtered + dt / (0.08f + dt) * (raw - f->accel_filtered)
          : raw;
    }
    f->imu_seen = true;
    f->imu_good = valid;
    f->imu_ms = imu->timestamp_ms;
    f->imu_sequence = imu->sequence;
  }

  f->imu_used = f->imu_good && now_ms - f->imu_ms <= IMU_MAX_AGE_MS &&
      elapsed <= PREDICTION_MAX_STEP_MS;
  float x[N];
  float p[N][N];
  memcpy(x, f->state, sizeof(x));
  if (elapsed > PREDICTION_MAX_STEP_MS)
  {
    /* Drop the unobserved integration interval. Uncertainty grows, and the
     * next steps use the new clock without trusting the missed samples. */
    memcpy(p, f->covariance, sizeof(p));
    p[HEIGHT][HEIGHT] += 0.25f;
    p[SPEED][SPEED] += 1.0f;
    f->prediction_good = Commit(f, x, p);
    f->sonar_candidates = 0U;
    return;
  }

  const float dt = (float)elapsed * 0.001f;
  const float half_dt2 = 0.5f * dt * dt;
  const float height_bias = f->imu_used ? -half_dt2 : 0.0f;
  const float speed_bias = f->imu_used ? -dt : 0.0f;
  const float acceleration = f->imu_used ? f->accel_filtered - x[ACCEL_BIAS] : 0.0f;
  x[HEIGHT] += dt * x[SPEED] + half_dt2 * acceleration;
  x[SPEED] += dt * acceleration;

  /* Sparse F * P * F^T. The bias states have identity transitions. */
  float fp[N][N];
  memcpy(fp, f->covariance, sizeof(fp));
  for (unsigned j = 0U; j < N; ++j)
  {
    fp[HEIGHT][j] += dt * f->covariance[SPEED][j] + height_bias * f->covariance[ACCEL_BIAS][j];
    fp[SPEED][j] += speed_bias * f->covariance[ACCEL_BIAS][j];
  }
  memcpy(p, fp, sizeof(p));
  for (unsigned i = 0U; i < N; ++i)
  {
    p[i][HEIGHT] += dt * fp[i][SPEED] + height_bias * fp[i][ACCEL_BIAS];
    p[i][SPEED] += speed_bias * fp[i][ACCEL_BIAS];
  }
  const float accel_variance = f->imu_used ? 4.0f : 16.0f;
  p[HEIGHT][HEIGHT] += accel_variance * half_dt2 * half_dt2;
  p[HEIGHT][SPEED] += accel_variance * half_dt2 * dt;
  p[SPEED][HEIGHT] += accel_variance * half_dt2 * dt;
  p[SPEED][SPEED] += accel_variance * dt * dt;
  p[ACCEL_BIAS][ACCEL_BIAS] += 0.25f * 0.25f * dt;
  p[BARO_BIAS][BARO_BIAS] += 0.02f * 0.02f * dt;
  f->prediction_good = Commit(f, x, p);
}

/* A delayed sample observes height - dt * speed, plus pressure bias for BMP280. */
static float ProjectMeasurementCovariance(const AltitudeFusion_t *f, float dt,
                                          bool barometer, float ph[N])
{
  for (unsigned i = 0U; i < N; ++i)
    ph[i] = f->covariance[i][HEIGHT] - dt * f->covariance[i][SPEED] +
        (barometer ? f->covariance[i][BARO_BIAS] : 0.0f);
  return ph[HEIGHT] - dt * ph[SPEED] + (barometer ? ph[BARO_BIAS] : 0.0f);
}

static bool Correct(AltitudeFusion_t *f, float residual, float s, const float ph[N],
                    bool barometer, bool learn_baro_bias, bool learn_accel_bias,
                    float max_h, float max_v)
{
  if (!isfinite(s) || s <= 0.0f) return false;

  /* Increase R to limit both height and speed corrections. Keep the
   * covariance update consistent with the gain that actually gets applied. */
  const float bounded_s = fmaxf(s, fmaxf(fabsf(ph[HEIGHT] * residual) / max_h,
                                        fabsf(ph[SPEED] * residual) / max_v));
  float gain[N], x[N], p[N][N];
  for (unsigned i = 0U; i < N; ++i)
  {
    gain[i] = ph[i] / bounded_s;
    if ((i == ACCEL_BIAS && (!f->imu_used || !learn_accel_bias)) ||
        (i == BARO_BIAS && barometer && !learn_baro_bias))
      gain[i] = 0.0f;
    else if (i == ACCEL_BIAS && barometer && fabsf(gain[i] * residual) > 0.06f)
      gain[i] *= 0.06f / fabsf(gain[i] * residual);
    x[i] = f->state[i] + gain[i] * residual;
  }
  /* Expanded scalar Joseph update with S = H P H^T + R. */
  for (unsigned i = 0U; i < N; ++i)
    for (unsigned j = 0U; j < N; ++j)
      p[i][j] = f->covariance[i][j] - gain[i] * ph[j] - ph[i] * gain[j] +
                gain[i] * bounded_s * gain[j];
  return Commit(f, x, p);
}

static bool SonarAgreesWithHistory(const AltitudeFusion_t *f, float measured_m,
                                   uint32_t sample_ms, uint32_t gap_ms)
{
  float projected[ALTITUDE_FUSION_SONAR_HISTORY];
  unsigned count = 0U;
  const float speed_ms = f->state[SPEED];

  for (unsigned i = 0U; i < f->sonar_history_count; ++i)
  {
    /* Keep a coherent window ending at the last accepted echo. A run of
     * rejected echoes must not empty the reference before freshness expires. */
    if (f->sonar_accepted_ms - f->sonar_history_ms[i] >
        ALTITUDE_FUSION_SONAR_FRESH_MS) continue;
    const uint32_t age_ms = sample_ms - f->sonar_history_ms[i];

    /* Compare echoes at the same time so a steady climb or descent does not
     * lag behind a median of older, unprojected heights. */
    const float height_m = f->sonar_history_m[i] + speed_ms * (float)age_ms * 0.001f;
    unsigned position = count;
    while (position > 0U && projected[position - 1U] > height_m)
    {
      projected[position] = projected[position - 1U];
      --position;
    }
    projected[position] = height_m;
    ++count;
  }

  if (count < SONAR_HISTORY_MIN_SAMPLES) return true;
  const float median_m = 0.5f * (projected[(count - 1U) / 2U] + projected[count / 2U]);
  const float gate_m = SONAR_HISTORY_BASE_GATE_M +
      SONAR_HISTORY_MOTION_ALLOWANCE_S * fabsf(speed_ms) +
      SONAR_HISTORY_GAP_ALLOWANCE_MPS * (float)gap_ms * 0.001f;
  return fabsf(measured_m - median_m) <= gate_m;
}

/* At a reversal, projecting every old echo forward can move the median
 * away from the aircraft. Only allow confirmation near an observed height. */
static bool SonarNearRecentHeight(const AltitudeFusion_t *f, float measured_m)
{
  for (unsigned i = 0U; i < f->sonar_history_count; ++i)
  {
    if (f->sonar_accepted_ms - f->sonar_history_ms[i] <= ALTITUDE_FUSION_SONAR_FRESH_MS &&
        fabsf(measured_m - f->sonar_history_m[i]) <= SONAR_HISTORY_BASE_GATE_M)
      return true;
  }
  return false;
}

static AltitudeFusionDecision_t CheckSonar(AltitudeFusion_t *f, float range_m,
    float tilt_scale, uint32_t sample_ms, bool allow_reacquisition)
{
  if ((f->sonar_seen && !Newer(sample_ms, f->sonar_sample_ms)) ||
      f->last_prediction_ms - sample_ms > SONAR_MAX_DELAY_MS)
    return ALTITUDE_FUSION_REJECTED_TIME;
  f->sonar_seen = true;
  f->sonar_sample_ms = sample_ms;
  f->sonar_residual_m = NAN;

  if (!isfinite(range_m) || range_m < 0.08f || range_m > 4.0f)
  {
    f->sonar_candidates = 0U;
    return ALTITUDE_FUSION_REJECTED_INPUT;
  }
  if (!isfinite(tilt_scale) || tilt_scale < 0.80f || tilt_scale > 1.0f)
  {
    f->sonar_candidates = 0U;
    f->sonar_history_count = f->sonar_history_next = 0U;
    f->sonar_tilt_rejected = true;
    return ALTITUDE_FUSION_REJECTED_TILT;
  }
  if (!f->prediction_good) return ALTITUDE_FUSION_REJECTED_STATE;

  const float dt = (float)(f->last_prediction_ms - sample_ms) * 0.001f;
  const float measured_m = range_m * tilt_scale - f->offset_m;
  const float residual = measured_m - (f->state[HEIGHT] - f->state[SPEED] * dt);
  f->sonar_residual_m = residual;
  const uint32_t gap_ms = sample_ms - f->sonar_accepted_ms;
  const bool recent = f->sonar_accepted != 0U && gap_ms <= ALTITUDE_FUSION_SONAR_FRESH_MS;
  const bool tracking = recent && !f->imu_used &&
      f->sonar_history_count >= SONAR_HISTORY_MIN_SAMPLES;
  /* The residual already accounts for echo delay. Give fresh, history-checked
   * echoes more weight than a constant-speed prediction during maneuvers. */
  const float range = fminf(fabsf(f->state[HEIGHT]), 4.0f);
  const float sigma = tracking ? 0.02f + 0.01f * range + 0.5f * dt
                               : 0.04f + 0.02f * range + 2.0f * dt;
  const float variance = sigma * sigma;
  float ph[N];
  const float s = ProjectMeasurementCovariance(f, dt, false, ph) + variance;
  const float prediction_sigma = sqrtf(s);
  const bool agrees = recent && SonarAgreesWithHistory(f, measured_m, sample_ms, gap_ms);
  const bool returning = tracking && !agrees && residual * f->state[SPEED] < 0.0f &&
      SonarNearRecentHeight(f, measured_m);
  /* A faster climb or descent can also outrun the projected history.
   * Require two fresh, consecutive steps along the established motion. */
  const float step = measured_m - f->last_sonar_m;
  const float from_last_m = fabsf(step);
  const bool accelerating = tracking && !agrees && !returning && fabsf(f->state[SPEED]) >= 0.10f &&
      step * f->state[SPEED] > 0.0f && from_last_m <= 0.03f + 1.2f * gap_ms * 0.001f;
  if (recent && !agrees && !returning && !accelerating)
  {
    f->sonar_candidates = 0U;
    return ALTITUDE_FUSION_REJECTED_INNOVATION;
  }

  /* Keep the 25 cm sonar-only bound while rebuilding the history too. */
  const bool local = f->sonar_accepted == 0U || from_last_m <= 0.25f;
  const float motion_gate = 0.08f + 3.0f * (float)gap_ms * 0.001f;
  const bool normal = agrees && (local || f->imu_used) && from_last_m <= motion_gate &&
      fabsf(residual) <= fminf(0.30f, 3.5f * prediction_sigma);
  if (!normal)
  {
    /* Once autonomous control is active, require closer agreement with
     * IMU prediction before considering a different echo track. */
    const float limit = local || allow_reacquisition ? 0.30f : 0.22f;
    if ((!local && !f->imu_used) ||
        fabsf(residual) > fminf(limit, 3.5f * prediction_sigma + 0.08f))
    {
      f->sonar_candidates = 0U;
      return ALTITUDE_FUSION_REJECTED_INNOVATION;
    }

    /* Closely matching pings can confirm a near-ground first track or
     * recover close to a recent anchor. Wider recovery needs three echoes. */
    const bool tight_pair = f->sonar_accepted == 0U
        ? fabsf(measured_m) <= 0.15f && fabsf(residual) <= 0.12f
        : returning || (gap_ms <= SONAR_LOCAL_RECOVERY_MS && from_last_m <= 0.08f);
    const uint32_t candidate_gap = sample_ms - f->sonar_candidate_ms;
    const float previous_step = f->sonar_candidate_m - f->last_sonar_m;
    const float next_step = measured_m - f->sonar_candidate_m;
    const float separation = fabsf(next_step);
    const bool continuing = accelerating && previous_step * next_step > 0.0f &&
        separation >= 0.03f && fabsf(next_step - previous_step) <= 0.05f;
    const float residual_change = fabsf(residual - f->sonar_candidate_residual_m);
    if (f->sonar_candidates == 0U || candidate_gap > SONAR_MAX_CONFIRM_GAP_MS ||
        (accelerating && !continuing) ||
        separation > 0.06f + 2.0f * candidate_gap * 0.001f || residual_change > 0.10f)
    {
      f->sonar_candidates = 0U;
      f->sonar_candidate_start_ms = sample_ms;
      f->sonar_pair = tight_pair;
    }
    else f->sonar_pair = continuing || (f->sonar_pair && tight_pair && separation <= 0.035f);
    f->sonar_candidate_residual_m = residual;
    f->sonar_candidate_ms = sample_ms;
    f->sonar_candidate_m = measured_m;
    if (f->sonar_candidates < 3U) ++f->sonar_candidates;
    const uint8_t required = f->sonar_pair ? 2U : 3U;
    const uint32_t minimum_span = f->sonar_pair ? 45U : SONAR_CONFIRM_MS;
    if (f->sonar_candidates < required ||
        sample_ms - f->sonar_candidate_start_ms < minimum_span)
      return ALTITUDE_FUSION_CONFIRMING;
  }

  f->sonar_candidates = 0U;
  const float max_correction_m = normal || returning || accelerating ? 0.08f : 0.04f;
  if (!Correct(f, residual, s, ph, false, true, true, max_correction_m, 0.30f))
    return ALTITUDE_FUSION_REJECTED_STATE;

  /* Update the median reference only after the new echo corrects the
   * estimator. Previous echoes are used for validation, not fused twice. */
  if (!normal) f->sonar_history_count = f->sonar_history_next = 0U;
  const uint8_t index = f->sonar_history_next;
  f->sonar_history_m[index] = measured_m;
  f->sonar_history_ms[index] = sample_ms;
  f->sonar_history_next = (uint8_t)((index + 1U) % ALTITUDE_FUSION_SONAR_HISTORY);
  if (f->sonar_history_count < ALTITUDE_FUSION_SONAR_HISTORY) ++f->sonar_history_count;
  f->sonar_accepted_ms = sample_ms;
  f->last_sonar_m = measured_m;
  return ALTITUDE_FUSION_ACCEPTED;
}

AltitudeFusionDecision_t AltitudeFusion_CorrectSonar(
    AltitudeFusion_t *f, float range_m, float tilt_scale,
    uint32_t sample_ms, bool allow_reacquisition)
{
  if (!f->flying) return ALTITUDE_FUSION_NO_SAMPLE;
  f->sonar_decision = CheckSonar(f, range_m, tilt_scale, sample_ms, allow_reacquisition);
  if (f->sonar_decision == ALTITUDE_FUSION_ACCEPTED)
  {
    ++f->sonar_accepted;
    f->sonar_tilt_rejected = false;
  }
  else if (f->sonar_decision != ALTITUDE_FUSION_CONFIRMING) ++f->sonar_rejected;
  return f->sonar_decision;
}

static AltitudeFusionDecision_t CheckBmp(AltitudeFusion_t *f, float altitude_m, uint32_t sample_ms)
{
  if ((f->bmp_seen && (!Newer(sample_ms, f->bmp_sample_ms) ||
       sample_ms - f->bmp_sample_ms < ALTITUDE_FUSION_BMP_INTERVAL_MS)) ||
      f->last_prediction_ms - sample_ms > PREDICTION_MAX_STEP_MS)
    return ALTITUDE_FUSION_REJECTED_TIME;

  f->bmp_seen = true;
  f->bmp_sample_ms = sample_ms;
  f->bmp_relative_m = altitude_m - f->baro_reference;
  f->bmp_residual_m = NAN;
  if (!isfinite(f->bmp_relative_m) || fabsf(f->bmp_relative_m) > 20.0f)
  {
    f->bmp_relative_m = NAN;
    return ALTITUDE_FUSION_REJECTED_INPUT;
  }
  if (!f->prediction_good) return ALTITUDE_FUSION_REJECTED_STATE;

  const uint32_t sonar_age = f->last_prediction_ms - f->sonar_accepted_ms;
  const bool anchored = f->sonar_accepted && !f->sonar_tilt_rejected &&
      sonar_age <= ALTITUDE_FUSION_SONAR_FRESH_MS &&
      f->covariance[HEIGHT][HEIGHT] <= CONTROL_MAX_HEIGHT_SIGMA_M * CONTROL_MAX_HEIGHT_SIGMA_M;
  const bool aiding = f->sonar_accepted && !f->sonar_tilt_rejected && f->imu_used &&
      sonar_age <= BARO_COAST_MAX_SONAR_AGE_MS && !anchored;
  const float dt = (float)(f->last_prediction_ms - sample_ms) * 0.001f;
  const float residual = f->bmp_relative_m -
      (f->state[HEIGHT] + f->state[BARO_BIAS] - f->state[SPEED] * dt);
  f->bmp_residual_m = residual;

  /* Use pressure to constrain drift even when sonar is absent. Keep the
   * barometric bias fixed during this interval to retain the sonar reference. */
  if (aiding && fabsf(residual) > BARO_COAST_MAX_RESIDUAL_M)
    return ALTITUDE_FUSION_REJECTED_INNOVATION;

  const float base_sigma = (aiding ? 0.28f : 0.50f) + 2.0f * dt;
  const float variance = base_sigma * base_sigma;
  float ph[N];
  const float projected = ProjectMeasurementCovariance(f, dt, true, ph);
  const float s = projected + variance;
  if (!isfinite(s) || s <= 0.0f) return ALTITUDE_FUSION_REJECTED_STATE;
  const float weight = fmaxf(1.0f, fabsf(residual) / (2.5f * sqrtf(s)));
  /* Consistent pressure observations can constrain residual IMU drift even
   * before sonar acquisition. Only a fresh sonar track can calibrate pressure bias. */
  const bool learn_accel_bias = anchored || fabsf(residual) <= 0.50f;
  return Correct(f, residual, projected + variance * weight * weight, ph, true, anchored,
                  learn_accel_bias,
                  aiding ? 0.080f : (learn_accel_bias ? 0.025f : 0.008f),
                  aiding ? 0.24f : (learn_accel_bias ? 0.08f : 0.035f))
      ? ALTITUDE_FUSION_ACCEPTED : ALTITUDE_FUSION_REJECTED_STATE;
}

void AltitudeFusion_CorrectBmp(AltitudeFusion_t *f, float altitude_m, uint32_t sample_ms)
{
  if (!f->flying) return;
  f->bmp_decision = CheckBmp(f, altitude_m, sample_ms);
  if (f->bmp_decision == ALTITUDE_FUSION_ACCEPTED)
  {
    f->bmp_accepted_ms = sample_ms;
    ++f->bmp_accepted;
    /* Qualify pressure observations separately from the numerical update. */
    if (fabsf(f->bmp_residual_m) <= BARO_COAST_MAX_RESIDUAL_M)
    {
      if (sample_ms - f->bmp_control_ms > BARO_COAST_MAX_BMP_AGE_MS)
        f->bmp_control_samples = 0U;
      if (f->bmp_control_samples < 2U) ++f->bmp_control_samples;
      f->bmp_control_ms = sample_ms;
      f->bmp_control_height_m = f->bmp_relative_m - f->state[BARO_BIAS];
    }
  }
  else ++f->bmp_rejected;
}

AltitudeFusionEstimate_t AltitudeFusion_GetEstimate(const AltitudeFusion_t *f,
                                                     bool optional_sonar)
{
  const uint32_t now = f->last_prediction_ms;
  AltitudeFusionEstimate_t result = {
    .height_m = f->state[HEIGHT], .velocity_ms = f->state[SPEED],
    .sigma_height_m = sqrtf(f->covariance[HEIGHT][HEIGHT]),
    .sigma_velocity_ms = sqrtf(f->covariance[SPEED][SPEED]),
    .accel_bias_ms2 = f->state[ACCEL_BIAS], .baro_bias_m = f->state[BARO_BIAS],
    .filtered_accel_ms2 = f->imu_used ? f->accel_filtered : NAN,
    .sonar_residual_m = f->sonar_residual_m, .bmp_residual_m = f->bmp_residual_m,
    .bmp_relative_m = f->bmp_relative_m, .bmp_sample_ms = f->bmp_sample_ms,
    .bmp_control_ms = f->bmp_control_ms, .bmp_control_height_m = f->bmp_control_height_m,
    .imu_age_ms = f->imu_seen && f->imu_good ? now - f->imu_ms : UINT32_MAX,
    .sonar_age_ms = f->sonar_accepted ? now - f->sonar_accepted_ms : UINT32_MAX,
    .bmp_age_ms = f->bmp_accepted ? now - f->bmp_accepted_ms : UINT32_MAX,
    .sonar_accepted = f->sonar_accepted, .sonar_rejected = f->sonar_rejected,
    .bmp_accepted = f->bmp_accepted, .bmp_rejected = f->bmp_rejected,
    .sonar_decision = f->sonar_decision, .bmp_decision = f->bmp_decision,
    .imu_used = f->imu_used, .offset_calibrated = f->offset_calibrated
  };
  if (optional_sonar)
  {
    if (!f->armed) return result;
    result.status = ALTITUDE_FUSION_INVALID;
    if (!f->flying || (f->prediction_good && !f->sonar_accepted && f->bmp_accepted < 2U &&
        now - f->flight_started_ms <= INITIAL_ACQUISITION_MS))
      result.status = ALTITUDE_FUSION_ACQUIRING;
    if (!f->flying || !f->prediction_good || !isfinite(result.height_m) ||
        result.height_m < 0.0f || !isfinite(result.velocity_ms))
      return result;

    const bool pressure_usable = f->bmp_control_samples >= 2U &&
        now - f->bmp_control_ms <= BARO_COAST_MAX_BMP_AGE_MS;
    const bool sonar_usable = f->sonar_accepted && !f->sonar_tilt_rejected &&
        result.sonar_age_ms <= ALTITUDE_FUSION_SONAR_FRESH_MS &&
        result.sigma_height_m <= CONTROL_MAX_HEIGHT_SIGMA_M;
    result.sonar_coasting = f->sonar_history_count >= SONAR_HISTORY_MIN_SAMPLES &&
        !f->sonar_tilt_rejected &&
        result.sonar_age_ms > ALTITUDE_FUSION_SONAR_FRESH_MS &&
        result.sonar_age_ms <= ALTITUDE_FUSION_SONAR_COAST_MS &&
        result.sigma_height_m <= SONAR_COAST_MAX_HEIGHT_SIGMA_M &&
        result.sigma_velocity_ms <= CONTROL_MAX_SPEED_SIGMA_MS;
    result.baro_aided = !sonar_usable && pressure_usable && f->imu_used &&
        result.sigma_height_m <= BARO_COAST_MAX_HEIGHT_SIGMA_M &&
        result.sigma_velocity_ms <= BARO_COAST_MAX_SPEED_SIGMA_MS;
    result.height_valid = (sonar_usable && result.sigma_velocity_ms <= 2.0f) ||
        result.sonar_coasting || result.baro_aided;
    result.velocity_valid = result.height_valid && result.sigma_velocity_ms <= CONTROL_MAX_SPEED_SIGMA_MS;
    if (result.height_valid)
      result.status = sonar_usable && pressure_usable && f->imu_used
          ? ALTITUDE_FUSION_FULL_FUSION : ALTITUDE_FUSION_DEGRADED;
    return result;
  }

  if (!f->armed) return result;
  if (!f->flying)
  {
    result.status = ALTITUDE_FUSION_ACQUIRING;
    return result;
  }

  result.status = ALTITUDE_FUSION_INVALID;
  if (!f->prediction_good) return result;
  if (!f->sonar_accepted && now - f->flight_started_ms <= INITIAL_ACQUISITION_MS)
    result.status = ALTITUDE_FUSION_ACQUIRING;
  if (!f->sonar_accepted || f->sonar_tilt_rejected || result.height_m < 0.0f ||
      result.sigma_velocity_ms > 2.0f) return result;

  const bool sonar_usable = result.sonar_age_ms <= ALTITUDE_FUSION_SONAR_FRESH_MS &&
      result.sigma_height_m <= CONTROL_MAX_HEIGHT_SIGMA_M;
  result.baro_aided = !sonar_usable && f->imu_used && f->bmp_accepted >= 2U &&
      result.bmp_age_ms <= BARO_COAST_MAX_BMP_AGE_MS &&
      result.sonar_age_ms <= BARO_COAST_MAX_SONAR_AGE_MS &&
      result.sigma_height_m <= BARO_COAST_MAX_HEIGHT_SIGMA_M &&
      result.sigma_velocity_ms <= BARO_COAST_MAX_SPEED_SIGMA_MS;
  result.height_valid = sonar_usable || result.baro_aided;
  result.velocity_valid = result.height_valid && f->imu_used &&
      result.sigma_velocity_ms <= CONTROL_MAX_SPEED_SIGMA_MS;
  if (sonar_usable && f->offset_calibrated && f->imu_used)
    result.status = ALTITUDE_FUSION_FULL_FUSION;
  else if (result.height_valid || (result.sonar_age_ms <= SONAR_LOCAL_RECOVERY_MS &&
           result.sigma_height_m <= 0.60f))
    result.status = ALTITUDE_FUSION_DEGRADED;
  return result;
}
