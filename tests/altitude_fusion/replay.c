#include "AltitudeFusion.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEG 0.01745329252f
#define G 9.80665f

int main(int argc, char **argv)
{
  if (argc != 2 && argc != 3) return EXIT_FAILURE;
  const bool sonar_only = strcmp(argv[1], "sonar-only") == 0;
  const bool optional_sonar = sonar_only || strcmp(argv[1], "1") == 0;
  if (!optional_sonar && strcmp(argv[1], "0") != 0) return EXIT_FAILURE;
  char *end = NULL;
  const float offset = argc == 3 ? strtof(argv[2], &end) : 0.0f;
  if (argc == 3 && (end == argv[2] || *end != '\0' || !isfinite(offset) ||
                    offset < 0.0f || offset >= 4.0f)) return EXIT_FAILURE;

  AltitudeFusion_t f;
  AltitudeFusion_Reset(&f);
  unsigned now, seq, imu_time, imu_valid, echo_time, echo_new, bmp_time, bmp_new, allow;
  float elapsed, pitch, roll, ax, ay, az, raw_cm, bmp_cm;
  bool first = true;
  int fields;
  puts("elapsed_ms,fusion_cm,fusion_vz_ms,sigma_height_cm,sigma_vz_ms,accel_bias_ms2,"
       "baro_bias_m,filtered_accel_ms2,imu_used,sonar_offset_calibrated,fusion_status,"
       "control_height_valid,control_velocity_valid,control_height_baro_aided,"
       "imu_age_ms,sonar_age_ms,bmp_age_ms,sonar_decision,bmp_decision,sonar_residual_m,"
       "bmp_residual_m,sonar_accepted,sonar_rejected,bmp_accepted,bmp_rejected");
  while ((fields = scanf("%f %u %u %u %u %f %f %f %f %f %u %u %f %u %u %f %u",
           &elapsed, &now, &seq, &imu_time, &imu_valid, &pitch, &roll, &ax, &ay, &az,
           &echo_new, &echo_time, &raw_cm, &bmp_new, &bmp_time, &bmp_cm, &allow)) == 17)
  {
    if (first)
    {
      /* The archived takeoff starts after ARM. Supply a synthetic stationary
       * pre-arm record and zero-pressure reference for ARM-relative inputs. */
      for (unsigned i = 80U; !sonar_only && i > 0U; --i)
      {
        const uint32_t time = now - 10U * i;
        const float x = pitch * DEG, y = roll * DEG, specific_force = 0.883f * G;
        const AltitudeFusionImu_t preflight = {
            .timestamp_ms = time, .sequence = time, .pitch_deg = pitch, .roll_deg = roll,
            .ax_ms2 = -specific_force * cosf(x) * sinf(y), .ay_ms2 = specific_force * sinf(x),
            .az_ms2 = specific_force * cosf(x) * cosf(y), .valid = true, .stationary = true};
        AltitudeFusion_PreflightImu(&f, &preflight);
        if (i % 10U == 0U) AltitudeFusion_PreflightBmp(&f, 0.0f, time);
      }
      AltitudeFusion_Arm(&f, now, offset, argc == 3);
      AltitudeFusion_BeginFlight(&f, now);
      first = false;
    }
    const AltitudeFusionImu_t imu = {
        .timestamp_ms = imu_time, .sequence = seq, .pitch_deg = pitch, .roll_deg = roll,
        .ax_ms2 = ax * G, .ay_ms2 = ay * G, .az_ms2 = az * G, .valid = imu_valid != 0U};
    /* SensorAcquisition processes sonar before the final prediction at
     * publication. Approximate that gap by one tick on full-rate logs. */
    const unsigned correction_time = sonar_only && now - imu_time >= 1U &&
        now - imu_time <= 40U && (!echo_new || now != echo_time) ? now - 1U : now;
    AltitudeFusion_Predict(&f, correction_time, sonar_only ? NULL : &imu);
    if (echo_new)
    {
      const bool timely = imu_time - echo_time <= 40U || echo_time - imu_time <= 40U;
      const float tilt = imu_valid && timely ? cosf(pitch * DEG) * cosf(roll * DEG) : NAN;
      AltitudeFusion_CorrectSonar(&f, raw_cm * 0.01f, tilt, echo_time, allow != 0U);
    }
    if (sonar_only) AltitudeFusion_Predict(&f, now, NULL);
    else if (bmp_new) AltitudeFusion_CorrectBmp(&f, bmp_cm * 0.01f, bmp_time);
    const AltitudeFusionEstimate_t e = AltitudeFusion_GetEstimate(&f, optional_sonar);
    printf("%.3f,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.7g,%.7g,%u,%u,%u,%u\n",
           elapsed, e.height_m * 100.0f, e.velocity_ms, e.sigma_height_m * 100.0f,
           e.sigma_velocity_ms, e.accel_bias_ms2, e.baro_bias_m, e.filtered_accel_ms2,
           (unsigned)e.imu_used, (unsigned)e.offset_calibrated, (unsigned)e.status,
           (unsigned)e.height_valid, (unsigned)e.velocity_valid, (unsigned)e.baro_aided,
           (unsigned)e.imu_age_ms, (unsigned)e.sonar_age_ms, (unsigned)e.bmp_age_ms,
           echo_new ? (unsigned)e.sonar_decision : 0U, bmp_new ? (unsigned)e.bmp_decision : 0U,
           e.sonar_residual_m, e.bmp_residual_m, (unsigned)e.sonar_accepted,
           (unsigned)e.sonar_rejected, (unsigned)e.bmp_accepted, (unsigned)e.bmp_rejected);
  }
  return fields == EOF && !first ? EXIT_SUCCESS : EXIT_FAILURE;
}
