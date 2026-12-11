#ifndef ALTITUDE_FUSION_H
#define ALTITUDE_FUSION_H

#include <stdbool.h>
#include <stdint.h>

#define ALTITUDE_FUSION_BMP_INTERVAL_MS 100U
#define ALTITUDE_FUSION_IMU_BIAS_SAMPLE_COUNT 64U
#define ALTITUDE_FUSION_SONAR_FRESH_MS 300U
#define ALTITUDE_FUSION_SONAR_COAST_MS 500U
#define ALTITUDE_FUSION_SONAR_HISTORY 5U
#define ALTITUDE_FUSION_STATE_COUNT 4U

typedef enum {
  ALTITUDE_FUSION_UNINITIALIZED = 0,
  ALTITUDE_FUSION_ACQUIRING,
  ALTITUDE_FUSION_FULL_FUSION,
  ALTITUDE_FUSION_DEGRADED,
  ALTITUDE_FUSION_INVALID
} AltitudeFusionStatus_t;

typedef enum {
  ALTITUDE_FUSION_NO_SAMPLE = 0,
  ALTITUDE_FUSION_ACCEPTED,
  ALTITUDE_FUSION_CONFIRMING,
  ALTITUDE_FUSION_REJECTED_INPUT,
  ALTITUDE_FUSION_REJECTED_TIME,
  ALTITUDE_FUSION_REJECTED_INNOVATION,
  ALTITUDE_FUSION_REJECTED_STATE,
  ALTITUDE_FUSION_REJECTED_TILT
} AltitudeFusionDecision_t;

typedef struct {
  uint32_t timestamp_ms;
  uint32_t sequence;
  float pitch_deg, roll_deg;
  float ax_ms2, ay_ms2, az_ms2;
  bool valid;
  bool stationary;
} AltitudeFusionImu_t;

/* Latest diagnostics. Ages are UINT32_MAX when there is no accepted sample. */
typedef struct {
  float height_m, velocity_ms, sigma_height_m, sigma_velocity_ms;
  float accel_bias_ms2, baro_bias_m, filtered_accel_ms2;
  float sonar_residual_m, bmp_residual_m, bmp_relative_m, bmp_control_height_m;
  uint32_t bmp_control_ms;
  uint32_t imu_age_ms, sonar_age_ms, bmp_age_ms, bmp_sample_ms;
  uint32_t sonar_accepted, sonar_rejected, bmp_accepted, bmp_rejected;
  AltitudeFusionStatus_t status;
  AltitudeFusionDecision_t sonar_decision, bmp_decision;
  bool imu_used, offset_calibrated;
  bool height_valid, velocity_valid;
  bool sonar_coasting; /* Bounded prediction beyond the fresh echo window. */
  bool baro_aided; /* Pressure-backed diagnostic quality. */
} AltitudeFusionEstimate_t;

typedef struct {
  float state[ALTITUDE_FUSION_STATE_COUNT];
  float covariance[ALTITUDE_FUSION_STATE_COUNT][ALTITUDE_FUSION_STATE_COUNT];
  float preflight_accel, accel_zero, baro_reference, offset_m;
  float preflight_baro[7];
  float accel_filtered, sonar_candidate_m, sonar_candidate_residual_m, last_sonar_m;
  float sonar_history_m[ALTITUDE_FUSION_SONAR_HISTORY];
  uint32_t sonar_history_ms[ALTITUDE_FUSION_SONAR_HISTORY];
  float sonar_residual_m, bmp_residual_m, bmp_relative_m, bmp_control_height_m;
  uint32_t bmp_control_ms;
  uint8_t bmp_control_samples;
  uint32_t preflight_accel_ms, imu_sequence, imu_ms, last_prediction_ms, flight_started_ms;
  uint32_t sonar_sample_ms, bmp_sample_ms, sonar_accepted_ms, bmp_accepted_ms;
  uint32_t preflight_baro_ms, sonar_candidate_start_ms, sonar_candidate_ms;
  uint32_t sonar_accepted, sonar_rejected, bmp_accepted, bmp_rejected;
  uint8_t preflight_accel_count, preflight_baro_count, preflight_baro_next, sonar_candidates;
  uint8_t sonar_history_count, sonar_history_next;
  AltitudeFusionDecision_t sonar_decision, bmp_decision;
  bool armed, flying, accel_calibrated, offset_calibrated, imu_seen, imu_good, imu_used;
  bool sonar_seen, bmp_seen, prediction_good, sonar_pair, sonar_tilt_rejected;
} AltitudeFusion_t;

void AltitudeFusion_Reset(AltitudeFusion_t *fusion);
float AltitudeFusion_ProjectAcceleration(const AltitudeFusionImu_t *imu);
void AltitudeFusion_PreflightImu(AltitudeFusion_t *fusion, const AltitudeFusionImu_t *imu);
void AltitudeFusion_PreflightBmp(AltitudeFusion_t *fusion, float altitude_m, uint32_t now_ms);
void AltitudeFusion_Arm(AltitudeFusion_t *fusion, uint32_t now_ms,
                        float offset_m, bool offset_calibrated);
void AltitudeFusion_BeginFlight(AltitudeFusion_t *fusion, uint32_t now_ms);
void AltitudeFusion_Predict(AltitudeFusion_t *fusion, uint32_t now_ms,
                            const AltitudeFusionImu_t *imu);
AltitudeFusionDecision_t AltitudeFusion_CorrectSonar(
    AltitudeFusion_t *fusion, float range_m, float tilt_scale,
    uint32_t sample_ms, bool allow_reacquisition);
void AltitudeFusion_CorrectBmp(AltitudeFusion_t *fusion, float altitude_m,
                               uint32_t sample_ms);
AltitudeFusionEstimate_t AltitudeFusion_GetEstimate(const AltitudeFusion_t *fusion,
                                                     bool optional_sonar);

#endif
