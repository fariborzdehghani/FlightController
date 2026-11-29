#include "VelocityEstimator.h"

#include "SensorConfig.h"
#include <math.h>
#include <stddef.h>

#define VELOCITY_ESTIMATOR_GZ_BIAS_STATIONARY_THRESHOLD_DPS 1.5
#define VELOCITY_ESTIMATOR_GZ_BIAS_ALPHA 0.01
#define VELOCITY_ESTIMATOR_GZ_BIAS_MIN_STATIONARY_SAMPLES 5U
#define VELOCITY_ESTIMATOR_SRF05_SAMPLE_MS 50U
#define VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS 300U
#define VELOCITY_ESTIMATOR_SRF05_MIN_TILT_SCALE 0.80
#define VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES 3U
#define VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M 0.08
#define VELOCITY_ESTIMATOR_SRF05_START_PAIR_TOLERANCE_M 0.02
#define VELOCITY_ESTIMATOR_SRF05_MOTION_GATE_ACCEL_MS2 4.0
#define VELOCITY_ESTIMATOR_SRF05_ACQUIRE_SAMPLES 8U
#define VELOCITY_ESTIMATOR_SRF05_MEASUREMENT_NOISE_M 0.01
/* Empirical echo scatter in flight grows with range. Base the allowance on
 * the track being tested so a distant spike cannot widen its own gate. */
#define VELOCITY_ESTIMATOR_SRF05_RELATIVE_NOISE 0.05
#define VELOCITY_ESTIMATOR_SRF05_MAX_NOISE_M 0.06
#define VELOCITY_ESTIMATOR_SRF05_MOTION_SIGMA 3.0
#define VELOCITY_ESTIMATOR_SRF05_MIN_INNOVATION_GATE_M 0.08
#define VELOCITY_ESTIMATOR_SRF05_INNOVATION_SIGMA 5.0
#define VELOCITY_ESTIMATOR_ACCEL_PROCESS_NOISE_MS2 0.8
#define VELOCITY_ESTIMATOR_SRF05_RECOVERY_SAMPLES 3U
#define VELOCITY_ESTIMATOR_SRF05_RECOVERY_MAX_MOTION_M 0.12
#define VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES 5U
#define VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SPAN_MS 250U
#define VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPAN_MS 500U
#define VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_OUTLIERS 2U
#define VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPEED_MS 1.0
#define VELOCITY_ESTIMATOR_SRF05_REACQUIRE_WINDOW_SIZE \
  (VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES + VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_OUTLIERS)
#define VELOCITY_ESTIMATOR_SRF05_CLUSTER_MIN_STALE_MS \
  (VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS + 2U * VELOCITY_ESTIMATOR_SRF05_SAMPLE_MS)
#define VELOCITY_ESTIMATOR_SRF05_TREND_WINDOW_MS 800U
#define VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY \
  (VELOCITY_ESTIMATOR_SRF05_TREND_WINDOW_MS / VELOCITY_ESTIMATOR_SRF05_SAMPLE_MS + 1U)
#define VELOCITY_ESTIMATOR_SRF05_TREND_LOCAL_DELAY_MS 240U
#define VELOCITY_ESTIMATOR_SRF05_TREND_MIN_ACCEPTED 2U
#define VELOCITY_ESTIMATOR_SRF05_TREND_MAX_SPEED_MS 2.0f
#define VELOCITY_ESTIMATOR_SRF05_TREND_GATE_M 0.18f
#define VELOCITY_ESTIMATOR_SRF05_ACCEL_TAU_S 0.07
#define VELOCITY_ESTIMATOR_SRF05_ACCEL_LIMIT_MS2 3.0
#define VELOCITY_ESTIMATOR_BMP280_SAMPLE_MS 100U
#define VELOCITY_ESTIMATOR_GRAVITY_MS2 9.80665
#define VELOCITY_ESTIMATOR_ACCEL_NORM_TOLERANCE_MS2 1.5
#define VELOCITY_ESTIMATOR_GYRO_STATIONARY_THRESHOLD_DPS 3.0
#define VELOCITY_ESTIMATOR_ACCEL_DEADBAND_MS2 0.12
#define VELOCITY_ESTIMATOR_MAX_ACCEL_MS2 30.0
#define VELOCITY_ESTIMATOR_MAX_SPEED_MS 15.0
#define VELOCITY_ESTIMATOR_MAX_ALTITUDE_SPEED_MS 8.0
#define VELOCITY_ESTIMATOR_ALTITUDE_FILTER_TAU_S 0.4
#define VELOCITY_ESTIMATOR_FUSION_TAU_S 1.0
#define VELOCITY_ESTIMATOR_ALTITUDE_MAX_GAP_MS 1000U
#define VELOCITY_ESTIMATOR_PI 3.14159265358979323846

static VelocityEstimatorEstimate_t estimate;

static double gyro_z_bias_dps;
static uint16_t gyro_z_stationary_samples;
static uint8_t gyro_z_bias_initialized;
static double vertical_acceleration_ms2;
static double vertical_acceleration_bias_ms2;
static double vertical_tilt_scale;
static uint8_t vertical_acceleration_bias_samples;
static uint8_t vertical_acceleration_bias_initialized;
static double srf05_filtered_acceleration_ms2;

static double previous_vertical_altitude_m;
static double filtered_altitude_velocity_ms;
static uint32_t previous_vertical_altitude_ms;
static uint32_t last_bmp280_sample_ms;
static uint8_t have_previous_vertical_altitude;

enum
{
  VELOCITY_ESTIMATOR_STATE_ALTITUDE = 0,
  VELOCITY_ESTIMATOR_STATE_VELOCITY,
  VELOCITY_ESTIMATOR_STATE_ACCEL_BIAS,
  VELOCITY_ESTIMATOR_STATE_COUNT
};

static double velocity_state[VELOCITY_ESTIMATOR_STATE_COUNT];
static double velocity_covariance[VELOCITY_ESTIMATOR_STATE_COUNT]
                                  [VELOCITY_ESTIMATOR_STATE_COUNT];
static double srf05_median_altitude_m[
    VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES];
static uint8_t srf05_median_count;
static uint8_t srf05_median_index;
static uint8_t srf05_filter_initialized;
static uint8_t srf05_filter_inliers;
static uint32_t last_srf05_filter_update_ms;
static uint32_t last_srf05_raw_sample_ms;
static uint8_t srf05_have_raw_sample;
static double last_srf05_accepted_altitude_m;
static double last_srf05_accepted_velocity_ms;
static double srf05_recovery_altitude_m;
static uint32_t srf05_recovery_sample_ms;
static uint8_t srf05_recovery_samples;
static uint8_t srf05_reacquisition_allowed;
static uint8_t srf05_track_reacquired;
static struct
{
  uint32_t time_ms;
  float height_m;
  uint8_t accepted;
} srf05_echoes[VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY];
static uint8_t srf05_echo_count;
static uint8_t srf05_echo_next;
static struct
{
  double altitude_m[VELOCITY_ESTIMATOR_SRF05_REACQUIRE_WINDOW_SIZE];
  uint32_t timestamp_ms[VELOCITY_ESTIMATOR_SRF05_REACQUIRE_WINDOW_SIZE];
  uint8_t count;
  uint8_t next;
} srf05_reacquisition_window;
static struct
{
  double first_altitude_m;
  double altitude_m;
  double velocity_ms;
  uint32_t first_ms;
  uint32_t last_ms;
  uint8_t samples;
  uint8_t outliers;
} srf05_reacquisition;

static void VelocityEstimator_ClearSrf05Reacquisition(void)
{
  srf05_reacquisition.samples = 0U;
  srf05_reacquisition_window.count = 0U;
  srf05_reacquisition_window.next = 0U;
}

static double VelocityEstimator_Clamp(double value, double minimum,
                                      double maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

static void VelocityEstimator_ResetGyroZ(void)
{
  gyro_z_bias_dps = 0.0;
  gyro_z_stationary_samples = 0U;
  gyro_z_bias_initialized = 0U;
}

void VelocityEstimator_ResetSrf05Filter(void)
{
  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    velocity_state[row] = 0.0;
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      velocity_covariance[row][column] = 0.0;
    }
  }

  for (uint8_t sample = 0U;
       sample < VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES; sample++)
  {
    srf05_median_altitude_m[sample] = 0.0;
  }

  srf05_median_count = 0U;
  srf05_median_index = 0U;
  srf05_filter_initialized = 0U;
  srf05_filter_inliers = 0U;
  last_srf05_filter_update_ms = 0U;
  last_srf05_raw_sample_ms = 0U;
  srf05_have_raw_sample = 0U;
  last_srf05_accepted_altitude_m = 0.0;
  last_srf05_accepted_velocity_ms = 0.0;
  srf05_recovery_samples = 0U;
  srf05_track_reacquired = 0U;
  srf05_echo_count = 0U;
  srf05_echo_next = 0U;
  srf05_filtered_acceleration_ms2 = 0.0;
  VelocityEstimator_ClearSrf05Reacquisition();
  estimate.vertical_velocity_ms = 0.0;
  estimate.vertical_velocity_valid = 0U;
  estimate.srf05_altitude_valid = 0U;
}

void VelocityEstimator_ResetVertical(void)
{
  estimate.vertical_velocity_ms = 0.0;
  estimate.vertical_velocity_valid = 0U;
  estimate.srf05_altitude_valid = 0U;

  if (SENSOR_MPU6050_ENABLED)
  {
    vertical_acceleration_ms2 = 0.0;
    vertical_acceleration_bias_ms2 = 0.0;
    vertical_tilt_scale = 1.0;
    vertical_acceleration_bias_samples = 0U;
    vertical_acceleration_bias_initialized = 0U;
  }

  if (SENSOR_BMP280_ENABLED && !SENSOR_SRF05_ENABLED)
  {
    previous_vertical_altitude_m = 0.0;
    filtered_altitude_velocity_ms = 0.0;
    previous_vertical_altitude_ms = 0U;
    last_bmp280_sample_ms = 0U;
    have_previous_vertical_altitude = 0U;
  }

  if (SENSOR_SRF05_ENABLED)
  {
    VelocityEstimator_ResetSrf05Filter();
  }
}

void VelocityEstimator_Init(void)
{
  srf05_reacquisition_allowed = 0U;
  if (SENSOR_MPU6050_ENABLED)
  {
    VelocityEstimator_ResetGyroZ();
  }
  estimate.srf05_altitude_cm = 0.0;
  VelocityEstimator_ResetVertical();
}

void VelocityEstimator_SetSrf05ReacquisitionAllowed(uint8_t allowed)
{
  srf05_reacquisition_allowed = allowed != 0U;
  if (!srf05_reacquisition_allowed)
  {
    VelocityEstimator_ClearSrf05Reacquisition();
  }
}

double VelocityEstimator_CorrectGyroZ(double raw_gyro_z_dps)
{
  if (SENSOR_MPU6050_ENABLED)
  {
    if (fabs(raw_gyro_z_dps) <
        VELOCITY_ESTIMATOR_GZ_BIAS_STATIONARY_THRESHOLD_DPS)
    {
      if (gyro_z_stationary_samples <
          VELOCITY_ESTIMATOR_GZ_BIAS_MIN_STATIONARY_SAMPLES)
      {
        gyro_z_stationary_samples++;
      }

      if (!gyro_z_bias_initialized)
      {
        gyro_z_bias_dps +=
            (raw_gyro_z_dps - gyro_z_bias_dps) /
            (double)gyro_z_stationary_samples;
        if (gyro_z_stationary_samples >=
            VELOCITY_ESTIMATOR_GZ_BIAS_MIN_STATIONARY_SAMPLES)
        {
          gyro_z_bias_initialized = 1U;
        }
      }
      else
      {
        gyro_z_bias_dps += VELOCITY_ESTIMATOR_GZ_BIAS_ALPHA *
                           (raw_gyro_z_dps - gyro_z_bias_dps);
      }
    }
    else
    {
      if (!gyro_z_bias_initialized)
      {
        gyro_z_bias_dps = 0.0;
      }
      gyro_z_stationary_samples = 0U;
    }

    if (gyro_z_bias_initialized)
    {
      return raw_gyro_z_dps - gyro_z_bias_dps;
    }
  }

  return raw_gyro_z_dps;
}

void VelocityEstimator_UpdateImu(
    const VelocityEstimatorImuSample_t *imu_sample)
{
  if (!SENSOR_MPU6050_ENABLED)
  {
    (void)imu_sample;
    return;
  }

  if (imu_sample == NULL)
  {
    vertical_acceleration_ms2 = 0.0;
    return;
  }

  const double mpu_angle_x_rad =
      imu_sample->mpu_angle_x_deg * VELOCITY_ESTIMATOR_PI / 180.0;
  const double mpu_angle_y_rad =
      imu_sample->mpu_angle_y_deg * VELOCITY_ESTIMATOR_PI / 180.0;
  const double sin_angle_x = sin(mpu_angle_x_rad);
  const double cos_angle_x = cos(mpu_angle_x_rad);
  const double sin_angle_y = sin(mpu_angle_y_rad);
  const double cos_angle_y = cos(mpu_angle_y_rad);

  vertical_tilt_scale = VelocityEstimator_Clamp(cos_angle_x * cos_angle_y,
                                                 0.0, 1.0);

  /* MPU6050_ReadAll defines angle X as
   * atan(Ay / sqrt(Ax^2 + Az^2)) and angle Y as atan2(-Ax, Az).
   * These definitions imply the sensor-frame upward unit vector
   * [-cos(X)sin(Y), sin(X), cos(X)cos(Y)]. */
  const double specific_force_up =
      (-cos_angle_x * sin_angle_y *
       imu_sample->acceleration_x_ms2) +
      (sin_angle_x * imu_sample->acceleration_y_ms2) +
      (cos_angle_x * cos_angle_y *
       imu_sample->acceleration_z_ms2);
  const double raw_vertical_acceleration_ms2 =
      specific_force_up - VELOCITY_ESTIMATOR_GRAVITY_MS2;

  if (!isfinite(raw_vertical_acceleration_ms2))
  {
    vertical_acceleration_ms2 = 0.0;
    return;
  }

  if (!vertical_acceleration_bias_initialized)
  {
    const double acceleration_norm_ms2 =
        sqrt((imu_sample->acceleration_x_ms2 *
              imu_sample->acceleration_x_ms2) +
             (imu_sample->acceleration_y_ms2 *
              imu_sample->acceleration_y_ms2) +
             (imu_sample->acceleration_z_ms2 *
              imu_sample->acceleration_z_ms2));
    const uint8_t stationary =
        fabs(acceleration_norm_ms2 - VELOCITY_ESTIMATOR_GRAVITY_MS2) <=
            VELOCITY_ESTIMATOR_ACCEL_NORM_TOLERANCE_MS2 &&
        fabs(imu_sample->gyro_x_dps) <=
            VELOCITY_ESTIMATOR_GYRO_STATIONARY_THRESHOLD_DPS &&
        fabs(imu_sample->gyro_y_dps) <=
            VELOCITY_ESTIMATOR_GYRO_STATIONARY_THRESHOLD_DPS &&
        fabs(imu_sample->gyro_z_dps) <=
            VELOCITY_ESTIMATOR_GYRO_STATIONARY_THRESHOLD_DPS;

    if (!stationary)
    {
      vertical_acceleration_bias_ms2 = 0.0;
      vertical_acceleration_bias_samples = 0U;
      vertical_acceleration_ms2 = 0.0;
      return;
    }

    vertical_acceleration_bias_samples++;
    vertical_acceleration_bias_ms2 +=
        (raw_vertical_acceleration_ms2 -
         vertical_acceleration_bias_ms2) /
        (double)vertical_acceleration_bias_samples;

    if (vertical_acceleration_bias_samples <
        VELOCITY_ESTIMATOR_ACCEL_BIAS_SAMPLE_COUNT)
    {
      vertical_acceleration_ms2 = 0.0;
      return;
    }

    vertical_acceleration_bias_initialized = 1U;
  }

  vertical_acceleration_ms2 =
      raw_vertical_acceleration_ms2 - vertical_acceleration_bias_ms2;
}

static VelocityEstimatorSrf05Result_t VelocityEstimator_FilterSrf05Altitude(
    double altitude_m, uint32_t sample_time_ms, double *filtered_altitude_m)
{
  if (filtered_altitude_m == NULL || !isfinite(altitude_m))
  {
    return VELOCITY_ESTIMATOR_SRF05_REJECTED;
  }

  uint32_t elapsed_ms = VELOCITY_ESTIMATOR_SRF05_SAMPLE_MS;
  if (srf05_have_raw_sample)
  {
    elapsed_ms = sample_time_ms - last_srf05_raw_sample_ms;
    if (elapsed_ms == 0U || elapsed_ms > INT32_MAX)
    {
      return VELOCITY_ESTIMATOR_SRF05_BAD_TIMESTAMP;
    }
    if (elapsed_ms > VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS)
    {
      srf05_median_count = 0U;
      srf05_median_index = 0U;
      srf05_echo_count = 0U;
    }
  }
  last_srf05_raw_sample_ms = sample_time_ms;
  srf05_have_raw_sample = 1U;

  srf05_echoes[srf05_echo_next].time_ms = sample_time_ms;
  srf05_echoes[srf05_echo_next].height_m = (float)altitude_m;
  srf05_echoes[srf05_echo_next].accepted = 0U;
  srf05_echo_next = (uint8_t)((srf05_echo_next + 1U) % VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY);
  if (srf05_echo_count < VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY) srf05_echo_count++;

  if (srf05_filter_initialized)
  {
    /* Tracking uses only the accepted echo history and prediction below.
     * Rejected raw spikes must not enter a median and veto the next real echo. */
    *filtered_altitude_m = altitude_m;
    return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
  }

  /* Two closely matching, consecutive pings can establish the first height
   * during acquisition. Vertical speed and liftoff have their own checks. */
  if (srf05_reacquisition_allowed && srf05_median_count > 0U &&
      elapsed_ms <= 2U * VELOCITY_ESTIMATOR_SRF05_SAMPLE_MS)
  {
    const uint8_t previous_index = (srf05_median_index +
        VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES - 1U) % VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES;
    const double previous_m = srf05_median_altitude_m[previous_index];
    if (fabs(previous_m - altitude_m) <= VELOCITY_ESTIMATOR_SRF05_START_PAIR_TOLERANCE_M)
    {
      *filtered_altitude_m = altitude_m;
      return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
    }
  }

  srf05_median_altitude_m[srf05_median_index] = altitude_m;
  srf05_median_index =
      (uint8_t)((srf05_median_index + 1U) %
                VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES);
  if (srf05_median_count < VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES)
  {
    srf05_median_count++;
  }

  if (srf05_median_count < VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES)
  {
    return VELOCITY_ESTIMATOR_SRF05_MEDIAN_WARMUP;
  }

  const double first = srf05_median_altitude_m[0];
  const double second = srf05_median_altitude_m[1];
  const double third = srf05_median_altitude_m[2];

  if ((first >= second && first <= third) ||
      (first <= second && first >= third))
  {
    *filtered_altitude_m = first;
  }
  else if ((second >= first && second <= third) ||
           (second <= first && second >= third))
  {
    *filtered_altitude_m = second;
  }
  else
  {
    *filtered_altitude_m = third;
  }

  /* Initial acquisition has no trusted prediction yet. Require a coherent
   * three-echo window instead of treating one member as a validated surface. */
  for (uint8_t i = 0U; i < VELOCITY_ESTIMATOR_SRF05_MEDIAN_SAMPLES; i++)
  {
    if (fabs(srf05_median_altitude_m[i] - *filtered_altitude_m) >
        VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M)
    {
      return VELOCITY_ESTIMATOR_SRF05_MOTION_REJECTED;
    }
  }

  *filtered_altitude_m = altitude_m;
  return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
}

static double VelocityEstimator_Srf05Noise(double track_height_m)
{
  return VelocityEstimator_Clamp(
      track_height_m * VELOCITY_ESTIMATOR_SRF05_RELATIVE_NOISE,
      VELOCITY_ESTIMATOR_SRF05_MEASUREMENT_NOISE_M,
      VELOCITY_ESTIMATOR_SRF05_MAX_NOISE_M);
}

static void VelocityEstimator_InitializeSrf05Filter(
    double altitude_m, uint32_t sample_time_ms)
{
  velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE] = altitude_m;
  velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY] = 0.0;

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      velocity_covariance[row][column] = 0.0;
    }
  }

  const double noise_m = VelocityEstimator_Srf05Noise(altitude_m);
  const double altitude_variance = noise_m * noise_m;
  velocity_covariance[VELOCITY_ESTIMATOR_STATE_ALTITUDE]
                     [VELOCITY_ESTIMATOR_STATE_ALTITUDE] =
      altitude_variance;
  velocity_covariance[VELOCITY_ESTIMATOR_STATE_VELOCITY]
                     [VELOCITY_ESTIMATOR_STATE_VELOCITY] = 0.25;
  velocity_covariance[VELOCITY_ESTIMATOR_STATE_ACCEL_BIAS]
                     [VELOCITY_ESTIMATOR_STATE_ACCEL_BIAS] = 0.09;
  srf05_filter_initialized = 1U;
  srf05_filter_inliers = 1U;
  last_srf05_filter_update_ms = sample_time_ms;
  last_srf05_accepted_altitude_m = altitude_m;
  last_srf05_accepted_velocity_ms = 0.0;
  srf05_recovery_samples = 0U;
  VelocityEstimator_ClearSrf05Reacquisition();
  estimate.vertical_velocity_ms = 0.0;
  estimate.vertical_velocity_valid = 0U;
}

typedef struct
{
  float time_s;
  float height_m;
  uint8_t accepted;
} Srf05TrendPoint_t;

typedef struct
{
  float height_m;
  float speed_ms;
  float mean_squared_error;
  uint8_t matches;
  uint8_t anchors;
} Srf05TrendFit_t;

static float VelocityEstimator_TrendMedian(float *heights, uint8_t count)
{
  for (uint8_t i = 1U; i < count; i++)
  {
    const float height = heights[i];
    uint8_t j = i;
    while (j > 0U && heights[j - 1U] > height)
    {
      heights[j] = heights[j - 1U];
      j--;
    }
    heights[j] = height;
  }
  return 0.5f * (heights[(count - 1U) / 2U] + heights[count / 2U]);
}

static void VelocityEstimator_CheckSrf05Trend(
    const Srf05TrendPoint_t *points, uint8_t count, uint8_t required_matches,
    int8_t last_anchor, float gate_m, float height_m, float speed_ms,
    Srf05TrendFit_t *best)
{
  if (fabsf(points[0].height_m - height_m) > gate_m) return;

  float sum_time = 0.0f, sum_height = 0.0f;
  float sum_time_squared = 0.0f, sum_time_height = 0.0f;
  uint8_t matches = 0U, anchors = 0U;
  uint8_t new_matches = 0U;
  float oldest_time = 0.0f;
  uint32_t matched_points = 0U;
  for (uint8_t i = 0U; i < count; i++)
  {
    const float time = points[i].time_s;
    const float height = points[i].height_m;
    if (fabsf(height - (height_m + speed_ms * time)) > gate_m) continue;
    matches++;
    anchors += points[i].accepted;
    new_matches += last_anchor >= 0 && i < (uint8_t)last_anchor;
    oldest_time = time;
    matched_points |= (uint32_t)1U << i;
    sum_time += time;
    sum_height += height;
    sum_time_squared += time * time;
    sum_time_height += time * height;
  }
  if (matches < required_matches || matches < best->matches ||
      oldest_time > -(float)VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SPAN_MS * 0.001f ||
      (last_anchor >= 0 && (anchors < 2U ||
                           !(matched_points & ((uint32_t)1U << last_anchor)) ||
                           (points[last_anchor].time_s <
                                -(float)VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS * 0.001f &&
                            new_matches < 2U))))
    return;

  /* Refit just the matching points and ensure the refit still admits them. */
  const float denominator = matches * sum_time_squared - sum_time * sum_time;
  speed_ms = (matches * sum_time_height - sum_time * sum_height) / denominator;
  height_m = (sum_height - speed_ms * sum_time) / matches;
  if (!isfinite(speed_ms) || fabsf(speed_ms) > VELOCITY_ESTIMATOR_SRF05_TREND_MAX_SPEED_MS ||
      !isfinite(height_m) || height_m <= 0.0f)
    return;
  float squared_error = 0.0f;
  for (uint8_t i = 0U; i < count; i++)
  {
    if (!(matched_points & ((uint32_t)1U << i))) continue;
    const float error = points[i].height_m - (height_m + speed_ms * points[i].time_s);
    if (fabsf(error) > gate_m) return;
    squared_error += error * error;
  }
  const float mean_squared_error = squared_error / matches;
  if (matches > best->matches || anchors > best->anchors ||
      (anchors == best->anchors && mean_squared_error < best->mean_squared_error))
  {
    *best = (Srf05TrendFit_t){height_m, speed_ms, mean_squared_error, matches, anchors};
  }
}

static uint8_t VelocityEstimator_TrySrf05Trend(uint32_t sample_time_ms, uint8_t anchored)
{
  const uint32_t stale_ms = sample_time_ms - last_srf05_filter_update_ms;
  const uint32_t window_ms = anchored ? VELOCITY_ESTIMATOR_SRF05_TREND_WINDOW_MS
      : VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPAN_MS;
  const uint8_t capacity = VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY;
  const uint8_t limit = anchored ? capacity : VELOCITY_ESTIMATOR_SRF05_REACQUIRE_WINDOW_SIZE;
  const uint8_t required_matches = anchored ? 4U : VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES;
  Srf05TrendPoint_t points[VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY];
  float heights[VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY];
  uint8_t count = 0U, height_count = 0U;
  int8_t last_anchor = -1;
  for (uint8_t i = 0U; i < srf05_echo_count && i < limit; i++)
  {
    const uint8_t index = (uint8_t)((srf05_echo_next + capacity - 1U - i) % capacity);
    const uint32_t age_ms = sample_time_ms - srf05_echoes[index].time_ms;
    if (age_ms > window_ms || (!anchored && age_ms >= stale_ms)) break;
    const uint8_t accepted = anchored && srf05_echoes[index].accepted;
    if (accepted && last_anchor < 0) last_anchor = (int8_t)count;
    const float height = srf05_echoes[index].height_m;
    points[count++] = (Srf05TrendPoint_t){-(float)age_ms * 0.001f, height, accepted};
    if (!anchored || accepted || i == 0U) heights[height_count++] = height;
  }
  if (count < required_matches || (anchored && height_count < 3U)) return 0U;

  /* A wider track uses five recent echoes. A local track may span missing
   * or contradictory pings, provided two accepted echoes anchor the fit. */
  const float gate_m = anchored ? (float)fmax(VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M,
      VELOCITY_ESTIMATOR_SRF05_MOTION_SIGMA *
      VelocityEstimator_Srf05Noise(velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE]))
      : VELOCITY_ESTIMATOR_SRF05_TREND_GATE_M;
  Srf05TrendFit_t best = {0};
  VelocityEstimator_CheckSrf05Trend(points, count, required_matches, last_anchor,
      gate_m, VelocityEstimator_TrendMedian(heights, height_count), 0.0f, &best);
  for (uint8_t i = 0U; i < count; i++)
  {
    for (uint8_t j = i + 1U; j < count; j++)
    {
      const float gap_s = points[i].time_s - points[j].time_s;
      if (gap_s < 0.0499f || (anchored && !points[i].accepted && !points[j].accepted))
        continue;
      const float slope = (points[i].height_m - points[j].height_m) / gap_s;
      const float speed = fmaxf(-VELOCITY_ESTIMATOR_SRF05_TREND_MAX_SPEED_MS,
          fminf(VELOCITY_ESTIMATOR_SRF05_TREND_MAX_SPEED_MS, slope));
      float height = points[j].height_m - speed * points[j].time_s;
      if (!anchored)
      {
        for (uint8_t k = 0U; k < count; k++)
          heights[k] = points[k].height_m - speed * points[k].time_s;
        height = VelocityEstimator_TrendMedian(heights, count);
      }
      VelocityEstimator_CheckSrf05Trend(points, count, required_matches, last_anchor,
          gate_m, height, speed, &best);
    }
  }
  if (best.matches == 0U) return 0U;

  VelocityEstimator_InitializeSrf05Filter(best.height_m, sample_time_ms);
  velocity_covariance[VELOCITY_ESTIMATOR_STATE_ALTITUDE]
                     [VELOCITY_ESTIMATOR_STATE_ALTITUDE] = 0.06 * 0.06;
  velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY] = best.speed_ms;
  last_srf05_accepted_altitude_m = points[0].height_m;
  last_srf05_accepted_velocity_ms = best.speed_ms;
  estimate.vertical_velocity_ms = best.speed_ms;
  srf05_track_reacquired = 1U;
  return 1U;
}

static void VelocityEstimator_PredictSrf05(double dt, uint32_t now_ms)
{
  if (!isfinite(dt) || dt <= 0.0) return;
  const uint8_t use_acceleration = SENSOR_MPU6050_ENABLED &&
      vertical_acceleration_bias_initialized;
  if (use_acceleration)
  {
    const double accel_ms2 = VelocityEstimator_Clamp(vertical_acceleration_ms2,
        -VELOCITY_ESTIMATOR_SRF05_ACCEL_LIMIT_MS2, VELOCITY_ESTIMATOR_SRF05_ACCEL_LIMIT_MS2);
    srf05_filtered_acceleration_ms2 += dt /
        (VELOCITY_ESTIMATOR_SRF05_ACCEL_TAU_S + dt) *
        (accel_ms2 - srf05_filtered_acceleration_ms2);
  }

  if (!srf05_filter_initialized)
  {
    estimate.vertical_velocity_ms = 0.0;
    estimate.vertical_velocity_valid = 0U;
    return;
  }

  if ((now_ms - last_srf05_filter_update_ms) >
      VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS)
  {
    /* Preserve the trusted reference. Recovery uses separate confirmation
     * gates; merely becoming stale must not validate a different surface. */
    estimate.srf05_altitude_valid = 0U;
    estimate.vertical_velocity_valid = 0U;
    return;
  }

  /* The calibrated IMU predicts between recent sonar updates. The window
   * above bounds drift and requires a fresh echo when tracking resumes. */
  const double half_dt_squared = 0.5 * dt * dt;
  const double acceleration_ms2 = use_acceleration ? VelocityEstimator_Clamp(
      srf05_filtered_acceleration_ms2 - velocity_state[VELOCITY_ESTIMATOR_STATE_ACCEL_BIAS],
      -VELOCITY_ESTIMATOR_SRF05_ACCEL_LIMIT_MS2, VELOCITY_ESTIMATOR_SRF05_ACCEL_LIMIT_MS2) : 0.0;
  velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE] +=
      velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY] * dt +
      half_dt_squared * acceleration_ms2;
  velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY] += dt * acceleration_ms2;

  double transition[VELOCITY_ESTIMATOR_STATE_COUNT]
                   [VELOCITY_ESTIMATOR_STATE_COUNT] = {
                       {1.0, dt, use_acceleration ? -half_dt_squared : 0.0},
                       {0.0, 1.0, use_acceleration ? -dt : 0.0},
                       {0.0, 0.0, 1.0}};

  double transition_covariance[VELOCITY_ESTIMATOR_STATE_COUNT]
                              [VELOCITY_ESTIMATOR_STATE_COUNT] = {{0.0}};
  double predicted_covariance[VELOCITY_ESTIMATOR_STATE_COUNT]
                             [VELOCITY_ESTIMATOR_STATE_COUNT] = {{0.0}};

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      for (uint8_t index = 0U; index < VELOCITY_ESTIMATOR_STATE_COUNT;
           index++)
      {
        transition_covariance[row][column] +=
            transition[row][index] * velocity_covariance[index][column];
      }
    }
  }

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      for (uint8_t index = 0U; index < VELOCITY_ESTIMATOR_STATE_COUNT;
           index++)
      {
        predicted_covariance[row][column] +=
            transition_covariance[row][index] * transition[column][index];
      }
    }
  }

  const double acceleration_variance =
      use_acceleration ? 4.0 : VELOCITY_ESTIMATOR_ACCEL_PROCESS_NOISE_MS2 *
                               VELOCITY_ESTIMATOR_ACCEL_PROCESS_NOISE_MS2;
  predicted_covariance[VELOCITY_ESTIMATOR_STATE_ALTITUDE]
                      [VELOCITY_ESTIMATOR_STATE_ALTITUDE] +=
      half_dt_squared * half_dt_squared * acceleration_variance;
  predicted_covariance[VELOCITY_ESTIMATOR_STATE_ALTITUDE]
                      [VELOCITY_ESTIMATOR_STATE_VELOCITY] +=
      half_dt_squared * dt * acceleration_variance;
  predicted_covariance[VELOCITY_ESTIMATOR_STATE_VELOCITY]
                      [VELOCITY_ESTIMATOR_STATE_ALTITUDE] +=
      half_dt_squared * dt * acceleration_variance;
  predicted_covariance[VELOCITY_ESTIMATOR_STATE_VELOCITY]
                      [VELOCITY_ESTIMATOR_STATE_VELOCITY] +=
      dt * dt * acceleration_variance;
  if (use_acceleration)
  {
    predicted_covariance[VELOCITY_ESTIMATOR_STATE_ACCEL_BIAS]
                        [VELOCITY_ESTIMATOR_STATE_ACCEL_BIAS] += 0.01 * dt;
  }
  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      velocity_covariance[row][column] =
          predicted_covariance[row][column];
    }
  }

  velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY] =
      VelocityEstimator_Clamp(
          velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY],
          -VELOCITY_ESTIMATOR_MAX_SPEED_MS,
          VELOCITY_ESTIMATOR_MAX_SPEED_MS);
  if (!isfinite(velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE]) ||
      velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE] < 0.0)
  {
    /* A downward extrapolation cannot be a usable negative distance. Keep
     * the cached output invalid until a real echo establishes height again. */
    estimate.srf05_altitude_valid = 0U;
    estimate.vertical_velocity_valid = 0U;
    return;
  }
  estimate.vertical_velocity_ms =
      velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY];
  if (estimate.srf05_altitude_valid)
  {
    estimate.srf05_altitude_cm =
        velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE] * 100.0;
  }
}

static uint8_t VelocityEstimator_TryRecoverSrf05(
    double altitude_m, uint32_t sample_time_ms)
{
  /* Prediction can be wrong after motion or a dropout. Recover only near an
   * independently retained accepted echo; elapsed time never opens the gate
   * indefinitely toward a different reflecting surface. */
  const double age_s = fmin(
      (double)(sample_time_ms - last_srf05_filter_update_ms) / 1000.0,
      (double)VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS / 1000.0);
  const double speed_ms = fabs(last_srf05_accepted_velocity_ms);
  const double recovery_gate_m =
      VELOCITY_ESTIMATOR_SRF05_MIN_INNOVATION_GATE_M +
      fmin(speed_ms * age_s,
           VELOCITY_ESTIMATOR_SRF05_RECOVERY_MAX_MOTION_M);
  if (fabs(altitude_m - last_srf05_accepted_altitude_m) > recovery_gate_m)
  {
    srf05_recovery_samples = 0U;
    return 0U;
  }

  const uint32_t gap_ms = sample_time_ms - srf05_recovery_sample_ms;
  const double gap_s = (double)gap_ms / 1000.0;
  const double local_gate_m = VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M +
      speed_ms * gap_s + 0.5 * VELOCITY_ESTIMATOR_SRF05_MOTION_GATE_ACCEL_MS2 *
                              gap_s * gap_s;
  if (srf05_recovery_samples == 0U ||
      gap_ms > VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS ||
      fabs(altitude_m - srf05_recovery_altitude_m) > local_gate_m)
  {
    srf05_recovery_samples = 0U;
  }
  srf05_recovery_altitude_m = altitude_m;
  srf05_recovery_sample_ms = sample_time_ms;
  srf05_recovery_samples++;
  if (srf05_recovery_samples < VELOCITY_ESTIMATOR_SRF05_RECOVERY_SAMPLES)
  {
    return 0U;
  }

  VelocityEstimator_InitializeSrf05Filter(altitude_m, sample_time_ms);
  return 1U;
}

static void VelocityEstimator_StartSrf05Reacquisition(
    double altitude_m, uint32_t sample_time_ms)
{
  srf05_reacquisition.first_altitude_m = altitude_m;
  srf05_reacquisition.altitude_m = altitude_m;
  srf05_reacquisition.velocity_ms = 0.0;
  srf05_reacquisition.first_ms = sample_time_ms;
  srf05_reacquisition.last_ms = sample_time_ms;
  srf05_reacquisition.samples = 1U;
  srf05_reacquisition.outliers = 0U;
}

static uint8_t VelocityEstimator_HasSrf05EchoCluster(
    double altitude_m, uint32_t sample_time_ms)
{
  const uint8_t capacity = VELOCITY_ESTIMATOR_SRF05_REACQUIRE_WINDOW_SIZE;
  const uint8_t slot = srf05_reacquisition_window.next;
  srf05_reacquisition_window.altitude_m[slot] = altitude_m;
  srf05_reacquisition_window.timestamp_ms[slot] = sample_time_ms;
  srf05_reacquisition_window.next = (uint8_t)((slot + 1U) % capacity);
  if (srf05_reacquisition_window.count < capacity)
  {
    srf05_reacquisition_window.count++;
  }
  /* Give the moving candidate two more pings after the accepted track ages out. */
  if (srf05_reacquisition_window.count < VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES ||
      sample_time_ms - last_srf05_filter_update_ms <=
          VELOCITY_ESTIMATOR_SRF05_CLUSTER_MIN_STALE_MS)
  {
    return 0U;
  }

  double sorted[VELOCITY_ESTIMATOR_SRF05_REACQUIRE_WINDOW_SIZE];
  uint8_t count = 0U;
  for (uint8_t i = 0U; i < srf05_reacquisition_window.count; i++)
  {
    const uint8_t index = (uint8_t)((slot + capacity - i) % capacity);
    if (sample_time_ms - srf05_reacquisition_window.timestamp_ms[index] >
        VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPAN_MS)
    {
      break;
    }
    if (i > 0U && srf05_reacquisition_window.timestamp_ms[(index + 1U) % capacity] -
        srf05_reacquisition_window.timestamp_ms[index] >
            VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS)
    {
      break;
    }
    const double height_m = srf05_reacquisition_window.altitude_m[index];
    uint8_t insert = count;
    while (insert > 0U && sorted[insert - 1U] > height_m)
    {
      sorted[insert] = sorted[insert - 1U];
      insert--;
    }
    sorted[insert] = height_m;
    count++;
  }
  if (count < VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES)
  {
    return 0U;
  }

  /* Use the centre of the recent echoes. An earlier spike or short-lived
   * trend cannot anchor the gate for this whole window. */
  const double median_m = 0.5 * (sorted[(count - 1U) / 2U] + sorted[count / 2U]);
  const double gate_m = fmax(VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M,
      VELOCITY_ESTIMATOR_SRF05_MOTION_SIGMA * VelocityEstimator_Srf05Noise(median_m));
  if (fabs(altitude_m - median_m) > gate_m)
  {
    return 0U;
  }

  uint8_t matches = 0U;
  uint32_t match_span_ms = 0U;
  for (uint8_t i = 0U; i < count; i++)
  {
    const uint8_t index = (uint8_t)((slot + capacity - i) % capacity);
    if (fabs(srf05_reacquisition_window.altitude_m[index] - median_m) <= gate_m)
    {
      matches++;
      match_span_ms = sample_time_ms - srf05_reacquisition_window.timestamp_ms[index];
    }
  }
  return matches >= VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES &&
      match_span_ms >= VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SPAN_MS;
}

static uint8_t VelocityEstimator_TryReacquireSrf05(
    double altitude_m, uint32_t sample_time_ms)
{
  if (!srf05_reacquisition_allowed)
  {
    return 0U;
  }
  if (VelocityEstimator_HasSrf05EchoCluster(altitude_m, sample_time_ms))
  {
    VelocityEstimator_InitializeSrf05Filter(altitude_m, sample_time_ms);
    srf05_track_reacquired = 1U;
    return 1U;
  }

  const uint32_t gap_ms = sample_time_ms - srf05_reacquisition.last_ms;
  if (srf05_reacquisition.samples == 0U ||
      gap_ms > VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS ||
      sample_time_ms - srf05_reacquisition.first_ms >
          VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPAN_MS)
  {
    VelocityEstimator_StartSrf05Reacquisition(altitude_m, sample_time_ms);
    return 0U;
  }

  const double gap_s = (double)gap_ms / 1000.0;
  const double span_s =
      (double)(sample_time_ms - srf05_reacquisition.first_ms) / 1000.0;
  const double prediction_m = srf05_reacquisition.altitude_m +
      srf05_reacquisition.velocity_ms * gap_s;
  const double echo_gate_m = fmax(VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M,
      VELOCITY_ESTIMATOR_SRF05_MOTION_SIGMA *
          VelocityEstimator_Srf05Noise(srf05_reacquisition.altitude_m));
  const double local_gate_m = echo_gate_m +
      0.5 * VELOCITY_ESTIMATOR_SRF05_MOTION_GATE_ACCEL_MS2 * gap_s * gap_s;
  if (fabs(altitude_m - prediction_m) > local_gate_m ||
      fabs(altitude_m - srf05_reacquisition.first_altitude_m) >
          echo_gate_m +
              VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPEED_MS * span_s)
  {
    /* Isolated spikes do not confirm or replace the candidate. Repeated
     * contradictions do: sparse minority matches cannot certify a surface. */
    srf05_reacquisition.outliers++;
    if (srf05_reacquisition.outliers >
        VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_OUTLIERS)
    {
      VelocityEstimator_StartSrf05Reacquisition(altitude_m, sample_time_ms);
    }
    return 0U;
  }

  srf05_reacquisition.velocity_ms = VelocityEstimator_Clamp(
      (altitude_m - srf05_reacquisition.first_altitude_m) / span_s,
      -VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPEED_MS,
      VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPEED_MS);
  srf05_reacquisition.altitude_m = altitude_m;
  srf05_reacquisition.last_ms = sample_time_ms;
  if (srf05_reacquisition.samples < VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES)
  {
    srf05_reacquisition.samples++;
  }
  if (sample_time_ms - last_srf05_filter_update_ms <=
          VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS ||
      srf05_reacquisition.samples < VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SAMPLES ||
      sample_time_ms - srf05_reacquisition.first_ms <
          VELOCITY_ESTIMATOR_SRF05_REACQUIRE_SPAN_MS)
  {
    return 0U;
  }

  /* This is a confirmed alternative echo track, not proof of true height.
   * Collect evidence during the freshness interval, switch only once stale,
   * and start speed at zero. Flight control separately confirms liftoff. */
  VelocityEstimator_InitializeSrf05Filter(altitude_m, sample_time_ms);
  srf05_track_reacquired = 1U;
  return 1U;
}

static VelocityEstimatorSrf05Result_t VelocityEstimator_UpdateSrf05Filter(
    double altitude_m, uint32_t sample_time_ms)
{
  double median_altitude_m;
  const VelocityEstimatorSrf05Result_t result = VelocityEstimator_FilterSrf05Altitude(
      altitude_m, sample_time_ms, &median_altitude_m);
  if (result != VELOCITY_ESTIMATOR_SRF05_ACCEPTED)
  {
    if (result == VELOCITY_ESTIMATOR_SRF05_BAD_TIMESTAMP) srf05_echo_count = 0U;
    srf05_recovery_samples = 0U;
    VelocityEstimator_ClearSrf05Reacquisition();
    return result;
  }

  if (!srf05_filter_initialized)
  {
    VelocityEstimator_InitializeSrf05Filter(median_altitude_m,
                                            sample_time_ms);
    return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
  }

  const double noise_m =
      VelocityEstimator_Srf05Noise(last_srf05_accepted_altitude_m);
  const double echo_scatter_m = VELOCITY_ESTIMATOR_SRF05_MOTION_SIGMA * noise_m;
  const double measurement_variance = noise_m * noise_m;
  const double innovation =
      median_altitude_m -
      velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE];
  const double innovation_variance =
      velocity_covariance[VELOCITY_ESTIMATOR_STATE_ALTITUDE]
                         [VELOCITY_ESTIMATOR_STATE_ALTITUDE] +
      measurement_variance;
  if (!isfinite(innovation) || !isfinite(innovation_variance) ||
      innovation_variance <= 0.0)
  {
    return VELOCITY_ESTIMATOR_SRF05_INVALID_STATE;
  }

  /* The initial velocity covariance is deliberately broad. Until tracking is
   * established, it must not make a large jump look like a plausible echo. */
  const double innovation_gate =
      (srf05_filter_inliers < VELOCITY_ESTIMATOR_SRF05_ACQUIRE_SAMPLES)
          ? fmax(VELOCITY_ESTIMATOR_SRF05_MIN_INNOVATION_GATE_M, echo_scatter_m)
          : fmax(VELOCITY_ESTIMATOR_SRF05_MIN_INNOVATION_GATE_M,
                 VELOCITY_ESTIMATOR_SRF05_INNOVATION_SIGMA *
                     sqrt(innovation_variance));
  const double accepted_gap_s = fmin(
      (double)(sample_time_ms - last_srf05_filter_update_ms) / 1000.0,
      (double)VELOCITY_ESTIMATOR_SRF05_MAX_GAP_MS / 1000.0);
  const double motion_gate_m =
      fmax(VELOCITY_ESTIMATOR_SRF05_MEDIAN_GATE_M, echo_scatter_m) +
      fabs(last_srf05_accepted_velocity_ms) * accepted_gap_s +
      0.5 * VELOCITY_ESTIMATOR_SRF05_MOTION_GATE_ACCEL_MS2 *
          accepted_gap_s * accepted_gap_s;
  const uint8_t motion_rejected =
      fabs(median_altitude_m - last_srf05_accepted_altitude_m) > motion_gate_m;
  if (motion_rejected || fabs(innovation) > innovation_gate)
  {
    const uint32_t echo_age_ms = sample_time_ms - last_srf05_filter_update_ms;
    const uint8_t can_fit_local_trend = echo_age_ms >= VELOCITY_ESTIMATOR_SRF05_TREND_LOCAL_DELAY_MS &&
        echo_age_ms <= VELOCITY_ESTIMATOR_SRF05_REACQUIRE_MAX_SPAN_MS &&
        (srf05_track_reacquired || srf05_filter_inliers >= VELOCITY_ESTIMATOR_SRF05_ACQUIRE_SAMPLES);
    if ((can_fit_local_trend && VelocityEstimator_TrySrf05Trend(sample_time_ms, 1U)) ||
        VelocityEstimator_TryRecoverSrf05(median_altitude_m, sample_time_ms) ||
        (srf05_reacquisition_allowed &&
         srf05_filter_inliers >= VELOCITY_ESTIMATOR_SRF05_TREND_MIN_ACCEPTED &&
         echo_age_ms > VELOCITY_ESTIMATOR_SRF05_CLUSTER_MIN_STALE_MS &&
         VelocityEstimator_TrySrf05Trend(sample_time_ms, 0U)) ||
        VelocityEstimator_TryReacquireSrf05(median_altitude_m, sample_time_ms))
    {
      return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
    }
    return motion_rejected ? VELOCITY_ESTIMATOR_SRF05_MOTION_REJECTED
                           : VELOCITY_ESTIMATOR_SRF05_INNOVATION_REJECTED;
  }
  srf05_recovery_samples = 0U;
  VelocityEstimator_ClearSrf05Reacquisition();

  double kalman_gain[VELOCITY_ESTIMATOR_STATE_COUNT];
  for (uint8_t index = 0U; index < VELOCITY_ESTIMATOR_STATE_COUNT; index++)
  {
    kalman_gain[index] =
        velocity_covariance[index]
                           [VELOCITY_ESTIMATOR_STATE_ALTITUDE] /
        innovation_variance;
  }

  for (uint8_t index = 0U; index < VELOCITY_ESTIMATOR_STATE_COUNT; index++)
  {
    velocity_state[index] += kalman_gain[index] * innovation;
  }

  double residual_transform[VELOCITY_ESTIMATOR_STATE_COUNT]
                           [VELOCITY_ESTIMATOR_STATE_COUNT] = {
                               {1.0, 0.0},
                               {0.0, 1.0, 0.0},
                               {0.0, 0.0, 1.0}};
  double transformed_covariance[VELOCITY_ESTIMATOR_STATE_COUNT]
                               [VELOCITY_ESTIMATOR_STATE_COUNT] = {{0.0}};
  double updated_covariance[VELOCITY_ESTIMATOR_STATE_COUNT]
                           [VELOCITY_ESTIMATOR_STATE_COUNT] = {{0.0}};

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    residual_transform[row][VELOCITY_ESTIMATOR_STATE_ALTITUDE] -=
        kalman_gain[row];
  }

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      for (uint8_t index = 0U; index < VELOCITY_ESTIMATOR_STATE_COUNT;
           index++)
      {
        transformed_covariance[row][column] +=
            residual_transform[row][index] *
            velocity_covariance[index][column];
      }
    }
  }

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      for (uint8_t index = 0U; index < VELOCITY_ESTIMATOR_STATE_COUNT;
           index++)
      {
        updated_covariance[row][column] +=
            transformed_covariance[row][index] *
            residual_transform[column][index];
      }
      updated_covariance[row][column] +=
          kalman_gain[row] * measurement_variance * kalman_gain[column];
    }
  }

  uint8_t filter_state_is_finite = 1U;
  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    if (!isfinite(velocity_state[row]) ||
        !isfinite(updated_covariance[row][row]) ||
        updated_covariance[row][row] < 0.0)
    {
      filter_state_is_finite = 0U;
      break;
    }

    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      if (!isfinite(updated_covariance[row][column]))
      {
        filter_state_is_finite = 0U;
        break;
      }
    }
    if (!filter_state_is_finite)
    {
      break;
    }
  }

  if (!filter_state_is_finite)
  {
    VelocityEstimator_ResetSrf05Filter();
    return 0U;
  }
  if (velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE] < 0.0)
  {
    /* This positive echo passed both gates, but a downward extrapolation
     * dominated the update. Restart from the measurement, never publish a
     * negative distance as valid. */
    VelocityEstimator_InitializeSrf05Filter(median_altitude_m, sample_time_ms);
    return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
  }

  for (uint8_t row = 0U; row < VELOCITY_ESTIMATOR_STATE_COUNT; row++)
  {
    for (uint8_t column = 0U; column < VELOCITY_ESTIMATOR_STATE_COUNT;
         column++)
    {
      velocity_covariance[row][column] = updated_covariance[row][column];
    }
  }

  velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY] =
      VelocityEstimator_Clamp(
          velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY],
          -VELOCITY_ESTIMATOR_MAX_SPEED_MS,
          VELOCITY_ESTIMATOR_MAX_SPEED_MS);

  if (srf05_filter_inliers < UINT8_MAX)
  {
    srf05_filter_inliers++;
  }
  last_srf05_filter_update_ms = sample_time_ms;
  last_srf05_accepted_altitude_m = median_altitude_m;
  last_srf05_accepted_velocity_ms =
      velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY];
  estimate.vertical_velocity_ms =
      velocity_state[VELOCITY_ESTIMATOR_STATE_VELOCITY];

  const uint8_t estimator_ready =
      srf05_filter_inliers >= VELOCITY_ESTIMATOR_SRF05_ACQUIRE_SAMPLES;
  estimate.vertical_velocity_valid = estimator_ready;
  return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
}

void VelocityEstimator_Predict(double dt, uint32_t now_ms)
{
  if (SENSOR_SRF05_ENABLED)
  {
    VelocityEstimator_PredictSrf05(dt, now_ms);
  }
  else if (SENSOR_MPU6050_ENABLED)
  {
    double acceleration_ms2 = vertical_acceleration_ms2;
    if (fabs(acceleration_ms2) < VELOCITY_ESTIMATOR_ACCEL_DEADBAND_MS2)
    {
      acceleration_ms2 = 0.0;
    }
    acceleration_ms2 = VelocityEstimator_Clamp(
        acceleration_ms2, -VELOCITY_ESTIMATOR_MAX_ACCEL_MS2,
        VELOCITY_ESTIMATOR_MAX_ACCEL_MS2);

    estimate.vertical_velocity_ms += acceleration_ms2 * dt;
    estimate.vertical_velocity_ms = VelocityEstimator_Clamp(
        estimate.vertical_velocity_ms, -VELOCITY_ESTIMATOR_MAX_SPEED_MS,
        VELOCITY_ESTIMATOR_MAX_SPEED_MS);

    if (!SENSOR_BMP280_ENABLED)
    {
      estimate.vertical_velocity_valid =
          vertical_acceleration_bias_initialized;
    }
  }
  else
  {
    (void)dt;
  }

  if (SENSOR_BMP280_ENABLED && !SENSOR_SRF05_ENABLED)
  {
    if (have_previous_vertical_altitude &&
        (now_ms - previous_vertical_altitude_ms) >
            VELOCITY_ESTIMATOR_ALTITUDE_MAX_GAP_MS)
    {
      estimate.vertical_velocity_valid = 0U;
    }
  }
  else
  {
    (void)now_ms;
  }
}

VelocityEstimatorSrf05Result_t VelocityEstimator_CorrectSrf05Altitude(
    double altitude_m, uint32_t sample_time_ms)
{
  if (!SENSOR_SRF05_ENABLED)
  {
    (void)altitude_m;
    (void)sample_time_ms;
    return VELOCITY_ESTIMATOR_SRF05_REJECTED;
  }
  if (!isfinite(altitude_m) || altitude_m <= 0.0)
  {
    srf05_echo_count = 0U;
    srf05_recovery_samples = 0U;
    VelocityEstimator_ClearSrf05Reacquisition();
    return VELOCITY_ESTIMATOR_SRF05_REJECTED;
  }

  double vertical_altitude_m = altitude_m;
  if (SENSOR_MPU6050_ENABLED)
  {
    if (vertical_tilt_scale < VELOCITY_ESTIMATOR_SRF05_MIN_TILT_SCALE)
    {
      srf05_echo_count = 0U;
      srf05_recovery_samples = 0U;
      VelocityEstimator_ClearSrf05Reacquisition();
      estimate.srf05_altitude_valid = 0U;
      estimate.vertical_velocity_valid = 0U;
      return VELOCITY_ESTIMATOR_SRF05_TILT_REJECTED;
    }
    vertical_altitude_m *= vertical_tilt_scale;
  }

  const VelocityEstimatorSrf05Result_t result =
      VelocityEstimator_UpdateSrf05Filter(vertical_altitude_m, sample_time_ms);
  if (result != VELOCITY_ESTIMATOR_SRF05_ACCEPTED)
  {
    return result;
  }

  const uint8_t echo_index = (uint8_t)((srf05_echo_next +
      VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY - 1U) % VELOCITY_ESTIMATOR_SRF05_TREND_CAPACITY);
  srf05_echoes[echo_index].accepted = 1U;
  estimate.srf05_altitude_valid = 1U;
  estimate.srf05_altitude_cm =
      velocity_state[VELOCITY_ESTIMATOR_STATE_ALTITUDE] * 100.0;
  return VELOCITY_ESTIMATOR_SRF05_ACCEPTED;
}

void VelocityEstimator_HandleSrf05Timeout(void)
{
  if (SENSOR_SRF05_ENABLED)
  {
    estimate.srf05_altitude_valid = 0U;
    estimate.vertical_velocity_valid = 0U;
    /* A timeout alone preserves the reference. Wider reacquisition needs
     * separate phase permission and fresh coherent confirmation. */
  }
}

void VelocityEstimator_CorrectBmp280Altitude(double altitude_m,
                                             uint32_t sample_time_ms)
{
  if (!SENSOR_BMP280_ENABLED || SENSOR_SRF05_ENABLED)
  {
    (void)altitude_m;
    (void)sample_time_ms;
    return;
  }

  if ((sample_time_ms - last_bmp280_sample_ms) <
      VELOCITY_ESTIMATOR_BMP280_SAMPLE_MS)
  {
    return;
  }
  last_bmp280_sample_ms = sample_time_ms;

  if (!isfinite(altitude_m))
  {
    return;
  }

  if (!have_previous_vertical_altitude)
  {
    previous_vertical_altitude_m = altitude_m;
    previous_vertical_altitude_ms = sample_time_ms;
    filtered_altitude_velocity_ms = estimate.vertical_velocity_ms;
    have_previous_vertical_altitude = 1U;
    estimate.vertical_velocity_valid = 0U;
    return;
  }

  const uint32_t elapsed_ms =
      sample_time_ms - previous_vertical_altitude_ms;
  const double altitude_change_m =
      altitude_m - previous_vertical_altitude_m;
  previous_vertical_altitude_m = altitude_m;
  previous_vertical_altitude_ms = sample_time_ms;

  if (elapsed_ms == 0U ||
      elapsed_ms > VELOCITY_ESTIMATOR_ALTITUDE_MAX_GAP_MS)
  {
    filtered_altitude_velocity_ms = estimate.vertical_velocity_ms;
    estimate.vertical_velocity_valid = 0U;
    return;
  }

  const double altitude_dt = (double)elapsed_ms / 1000.0;
  const double measured_altitude_velocity_ms =
      altitude_change_m / altitude_dt;
  if (!isfinite(measured_altitude_velocity_ms) ||
      fabs(measured_altitude_velocity_ms) >
          VELOCITY_ESTIMATOR_MAX_ALTITUDE_SPEED_MS)
  {
    return;
  }

  const double filter_gain =
      altitude_dt /
      (VELOCITY_ESTIMATOR_ALTITUDE_FILTER_TAU_S + altitude_dt);
  filtered_altitude_velocity_ms +=
      filter_gain *
      (measured_altitude_velocity_ms - filtered_altitude_velocity_ms);

  if (SENSOR_MPU6050_ENABLED)
  {
    const double fusion_gain =
        altitude_dt / (VELOCITY_ESTIMATOR_FUSION_TAU_S + altitude_dt);
    estimate.vertical_velocity_ms +=
        fusion_gain *
        (filtered_altitude_velocity_ms - estimate.vertical_velocity_ms);
  }
  else
  {
    estimate.vertical_velocity_ms = filtered_altitude_velocity_ms;
  }

  estimate.vertical_velocity_ms = VelocityEstimator_Clamp(
      estimate.vertical_velocity_ms, -VELOCITY_ESTIMATOR_MAX_SPEED_MS,
      VELOCITY_ESTIMATOR_MAX_SPEED_MS);
  estimate.vertical_velocity_valid = 1U;
}

VelocityEstimatorEstimate_t VelocityEstimator_GetEstimate(void)
{
  return estimate;
}
