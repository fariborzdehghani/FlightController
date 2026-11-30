#include "SensorAcquisition.h"

#include "BMPXX80.h"
#include "MPU6050.h"
#include "QMC5883.h"
#include "SensorConfig.h"
#include "Tools.h"
#include "srf05.h"
#include <math.h>

#define SENSOR_ACQUISITION_SRF05_SAMPLE_MS 50U
#define SENSOR_ACQUISITION_YAW_STABLE_THRESHOLD_DEG 1.0
#define SENSOR_ACQUISITION_YAW_STABLE_SAMPLES 5U
#define SENSOR_ACQUISITION_YAW_TIMEOUT_MS 2000U
#define SENSOR_ACQUISITION_PI 3.14159265358979323846
#define GYRO_Z_BIAS_STATIONARY_DPS 1.5
#define GYRO_Z_BIAS_ALPHA 0.01
#define GYRO_Z_BIAS_MIN_SAMPLES 5U

static FlightData_t sensor_data;
static uint8_t sensor_acquisition_ready;
static uint8_t bmp280_unavailable_reported;

static uint8_t srf05_measurement_pending;
static uint8_t flight_height_enabled;
static double gyro_z_bias_dps;
static uint8_t gyro_z_stationary_samples;
static bool gyro_z_bias_initialized;
static uint32_t last_srf05_attempt_ms;
static AltitudeFusion_t altitude_fusion;
static AltitudeFusionImu_t fusion_imu;
static uint32_t last_fusion_bmp_ms;
static bool fusion_bmp_sampled;

void SensorAcquisition_ArmAltitudeFusion(uint32_t now_ms)
{
  /* Handle another ARM immediately after DISARM, before acquisition ran. */
  if (altitude_fusion.armed)
  {
    AltitudeFusion_Reset(&altitude_fusion);
    fusion_bmp_sampled = false;
  }
  AltitudeFusion_Arm(&altitude_fusion, now_ms, ALTITUDE_FUSION_SONAR_OFFSET_M,
                     ALTITUDE_FUSION_OFFSET_CALIBRATED);
}

AltitudeFusionEstimate_t SensorAcquisition_GetAltitudeFusion(void)
{
  return AltitudeFusion_GetEstimate(&altitude_fusion, true);
}

static void SensorAcquisition_UpdateAltitudeFusion(uint32_t now_ms)
{
  const bool motors_active = droneState.state == DRONE_STATE_ARMED ||
      droneState.state == DRONE_STATE_TAKEOFF || droneState.state == DRONE_STATE_FLYING;
  if (altitude_fusion.armed && !motors_active)
  {
    AltitudeFusion_Reset(&altitude_fusion);
    fusion_bmp_sampled = false;
  }
  if (motors_active)
    AltitudeFusion_Predict(&altitude_fusion, now_ms, SENSOR_MPU6050_ENABLED ? &fusion_imu : NULL);
  else if (SENSOR_MPU6050_ENABLED)
    AltitudeFusion_PreflightImu(&altitude_fusion, &fusion_imu);
}

static AltitudeFusionDecision_t SensorAcquisition_FuseSonar(
    float distance_cm, uint32_t sample_ms, uint8_t allow_reacquisition)
{
  if (!flight_height_enabled) return ALTITUDE_FUSION_NO_SAMPLE;

  float tilt_scale = 1.0f;
  if (SENSOR_MPU6050_ENABLED)
  {
    const uint32_t attitude_ms = fusion_imu.timestamp_ms;
    /* The read can come just before or just after the captured echo. */
    const bool timely = (attitude_ms - sample_ms <= 40U) || (sample_ms - attitude_ms <= 40U);
    tilt_scale = fusion_imu.valid && timely
        ? (float)(cos(sensor_data.pitch_rad) * cos(sensor_data.roll_rad)) : NAN;
  }
  if (sample_ms != altitude_fusion.last_prediction_ms &&
      sample_ms - altitude_fusion.last_prediction_ms <= INT32_MAX)
    AltitudeFusion_Predict(&altitude_fusion, HAL_GetTick(),
                            SENSOR_MPU6050_ENABLED ? &fusion_imu : NULL);

  return AltitudeFusion_CorrectSonar(&altitude_fusion, distance_cm * 0.01f,
                                      tilt_scale, sample_ms, allow_reacquisition);
}

static void SensorAcquisition_FuseBmp(float altitude_m, uint32_t read_ms)
{
  /* BMP280 normal mode has no conversion identity in this read path. Take
   * one observation per 100 ms, including independent equal readings. */
  if (fusion_bmp_sampled && read_ms - last_fusion_bmp_ms < ALTITUDE_FUSION_BMP_INTERVAL_MS)
    return;
  fusion_bmp_sampled = true;
  last_fusion_bmp_ms = read_ms;
  if (altitude_fusion.flying)
  {
    AltitudeFusion_Predict(&altitude_fusion, read_ms, NULL);
    AltitudeFusion_CorrectBmp(&altitude_fusion, altitude_m, read_ms);
  }
  else if (!altitude_fusion.armed &&
           (!SENSOR_MPU6050_ENABLED || (fusion_imu.valid && fusion_imu.stationary)))
    AltitudeFusion_PreflightBmp(&altitude_fusion, altitude_m, read_ms);
}

static SensorAcquisitionResult_t SensorAcquisition_Result(
    SensorAcquisitionError_t error, HAL_StatusTypeDef hal_status)
{
  const SensorAcquisitionResult_t result = {
      .error = error, .hal_status = hal_status};
  return result;
}

static void SensorAcquisition_PublishAltitude(void)
{
  if (!flight_height_enabled) return;
  AltitudeFusion_ReadMotion(&altitude_fusion, &sensor_data.takeoff_altitude, &sensor_data.Vz);
  sensor_data.takeoff_altitude_available = 1U;
  sensor_data.Vz_valid = 1U;
}

static void SensorAcquisition_ResetSrf05(void)
{
  srf05_measurement_pending = 0U;
  last_srf05_attempt_ms = 0U;
  sensor_data.srf05_trace = (Srf05Trace_t){0};
}

void SensorAcquisition_SetFlightHeightEnabled(uint8_t enabled)
{
  if (flight_height_enabled == enabled) return;
  flight_height_enabled = enabled;
  if (enabled) AltitudeFusion_BeginFlight(&altitude_fusion, HAL_GetTick());

  if (SENSOR_SRF05_ENABLED)
  {
    /* A pulse triggered on the ground may finish after the TAKEOFF command. */
    SRF05_CancelMeasurement();
    SensorAcquisition_ResetSrf05();
    sensor_data.srf05_trace.valid = sensor_acquisition_ready;
  }
  sensor_data.takeoff_altitude = 0.0;
  sensor_data.takeoff_altitude_available = 0U;
  sensor_data.Vz = 0.0;
  sensor_data.Vz_valid = 0U;
}

/* Keep the prior residual gyro-Z bias correction for yaw damping. */
static double SensorAcquisition_CorrectGyroZ(double raw_gyro_z_dps)
{
  if (fabs(raw_gyro_z_dps) < GYRO_Z_BIAS_STATIONARY_DPS)
  {
    if (gyro_z_stationary_samples < GYRO_Z_BIAS_MIN_SAMPLES)
      ++gyro_z_stationary_samples;

    if (!gyro_z_bias_initialized)
    {
      gyro_z_bias_dps += (raw_gyro_z_dps - gyro_z_bias_dps) / gyro_z_stationary_samples;
      gyro_z_bias_initialized = gyro_z_stationary_samples >= GYRO_Z_BIAS_MIN_SAMPLES;
    }
    else
      gyro_z_bias_dps += GYRO_Z_BIAS_ALPHA * (raw_gyro_z_dps - gyro_z_bias_dps);
  }
  else
  {
    if (!gyro_z_bias_initialized) gyro_z_bias_dps = 0.0;
    gyro_z_stationary_samples = 0U;
  }
  return gyro_z_bias_initialized ? raw_gyro_z_dps - gyro_z_bias_dps : raw_gyro_z_dps;
}

static SensorAcquisitionResult_t SensorAcquisition_UpdateAttitude(void)
{
  if (SENSOR_MPU6050_ENABLED)
  {
    static MPU6050_t mpu_data;
    const HAL_StatusTypeDef mpu_status = MPU6050_ReadAll(&mpu_data);
    if (mpu_status != HAL_OK)
    {
      sensor_data.attitude_trace.valid = 0U;
      return SensorAcquisition_Result(
          SENSOR_ACQUISITION_ERROR_MPU6050_READ, mpu_status);
    }

    sensor_data.roll_deg = mpu_data.KalmanAngleY;
    sensor_data.pitch_deg = mpu_data.KalmanAngleX;
    sensor_data.roll_rate_dps = mpu_data.Gy;
    sensor_data.pitch_rate_dps = mpu_data.Gx;
    sensor_data.attitude_trace = mpu_data.attitude_trace;
    sensor_data.Gz = SensorAcquisition_CorrectGyroZ(mpu_data.Gz);
    const AttitudeTrace_t *trace = &mpu_data.attitude_trace;
    const float accel_norm_g2 = trace->accel_x_g * trace->accel_x_g +
        trace->accel_y_g * trace->accel_y_g + trace->accel_z_g * trace->accel_z_g;
    fusion_imu = (AltitudeFusionImu_t){
        .timestamp_ms = trace->timestamp_ms, .sequence = trace->sequence,
        .pitch_deg = (float)mpu_data.KalmanAngleX, .roll_deg = (float)mpu_data.KalmanAngleY,
        .ax_ms2 = (float)mpu_data.Ax_ms, .ay_ms2 = (float)mpu_data.Ay_ms,
        .az_ms2 = (float)mpu_data.Az_ms,
        .valid = trace->valid && !(trace->timing_flags &
            (ATTITUDE_TRACE_ACCEL_CLIPPED | ATTITUDE_TRACE_GYRO_CLIPPED)),
        .stationary = accel_norm_g2 >= 0.85f * 0.85f && accel_norm_g2 <= 1.15f * 1.15f &&
            fabs(mpu_data.Gx) <= 3.0 && fabs(mpu_data.Gy) <= 3.0 && fabs(mpu_data.Gz) <= 3.0};
  }
  else
  {
    sensor_data.roll_deg = 0.0;
    sensor_data.pitch_deg = 0.0;
    sensor_data.roll_rate_dps = 0.0;
    sensor_data.pitch_rate_dps = 0.0;
    sensor_data.attitude_trace = (AttitudeTrace_t){0};
    sensor_data.Gz = 0.0;
  }

  if (SENSOR_QMC5883_ENABLED)
  {
    float yaw_deg;
    const HAL_StatusTypeDef qmc_status =
        QMC5883P_CompensatedYaw((float)sensor_data.roll_deg,
                                (float)sensor_data.pitch_deg, &yaw_deg);
    if (qmc_status != HAL_OK)
    {
      return SensorAcquisition_Result(
          SENSOR_ACQUISITION_ERROR_QMC5883_READ, qmc_status);
    }
    sensor_data.yaw_deg = yaw_deg;
  }
  else
  {
    sensor_data.yaw_deg = 0.0;
  }

  sensor_data.roll_rad =
      sensor_data.roll_deg * SENSOR_ACQUISITION_PI / 180.0;
  sensor_data.pitch_rad =
      sensor_data.pitch_deg * SENSOR_ACQUISITION_PI / 180.0;
  sensor_data.yaw_rad =
      sensor_data.yaw_deg * SENSOR_ACQUISITION_PI / 180.0;

  return SensorAcquisition_Result(SENSOR_ACQUISITION_ERROR_NONE, HAL_OK);
}

static SensorAcquisitionResult_t SensorAcquisition_WaitForYawStable(void)
{
  double last_yaw_deg = 0.0;
  uint8_t have_last_yaw = 0U;
  uint8_t stable_count = 0U;
  const uint32_t started_ms = HAL_GetTick();

  while (stable_count < SENSOR_ACQUISITION_YAW_STABLE_SAMPLES)
  {
    const SensorAcquisitionResult_t result =
        SensorAcquisition_UpdateAttitude();
    if (result.hal_status != HAL_OK)
    {
      return result;
    }

    if (have_last_yaw)
    {
      double yaw_change_deg =
          fabs(sensor_data.yaw_deg - last_yaw_deg);
      if (yaw_change_deg > 180.0)
      {
        yaw_change_deg = 360.0 - yaw_change_deg;
      }

      if (yaw_change_deg < SENSOR_ACQUISITION_YAW_STABLE_THRESHOLD_DEG)
      {
        stable_count++;
      }
      else
      {
        stable_count = 0U;
      }
    }

    last_yaw_deg = sensor_data.yaw_deg;
    have_last_yaw = 1U;
    HAL_Delay(10U);

    if ((HAL_GetTick() - started_ms) >=
        SENSOR_ACQUISITION_YAW_TIMEOUT_MS)
    {
      return SensorAcquisition_Result(
          SENSOR_ACQUISITION_ERROR_YAW_STABILIZATION_TIMEOUT,
          HAL_TIMEOUT);
    }
  }

  return SensorAcquisition_Result(SENSOR_ACQUISITION_ERROR_NONE, HAL_OK);
}

void SensorAcquisition_Init(void)
{
  flight_height_enabled = 0U;
  sensor_acquisition_ready = 0U;
  bmp280_unavailable_reported = 0U;
  sensor_data.roll_deg = 0.0;
  sensor_data.pitch_deg = 0.0;
  sensor_data.yaw_deg = 0.0;
  sensor_data.roll_rad = 0.0;
  sensor_data.pitch_rad = 0.0;
  sensor_data.yaw_rad = 0.0;
  sensor_data.Gz = 0.0;
  sensor_data.roll_rate_dps = 0.0;
  sensor_data.pitch_rate_dps = 0.0;
  sensor_data.Vz = 0.0;
  sensor_data.Vz_valid = 0U;
  sensor_data.fly_altitude = 0.0;
  sensor_data.takeoff_altitude = 0.0;
  sensor_data.takeoff_altitude_available = 0U;
  sensor_data.attitude_trace = (AttitudeTrace_t){0};

  AltitudeFusion_Reset(&altitude_fusion);
  fusion_imu = (AltitudeFusionImu_t){0};
  fusion_bmp_sampled = false;
  gyro_z_bias_dps = 0.0;
  gyro_z_stationary_samples = 0U;
  gyro_z_bias_initialized = false;

  if (SENSOR_SRF05_ENABLED)
  {
    SRF05_CancelMeasurement();
    SensorAcquisition_ResetSrf05();
  }
}

SensorAcquisitionResult_t SensorAcquisition_Start(void)
{
  sensor_acquisition_ready = 0U;

  if (SENSOR_MPU6050_ENABLED)
  {
    if (!MPU6050_IsReady())
    {
      const HAL_StatusTypeDef calibration_status = MPU6050_Calibrate();
      if (calibration_status != HAL_OK)
      {
        return SensorAcquisition_Result(
            SENSOR_ACQUISITION_ERROR_MPU6050_CALIBRATION,
            calibration_status);
      }
    }

    for (uint8_t sample = 0U;
         sample < ALTITUDE_FUSION_IMU_BIAS_SAMPLE_COUNT; sample++)
    {
      const SensorAcquisitionResult_t result =
          SensorAcquisition_UpdateAttitude();
      if (result.hal_status != HAL_OK)
      {
        return result;
      }
      AltitudeFusion_PreflightImu(&altitude_fusion, &fusion_imu);
      HAL_Delay(5U);
    }
  }

  if (SENSOR_QMC5883_ENABLED)
  {
    const SensorAcquisitionResult_t yaw_result =
        SensorAcquisition_WaitForYawStable();
    if (yaw_result.hal_status != HAL_OK)
    {
      return yaw_result;
    }
  }

  if (SENSOR_SRF05_ENABLED)
  {
    const uint32_t started_ms = HAL_GetTick();
    sensor_data.srf05_trace.valid = 1U;
    last_srf05_attempt_ms =
        started_ms - SENSOR_ACQUISITION_SRF05_SAMPLE_MS;
  }

  sensor_acquisition_ready = 1U;
  return SensorAcquisition_Result(SENSOR_ACQUISITION_ERROR_NONE, HAL_OK);
}

SensorAcquisitionResult_t SensorAcquisition_Update(uint8_t allow_sonar_reacquisition)
{
  if (!sensor_acquisition_ready)
  {
    return SensorAcquisition_Result(SENSOR_ACQUISITION_ERROR_NONE,
                                    HAL_BUSY);
  }

  SensorAcquisitionResult_t result = SensorAcquisition_UpdateAttitude();
  if (result.hal_status != HAL_OK)
  {
    return result;
  }

  SensorAcquisition_UpdateAltitudeFusion(HAL_GetTick());

  if (SENSOR_SRF05_ENABLED)
  {
    if (srf05_measurement_pending)
    {
      float takeoff_altitude_cm;
      uint32_t sample_time_ms;
      const HAL_StatusTypeDef read_status =
          SRF05_ReadMeasurement(&takeoff_altitude_cm, &sample_time_ms);
      if (read_status == HAL_OK)
      {
        srf05_measurement_pending = 0U;
        sensor_data.srf05_trace.last_echo_ms = sample_time_ms;
        sensor_data.srf05_trace.raw_distance_cm = takeoff_altitude_cm;
        sensor_data.srf05_trace.flags |= SRF05_TRACE_HAVE_ECHO;
        const AltitudeFusionDecision_t decision =
            SensorAcquisition_FuseSonar(takeoff_altitude_cm, sample_time_ms, allow_sonar_reacquisition);
        sensor_data.srf05_trace.filter_result = (uint8_t)decision;
        sensor_data.srf05_trace.result =
            decision == ALTITUDE_FUSION_ACCEPTED ? SRF05_TRACE_ACCEPTED :
            decision == ALTITUDE_FUSION_REJECTED_TILT ? SRF05_TRACE_TILT_REJECTED :
            decision == ALTITUDE_FUSION_NO_SAMPLE ? SRF05_TRACE_WAITING : SRF05_TRACE_REJECTED;

        if (decision == ALTITUDE_FUSION_ACCEPTED)
        {
          sensor_data.srf05_trace.last_accepted_ms = sample_time_ms;
          sensor_data.srf05_trace.flags |= SRF05_TRACE_HAVE_ACCEPTED;
        }
      }
      else if (read_status != HAL_BUSY)
      {
        srf05_measurement_pending = 0U;
        sensor_data.srf05_trace.result = read_status == HAL_TIMEOUT
            ? SRF05_TRACE_TIMEOUT : SRF05_TRACE_READ_ERROR;
      }
    }

    const uint32_t srf05_now_ms = HAL_GetTick();
    if (!srf05_measurement_pending &&
        (srf05_now_ms - last_srf05_attempt_ms) >=
            SENSOR_ACQUISITION_SRF05_SAMPLE_MS)
    {
      if (SRF05_StartMeasurement() == HAL_OK)
      {
        srf05_measurement_pending = 1U;
        last_srf05_attempt_ms = srf05_now_ms;
      }
      else
      {
        sensor_data.srf05_trace.result = SRF05_TRACE_START_ERROR;
      }
    }
  }

  if (SENSOR_BMP280_ENABLED)
  {
    float barometer_altitude_m = NAN;
    const HAL_StatusTypeDef bmp_status =
        BMP280_ReadAltitude(&barometer_altitude_m);
    if (bmp_status != HAL_OK || !isfinite(barometer_altitude_m))
    {
      sensor_data.fly_altitude = NAN;
      if (!bmp280_unavailable_reported)
      {
        LogError(2006, "BMP280 unavailable: continuing without barometer altitude");
        bmp280_unavailable_reported = 1U;
      }
    }
    else
    {
      sensor_data.fly_altitude = barometer_altitude_m;
      if (bmp280_unavailable_reported)
      {
        LogInformation(1003, "BMP280 recovered: barometer altitude available");
        bmp280_unavailable_reported = 0U;
      }
    }
    SensorAcquisition_FuseBmp((float)sensor_data.fly_altitude, HAL_GetTick());
  }
  else
  {
    sensor_data.fly_altitude = 0.0;
  }

  /* Publish the fused state after prediction and the sensor corrections. */
  AltitudeFusion_Predict(&altitude_fusion, HAL_GetTick(), NULL);
  SensorAcquisition_PublishAltitude();

  return SensorAcquisition_Result(SENSOR_ACQUISITION_ERROR_NONE, HAL_OK);
}

void SensorAcquisition_Stop(void)
{
  sensor_acquisition_ready = 0U;
  SensorAcquisition_SetFlightHeightEnabled(0U);
  if (SENSOR_SRF05_ENABLED && srf05_measurement_pending)
    SRF05_CancelMeasurement();
  SensorAcquisition_ResetSrf05();
  AltitudeFusion_Reset(&altitude_fusion);
  fusion_bmp_sampled = false;
}

uint8_t SensorAcquisition_IsReady(void)
{
  return sensor_acquisition_ready;
}

FlightData_t SensorAcquisition_GetFlightData(void)
{
  return sensor_data;
}
