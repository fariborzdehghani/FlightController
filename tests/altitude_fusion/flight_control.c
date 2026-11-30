#include "AltitudeFusion.h"
#include "AppError.h"
#include "BMPXX80.h"
#include "FlightControl.h"
#include "Logger.h"
#include "MPU6050.h"
#include "QMC5883.h"
#include "SensorAcquisition.h"
#include "srf05.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>

DroneConfig_t Config;
DroneStateManager_t droneState;
MotorSpeeds_t Motors_Speed;
FlightData_t flightData;
PID_t pid_roll, pid_pitch, pid_Gz, pid_altitude;
static uint32_t tick_ms, sequence, transmit_ms;
static bool sonar_pending, sonar_enabled, bmp_enabled;
static double height_m, acceleration_ms2, pressure_shift_m;
static FlightLogData_t last_log;

uint32_t HAL_GetTick(void) { return tick_ms; }
void HAL_Delay(uint32_t ms) { tick_ms += ms; }
uint8_t MPU6050_IsReady(void) { return 1; }
HAL_StatusTypeDef MPU6050_Calibrate(void) { return HAL_OK; }
HAL_StatusTypeDef MPU6050_ReadAll(MPU6050_t *d)
{
  d->Ax_ms = d->Ay_ms = 0.0;
  d->Az_ms = 9.80665 + acceleration_ms2;
  d->attitude_trace = (AttitudeTrace_t){.sequence = ++sequence, .timestamp_ms = tick_ms,
                                      .valid = 1, .accel_z_g = (float)(d->Az_ms / 9.80665)};
  return HAL_OK;
}
HAL_StatusTypeDef QMC5883P_CompensatedYaw(float roll, float pitch, float *yaw)
{
  (void)roll;
  (void)pitch;
  *yaw = 0.0f;
  return HAL_OK;
}
HAL_StatusTypeDef BMP280_ReadAltitude(float *h)
{
  if (!bmp_enabled) return HAL_ERROR;
  *h = 5.0f + (float)(height_m + pressure_shift_m);
  return HAL_OK;
}
HAL_StatusTypeDef SRF05_StartMeasurement(void)
{
  sonar_pending = true;
  transmit_ms = tick_ms;
  return HAL_OK;
}
HAL_StatusTypeDef SRF05_ReadMeasurement(float *cm, uint32_t *stamp)
{
  assert(sonar_pending);
  if (!sonar_enabled || height_m < 0.08)
  {
    if (tick_ms - transmit_ms < 60) return HAL_BUSY;
    sonar_pending = false;
    return HAL_TIMEOUT;
  }
  *stamp = transmit_ms + 5;
  *cm = (float)(100 * height_m);
  sonar_pending = false;
  return HAL_OK;
}
void SRF05_CancelMeasurement(void) { sonar_pending = false; }
HAL_StatusTypeDef Motors_SetSpeed(MotorSpeeds_t speeds)
{
  assert(isfinite(speeds.front_left) && speeds.front_left >= 0.0 && speeds.front_left <= 100.0);
  Motors_Speed = speeds;
  return HAL_OK;
}
void Motors_Reset(MotorSpeeds_t *speeds) { *speeds = (MotorSpeeds_t){0}; }
bool LogError(int code, const char *message)
{
  (void)code;
  (void)message;
  return true;
}
bool LogInformation(int code, const char *message)
{
  (void)code;
  (void)message;
  return true;
}
void Logger_LogFlightData(const FlightLogData_t *data) { last_log = *data; }


static void Step(void)
{
  tick_ms += 10U;
  assert(SensorAcquisition_Update(FlightControl_IsLanding() ||
                                  FlightControl_IsAcquiringTakeoffHeight()).hal_status == HAL_OK);
  const FlightData_t acquired = SensorAcquisition_GetFlightData();
  const AltitudeFusionEstimate_t fused = SensorAcquisition_GetAltitudeFusion();
  if (acquired.takeoff_altitude_available)
  {
    assert(fabs(acquired.takeoff_altitude - fused.height_m * 100.0) < 0.0001);
    assert(acquired.Vz_valid && acquired.Vz == fused.velocity_ms);
  }
  if (droneState.state >= DRONE_STATE_ARMED)
  {
    assert(FlightControl_Update(0.01) == HAL_OK);
    if (last_log.altitude_control_active)
      assert(fabs(last_log.altitude_d + pid_altitude.Kd * flightData.Vz * 100.0) < 0.0001);
  }
  if (droneState.state == DRONE_STATE_TAKEOFF && FlightControl_IsTakeoffComplete())
    droneState.state = DRONE_STATE_FLYING;
}

static void StartTakeoff(void)
{
  height_m = 0.0;
  last_log = (FlightLogData_t){0};
  acceleration_ms2 = pressure_shift_m = 0.0;
  bmp_enabled = true;
  sonar_enabled = false;
  Config = (DroneConfig_t){.minThrottle = 25, .maxThrottle = 75, .maxAngle = 35,
                          .armThrottle = 30, .takeoffThrottleRampPerSecond = 25,
                          .takeoffAltitudeCm = 80};
  pid_altitude.Kp = 0.2;
  pid_altitude.Kd = 0.01;
  pid_altitude.min_output = -10.0;
  pid_altitude.max_output = 10.0;
  droneState.state = DRONE_STATE_CONFIGURED;
  SensorAcquisition_Init();
  assert(SensorAcquisition_Start().hal_status == HAL_OK);
  for (unsigned i = 0; i < 90; ++i) Step();
  assert(FlightControl_Start() == HAL_OK);
  SensorAcquisition_ArmAltitudeFusion(tick_ms);
  droneState.state = DRONE_STATE_ARMED;
  for (unsigned i = 0; i < 200; ++i) Step();
  FlightControl_BeginTakeoff();
  droneState.state = DRONE_STATE_TAKEOFF;
}

static void TestDirectFusionControl(void)
{
  StartTakeoff();
  for (unsigned i = 0; i < 490; ++i)
  {
    const double u = (i * 0.01 - 0.35) / 1.60;
    if (u > 0.0 && u < 1.0)
    {
      height_m = 0.80 * u * u * (3.0 - 2.0 * u);
      acceleration_ms2 = (0.80 / (1.60 * 1.60)) * (6.0 - 12.0 * u);
    }
    else
    {
      height_m = u >= 1.0 ? 0.80 : 0.0;
      acceleration_ms2 = 0.0;
    }
    Step();
  }
  assert(droneState.state == DRONE_STATE_FLYING && last_log.altitude_control_active);
  assert(last_log.altitude_target == 80.0f);
  assert(SensorAcquisition_GetAltitudeFusion().sonar_accepted == 0U);

  bmp_enabled = false;
  const uint32_t pressure_updates = SensorAcquisition_GetAltitudeFusion().bmp_accepted;
  for (unsigned i = 0; i < 70; ++i) Step();
  const AltitudeFusionEstimate_t fused = SensorAcquisition_GetAltitudeFusion();
  assert(fused.status == ALTITUDE_FUSION_INVALID && fused.bmp_accepted == pressure_updates);
  assert(flightData.takeoff_altitude_available && last_log.altitude_control_active);
  assert(!FlightControl_IsLanding() && last_log.altitude_target == 80.0f);

  FlightControl_RequestLanding();
  Step();
  assert(FlightControl_IsLanding() && last_log.altitude_control_active);
  const float initial_landing_target = last_log.altitude_target;
  for (unsigned i = 0; i < 10; ++i) Step();
  assert(last_log.altitude_control_active && last_log.altitude_target < initial_landing_target);
}

static void TestTakeoffTimeout(void)
{
  StartTakeoff();
  for (unsigned i = 0; i < 1001U && !FlightControl_IsLanding(); ++i)
  {
    Step();
    assert(!last_log.altitude_control_active);
  }
  assert(FlightControl_IsLanding());
}

int main(void)
{
  TestDirectFusionControl();
  TestTakeoffTimeout();
  puts("Fused altitude controls takeoff, hold and landing without sonar or pressure eligibility checks.");
  return 0;
}
