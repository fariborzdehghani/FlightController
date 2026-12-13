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
static bool sonar_pending, sonar_enabled;
static double height_m, acceleration_ms2, pressure_shift_m;
static double yaw_rate_dps;
static float next_sonar_spike_cm;
static FlightLogData_t last_log;

uint32_t HAL_GetTick(void) { return tick_ms; }
void HAL_Delay(uint32_t ms) { tick_ms += ms; }
uint8_t MPU6050_IsReady(void) { return 1; }
HAL_StatusTypeDef MPU6050_Calibrate(void) { return HAL_OK; }
HAL_StatusTypeDef MPU6050_ReadAll(MPU6050_t *d)
{
  d->Ax_ms = d->Ay_ms = 0.0;
  d->Az_ms = 9.80665 + acceleration_ms2;
  d->Gz = yaw_rate_dps;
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
  *cm = next_sonar_spike_cm > 0.0f ? next_sonar_spike_cm : (float)(100 * height_m);
  next_sonar_spike_cm = 0.0f;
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
  assert(acquired.takeoff_altitude_available == fused.height_valid);
  assert(acquired.takeoff_altitude_coasting == fused.sonar_coasting);
  assert(acquired.Vz_valid == fused.velocity_valid);
  if (acquired.takeoff_altitude_available)
    assert(fabs(acquired.takeoff_altitude - fused.height_m * 100.0) < 0.0001);
  if (acquired.Vz_valid) assert(acquired.Vz == fused.velocity_ms);
  if (droneState.state >= DRONE_STATE_ARMED)
  {
    assert(FlightControl_Update(0.01) == HAL_OK);
    if (last_log.altitude_control_active)
    {
      assert(acquired.takeoff_altitude_available);
      const double rate = acquired.Vz_valid ? flightData.Vz * 100.0 : 0.0;
      assert(fabs(last_log.altitude_d + pid_altitude.Kd * rate) < 0.0001);
    }
  }
  if (droneState.state == DRONE_STATE_TAKEOFF && FlightControl_IsTakeoffComplete())
    droneState.state = DRONE_STATE_FLYING;
}

static void StartTakeoff(void)
{
  height_m = 0.0;
  last_log = (FlightLogData_t){0};
  acceleration_ms2 = pressure_shift_m = 0.0;
  next_sonar_spike_cm = 0.0f;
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

static void TestSrf05Flight(bool land_first, bool disable_loss_landing)
{
  StartTakeoff();
  Config.disableAltitudeLossLanding = disable_loss_landing;
  sonar_enabled = true;
  /* The other sensors disagree deliberately throughout takeoff and hover. */
  acceleration_ms2 = 0.6;
  pressure_shift_m = 1.4;
  for (unsigned i = 0; i < 520; ++i)
  {
    const double u = (i * 0.01 - 0.35) / 1.60;
    height_m = u <= 0.0 ? 0.0 : u >= 1.0 ? 0.80 : 0.80 * u * u * (3.0 - 2.0 * u);
    Step();
  }
  assert(droneState.state == DRONE_STATE_FLYING && last_log.altitude_control_active);
  assert(last_log.altitude_target == 80.0f);
  const AltitudeFusionEstimate_t fused = SensorAcquisition_GetAltitudeFusion();
  assert(fused.sonar_accepted > 0U && fused.height_valid && fused.velocity_valid);
  assert(!fused.imu_used && fused.bmp_decision == ALTITUDE_FUSION_NO_SAMPLE);
  assert(fabs(fused.height_m - height_m) < 0.02 && fabs(fused.velocity_ms) < 0.10);
  assert(fabs(flightData.fly_altitude - 7.2) < 0.001);

  next_sonar_spike_cm = 200.0f;
  for (unsigned i = 0; i < 10 && next_sonar_spike_cm > 0.0f; ++i) Step();
  assert(last_log.srf05_trace.raw_distance_cm == 200.0f);
  assert(last_log.srf05_trace.filter_result == ALTITUDE_FUSION_REJECTED_INNOVATION);
  assert(last_log.altitude_control_active && fabs(last_log.altitude - 80.0f) < 2.0f);

  if (land_first)
  {
    FlightControl_RequestLanding();
    Step();
    assert(FlightControl_IsLanding() && last_log.altitude_control_active);
    const float initial_landing_target = last_log.altitude_target;
    for (unsigned i = 0; i < 10; ++i) Step();
    assert(last_log.altitude_control_active && last_log.altitude_target < initial_landing_target);
  }

  sonar_enabled = false;
  for (unsigned i = 0; i < 35; ++i) Step();
  assert(flightData.takeoff_altitude_coasting && last_log.altitude_control_active);
  for (unsigned i = 0; i < 20; ++i) Step();
  assert(!flightData.takeoff_altitude_available && !flightData.Vz_valid);
  if (disable_loss_landing && !land_first)
  {
    assert(!FlightControl_IsLanding() && !last_log.altitude_control_active);
    const double held = Motors_Speed.front_left;
    for (unsigned i = 0; i < 50; ++i)
    {
      Step();
      assert(!FlightControl_IsLanding() && Motors_Speed.front_left == held);
    }
    sonar_enabled = true;
    height_m = 0.74;
    for (unsigned i = 0; i < 100 && !last_log.altitude_control_active; ++i) Step();
    assert(last_log.altitude_control_active && !FlightControl_IsLanding());
    assert(fabs(Motors_Speed.front_left - held) <= Config.takeoffThrottleRampPerSecond * 0.01);

    /* Manual takeover during another dropout must cancel automatic recovery. */
    for (unsigned i = 0; i < 100; ++i) Step();
    sonar_enabled = false;
    for (unsigned i = 0; i < 60; ++i) Step();
    assert(!flightData.takeoff_altitude_available && !last_log.altitude_control_active);
    const double manual = Motors_Speed.front_left + 1.0;
    assert(FlightControl_AdjustThrottle(1));
    sonar_enabled = true;
    for (unsigned i = 0; i < 100; ++i) Step();
    assert(flightData.takeoff_altitude_available && FlightControl_IsManualThrottle());
    assert(!last_log.altitude_control_active && !FlightControl_IsLanding());
    assert(fabs(Motors_Speed.front_left - manual) < 0.0001);
    return;
  }
  assert(FlightControl_IsLanding() && !last_log.altitude_control_active);
  assert(last_log.altitude_p == 0.0f && last_log.altitude_d == 0.0f);
}

static void TestAltitudeLossDuringClimb(bool disable_timeout)
{
  StartTakeoff();
  Config.disableAltitudeLossLanding = 1U;
  Config.disableSrf05Failsafe = disable_timeout;
  sonar_enabled = true;
  height_m = 0.10;
  for (unsigned i = 0; i < 100; ++i) Step();
  assert(last_log.altitude_control_active && droneState.state == DRONE_STATE_TAKEOFF);
  sonar_enabled = false;
  double applied = 0.0;
  for (unsigned i = 0; i < 70 && flightData.takeoff_altitude_available; ++i)
  {
    applied = Motors_Speed.front_left;
    Step();
  }
  assert(!flightData.takeoff_altitude_available && !last_log.altitude_control_active);
  assert(!FlightControl_IsAcquiringTakeoffHeight());
  const double target = last_log.altitude_target;
  for (unsigned i = 0; i < 1500 && !FlightControl_IsLanding(); ++i)
  {
    Step();
    assert(last_log.altitude_target == target && !last_log.altitude_control_active);
    assert(last_log.altitude_p == 0 && last_log.altitude_i == 0 && last_log.altitude_d == 0);
    assert(fabs(Motors_Speed.front_left - applied) < 0.0001);
  }
  assert(FlightControl_IsLanding() == !disable_timeout);
  if (disable_timeout)
  {
    FlightControl_RequestLanding();
    Step();
    assert(FlightControl_IsLanding() && Motors_Speed.front_left < applied);
  }
}

static void TestUnconfirmedTakeoff(void)
{
  StartTakeoff();
  sonar_enabled = true;
  /* Below 8 cm, sonar produces no usable echo even if the other sensors
   * suggest motion. The initial ramp should continue. */
  acceleration_ms2 = 0.6;
  pressure_shift_m = 0.5;
  for (unsigned i = 0; i < 100; ++i)
  {
    Step();
    assert(!FlightControl_IsLanding() && !last_log.altitude_control_active);
  }
  assert(fabs(flightData.takeoff_altitude) < 0.001);
  assert(!flightData.takeoff_altitude_available && !flightData.Vz_valid);
  assert(SensorAcquisition_GetAltitudeFusion().sonar_accepted == 0U);
  assert(last_log.base_throttle > Config.armThrottle);
  FlightControl_RequestLanding();
  Step();
  assert(FlightControl_IsLanding() && !last_log.altitude_control_active);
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

static void TestSrf05TriggerSpacing(void)
{
  droneState.state = DRONE_STATE_CONFIGURED;
  sonar_enabled = false;
  SensorAcquisition_Init();
  assert(SensorAcquisition_Start().hal_status == HAL_OK);
  Step();
  const uint32_t first_trigger_ms = tick_ms;
  assert(transmit_ms == first_trigger_ms);

  SensorAcquisition_ArmAltitudeFusion(tick_ms);
  SensorAcquisition_SetFlightHeightEnabled(1U);
  for (unsigned i = 0; i < 7U; ++i)
  {
    Step();
    assert(transmit_ms == first_trigger_ms);
  }
  Step();
  assert(transmit_ms == first_trigger_ms + 80U);
  SensorAcquisition_Stop();
}

static void TestDisarmedAltitude(void)
{
  droneState.state = DRONE_STATE_CONFIGURED;
  Motors_Speed = (MotorSpeeds_t){0};
  acceleration_ms2 = pressure_shift_m = 0.0;
  height_m = 0.0;
  sonar_enabled = true;
  SensorAcquisition_Init();
  assert(SensorAcquisition_Start().hal_status == HAL_OK);
  SensorAcquisition_ArmAltitudeFusion(tick_ms);
  SensorAcquisition_SetFlightHeightEnabled(1U);
  for (unsigned i = 0; i < 20; ++i) Step();
  assert(!SensorAcquisition_GetFlightData().takeoff_altitude_available);
  height_m = 0.12;
  for (unsigned i = 0; i < 100; ++i) Step();
  const FlightData_t sample = SensorAcquisition_GetFlightData();
  assert(sample.takeoff_altitude_available && fabs(sample.takeoff_altitude - 12.0) < 1.0);
  assert(sample.srf05_trace.flags & SRF05_TRACE_HAVE_ACCEPTED);
  assert(droneState.state == DRONE_STATE_CONFIGURED && Motors_Speed.front_left == 0.0);
  SensorAcquisition_SetFlightHeightEnabled(0U);
}

static void TestYawCorrectionDirection(void)
{
  StartTakeoff();
  Config.pidMaxOutput = 50.0;
  PID_Init(&pid_Gz, 0.02, 0.0, 0.0);

  for (int direction = -1; direction <= 1; ++direction)
  {
    yaw_rate_dps = 50.0 * direction;
    Step();
    const double base = last_log.base_throttle;
    assert(fabs(last_log.Gz_p + direction) < 0.0001);
    assert(fabs(Motors_Speed.front_left - (base - direction)) < 0.0001);
    assert(fabs(Motors_Speed.back_right - (base - direction)) < 0.0001);
    assert(fabs(Motors_Speed.front_right - (base + direction)) < 0.0001);
    assert(fabs(Motors_Speed.back_left - (base + direction)) < 0.0001);
  }

  FlightControl_Stop();
}

int main(void)
{
  TestSrf05Flight(false, false);
  TestSrf05Flight(true, false);
  TestSrf05Flight(false, true);
  TestSrf05Flight(true, true);
  TestAltitudeLossDuringClimb(false);
  TestAltitudeLossDuringClimb(true);
  TestUnconfirmedTakeoff();
  TestTakeoffTimeout();
  TestSrf05TriggerSpacing();
  TestDisarmedAltitude();
  TestYawCorrectionDirection();
  puts("SRF05 altitude loss landing, throttle hold, recovery and takeoff timeouts passed.");
  return 0;
}
