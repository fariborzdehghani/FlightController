#include "AppError.h"
#include "CommandProtocol.h"
#include "FlightRecorder.h"
#include "Logger.h"
#include "SensorAcquisition.h"

#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

DroneConfig_t Config;
DroneStateManager_t droneState = {.state = DRONE_STATE_INIT};
MotorSpeeds_t Motors_Speed;
FlightData_t flightData;
static uint32_t tick;
static unsigned estimator_starts;
static bool estimating_height;

uint32_t HAL_GetTick(void) { return tick; }
AppErrorCode_t AppError_GetCode(void) { return APP_ERROR_NONE; }
double FlightControl_GetHoverThrottleEstimate(void) { return 0.0; }
bool LogInformation(int code, const char *message) { (void)code; (void)message; return true; }
bool LogStringToPC(const char *data) { (void)data; return true; }
void SensorAcquisition_ArmAltitudeFusion(uint32_t now)
{
  assert(now == tick);
  ++estimator_starts;
}
void SensorAcquisition_SetFlightHeightEnabled(uint8_t enabled)
{
  estimating_height = enabled;
}
AltitudeFusionEstimate_t SensorAcquisition_GetAltitudeFusion(void)
{
  return (AltitudeFusionEstimate_t){.height_m = (float)flightData.takeoff_altitude / 100.0f};
}

static void MakeRequest(uint8_t request[64], uint8_t operation, uint32_t id, uint32_t sequence)
{
  memset(request, 0, 64u);
  request[0] = PACKET_TYPE_LOG_REQUEST;
  request[1] = operation;
  request[2] = FLIGHT_LOG_VERSION;
  FlightLog_Write32(request + 4, id);
  FlightLog_Write32(request + 8, sequence);
  FlightLog_Seal(request);
}

int main(int argc, char **argv)
{
  uint8_t config[COMMAND_PACKET_SIZE] = {PACKET_TYPE_CONFIGURATION};
  for (unsigned flags = 0; flags < 4; ++flags)
  {
    config[46] = flags & 1u;
    config[47] = flags >> 1;
    assert(CommandPacket_IsValidShape(config, sizeof(config)));
  }
  config[47] = 2u;
  assert(!CommandPacket_IsValidShape(config, sizeof(config)));
  config[47] = 0u;
  config[48] = 1u;
  assert(!CommandPacket_IsValidShape(config, sizeof(config)));

  uint8_t request[64], response[64];
  tick = UINT32_MAX - 1000u;
  const uint32_t waiting_since = tick;
  const uint32_t capture_id = 123u;
  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, capture_id, 1u);
  assert(!CommandPacket_IsValidShape(request, sizeof(request)));
  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, capture_id, 0u);
  assert(CommandPacket_IsValidShape(request, sizeof(request)));
  assert(!FlightRecorder_Respond(request, response, tick, false));

  Logger_RespondSensorCapture(request, response, tick, false);
  assert(FlightLog_IsResponseValid(response) && response[1] == FLIGHT_LOG_BUSY);
  assert(!Logger_IsSensorCaptureActive() && !estimating_height);
  flightData.fly_altitude = 2.0;
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(FlightLog_IsResponseValid(response) && response[1] == FLIGHT_LOG_OK);
  assert(FlightLog_Read32(response + 8) == FLIGHT_LOG_RECORD_SENSORS_SEQUENCE);
  assert(response[3] == 1u && response[12] == FLIGHT_LOG_SENSOR_WAITING);
  assert(Logger_IsSensorCaptureActive() && !estimating_height && estimator_starts == 0u);

  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, 124u, 0u);
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[1] == FLIGHT_LOG_BUSY && estimator_starts == 0u);

  for (uint32_t elapsed = 20u; elapsed <= 1080u; elapsed += 20u)
  {
    tick = waiting_since + elapsed;
    flightData.attitude_trace = (AttitudeTrace_t){
        .sequence = elapsed / 20u, .timestamp_ms = tick, .dt_ms = 20.0f, .valid = 1u,
        .accel_z_g = elapsed == 500u || elapsed > 1000u ? 1.12f : 1.0f};
    Logger_UpdateSensorCapture();
    if (elapsed < 1080u)
      assert(!FlightRecorder_IsRecording() && estimator_starts == 0u);
  }
  const uint32_t started = tick;
  assert(FlightRecorder_IsRecording() && estimating_height && estimator_starts == 1u);
  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, capture_id, 0u);
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[12] == FLIGHT_LOG_SENSOR_RECORDING && estimator_starts == 1u);
  MakeRequest(request, FLIGHT_LOG_BEGIN, 125u, 0u);
  assert(FlightRecorder_Respond(request, response, tick, false) && response[1] == FLIGHT_LOG_BUSY);

  for (uint32_t elapsed = 20u; elapsed <= 5000u; elapsed += 20u)
  {
    tick = started + elapsed;
    ++flightData.attitude_trace.sequence;
    flightData.attitude_trace.timestamp_ms = tick;
    flightData.roll_deg = (double)elapsed / 500.0;
    flightData.fly_altitude = 2.0 + (double)elapsed / 10000.0;
    flightData.srf05_trace = (Srf05Trace_t){
        .last_echo_ms = tick, .last_accepted_ms = tick,
        .raw_distance_cm = 12.0f + (float)elapsed / 100.0f,
        .valid = 1u, .flags = SRF05_TRACE_HAVE_ECHO | SRF05_TRACE_HAVE_ACCEPTED,
        .result = SRF05_TRACE_ACCEPTED, .filter_result = ALTITUDE_FUSION_ACCEPTED};
    Logger_UpdateSensorCapture();
  }
  assert(!FlightRecorder_IsRecording() && !Logger_IsSensorCaptureActive() && !estimating_height);
  assert(droneState.state == DRONE_STATE_INIT);

  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, capture_id, 0u);
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[1] == FLIGHT_LOG_OK && response[12] == FLIGHT_LOG_SENSOR_COMPLETE);
  assert(estimator_starts == 1u);

  MakeRequest(request, FLIGHT_LOG_BEGIN, 125u, 0u);
  assert(FlightRecorder_Respond(request, response, tick, false) && response[1] == FLIGHT_LOG_OK);
  static uint8_t blob[128u + 251u * FLIGHT_RECORDER_RECORD_SIZE];
  assert(FlightLog_Read32(response + 12) == sizeof(blob));
  for (uint32_t offset = 0u; offset < sizeof(blob); offset += FLIGHT_LOG_PAYLOAD_SIZE)
  {
    MakeRequest(request, FLIGHT_LOG_READ, 125u, offset / FLIGHT_LOG_PAYLOAD_SIZE);
    assert(FlightRecorder_Respond(request, response, tick, false) && response[1] == FLIGHT_LOG_OK);
    assert(FlightLog_IsResponseValid(response));
    memcpy(blob + offset, response + 12, response[3]);
  }
  assert(blob[4] == 11u && blob[6] == FLIGHT_LOG_FLAG_SENSOR_CAPTURE);
  assert(blob[16] == FLIGHT_RECORDER_SENSOR_INTERVAL_MS &&
         blob[18] == FLIGHT_LOG_STOP_SENSOR_COMPLETE);
  assert(FlightLog_Read32(blob + 28) - FlightLog_Read32(blob + 24) == 5000u);
  assert(blob[64] == 0u && blob[64 + 45] == 15u);
  FlightRecorderRecord_t last;
  memcpy(&last, blob + sizeof(blob) - sizeof(last), sizeof(last));
  assert(last.values[0] == 10.0f && last.bmp280_relative_cm == 50.0f);
  assert(last.srf05_trace.raw_distance_cm == 62.0f);
  for (unsigned i = 6u; i <= 10u; ++i) assert(last.values[i] == 0.0f);

  MakeRequest(request, FLIGHT_LOG_END, 125u, 0u);
  assert(FlightRecorder_Respond(request, response, tick, false) && response[1] == FLIGHT_LOG_OK);
  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, 126u, 0u);
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[12] == FLIGHT_LOG_SENSOR_WAITING);
  tick += 30000u;
  Logger_UpdateSensorCapture();
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[12] == FLIGHT_LOG_SENSOR_TIMED_OUT && estimator_starts == 1u);
  MakeRequest(request, FLIGHT_LOG_BEGIN, 127u, 0u);
  assert(FlightRecorder_Respond(request, response, tick, false) &&
         FlightLog_Read32(response + 12) == sizeof(blob));
  MakeRequest(request, FLIGHT_LOG_END, 127u, 0u);
  assert(FlightRecorder_Respond(request, response, tick, false) && response[1] == FLIGHT_LOG_OK);
  MakeRequest(request, FLIGHT_LOG_RECORD_SENSORS, 128u, 0u);
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[12] == FLIGHT_LOG_SENSOR_WAITING);
  Logger_EndFlight(FLIGHT_LOG_STOP_OPERATOR, 0u, HAL_OK, DRONE_STATE_INIT);
  Logger_RespondSensorCapture(request, response, tick, true);
  assert(response[12] == FLIGHT_LOG_SENSOR_CANCELLED && estimator_starts == 1u);
  if (argc == 2)
  {
    FILE *fixture = fopen(argv[1], "wb");
    assert(fixture && fwrite(blob, 1u, sizeof(blob), fixture) == sizeof(blob));
    fclose(fixture);
  }
  puts("Motors-off capture starts on sustained motion and preserves full traces.");
  return 0;
}
