#ifndef SENSOR_ACQUISITION_H
#define SENSOR_ACQUISITION_H

#include "Core.h"
#include "AltitudeFusion.h"
#include "SensorConfig.h"

typedef enum
{
  SENSOR_ACQUISITION_ERROR_NONE = 0,
  SENSOR_ACQUISITION_ERROR_MPU6050_CALIBRATION,
  SENSOR_ACQUISITION_ERROR_MPU6050_READ,
  SENSOR_ACQUISITION_ERROR_QMC5883_READ,
  SENSOR_ACQUISITION_ERROR_YAW_STABILIZATION_TIMEOUT,
  SENSOR_ACQUISITION_ERROR_BMP280_READ
} SensorAcquisitionError_t;

typedef struct
{
  SensorAcquisitionError_t error;
  HAL_StatusTypeDef hal_status;
} SensorAcquisitionResult_t;

void SensorAcquisition_Init(void);
SensorAcquisitionResult_t SensorAcquisition_Start(void);
SensorAcquisitionResult_t SensorAcquisition_Update(uint8_t allow_sonar_reacquisition);
void SensorAcquisition_ArmAltitudeFusion(uint32_t now_ms);
AltitudeFusionEstimate_t SensorAcquisition_GetAltitudeFusion(void);
/* Ground echoes remain available in the raw trace. Begin flight prediction
 * with the pre-arm reference and a fresh SRF05 trigger. */
void SensorAcquisition_SetFlightHeightEnabled(uint8_t enabled);
void SensorAcquisition_Stop(void);
uint8_t SensorAcquisition_IsReady(void);
FlightData_t SensorAcquisition_GetFlightData(void);

#endif /* SENSOR_ACQUISITION_H */
