# Flight-control altitude fusion

The four-state Kalman filter in [AltitudeFusion.c](Core/Modules/Src/AltitudeFusion.c)
estimates height, vertical speed, residual IMU acceleration bias and BMP280 height
bias. It combines MPU6050 acceleration projected in the firmware's MPU frame,
tilt-compensated SRF05 range and pressure height relative to ARM. It is the
sole source of altitude and vertical speed for takeoff, hover and landing.

## Firmware and DroneLogger

The firmware captures a pre-arm acceleration zero from 64 consecutive
stationary IMU samples and a trimmed mean of five to seven recent pressure readings. ARM freezes both
references. Prediction starts on TAKEOFF or on the first manual-throttle
activation. LAND continues the same estimate. Disarm resets it before the next
preflight. Without a fresh pressure reference the BMP280 update is unavailable.
Without a calibrated and fresh IMU the filter predicts at constant speed with
increased process uncertainty.

Measure the vertical distance from the SRF05 face to the takeoff surface with
the aircraft resting level. Pass that distance in metres as
`-DALTITUDE_FUSION_SONAR_OFFSET_M=<measured-distance>` when configuring CMake.
Quote the entire argument in PowerShell so that the decimal stays intact.
The ~8 cm minimum useful flight height is independent of this measurement.
Without a measured offset the filter uses tilt-compensated range, keeping
the historical height reference for configured targets and landing.
A flat, unchanged surface beneath the aircraft is part of the measurement model.

In DroneLogger, select **Full precision + sensor traces** to see the
configured target, raw SRF05 echoes, and calculated fusion altitude.
The sample inspector also shows the controller's moving PID setpoint.
Full-precision serial capture also records fusion. Format 11 identifies
active fusion and records height, velocity, uncertainty, status, sensor
decisions and the pressure input timestamp. DroneLogger reads older formats,
including format 10 shadow logs. Compact downloads carry format 9. The 104 KiB
sample budget holds 443 records. The radio bridge uses the same 64-byte packets.

## Starting parameters

| Input or policy | Starting value and purpose |
| --- | --- |
| IMU prediction | 80 ms causal low-pass time constant, 40 ms maximum sample age, 2 m/s² acceleration uncertainty with a usable IMU and 4 m/s² in constant-speed prediction. A prediction gap over 100 ms increases uncertainty and skips integration over the missing interval. |
| Bias random walks | 0.25 (m/s²)/√s for acceleration and 0.02 m/√s for pressure height. The BMP280 update changes its own bias only with a fresh, low-uncertainty sonar reference. |
| SRF05 validation | Driver range 8–400 cm, minimum tilt scale 0.80, normal 3.5σ and 30 cm innovation gates. The recovery gate is at most 30 cm for a local track or during acquisition/landing and 22 cm for a different track during the rest of the flight. Sonar corrections are limited to 8 cm normally and 4 cm during recovery. |
| SRF05 confirmation | Typically three consistent echoes across at least 100 ms. A tight near-ground first track or a return close to a recent anchor can qualify with two across at least 45 ms. Above 45 ms observation delay, an echo is too old. For shorter delays the residual uses a constant-speed time projection and the update uses a higher measurement variance. |
| BMP280 validation | A scheduled read at least 100 ms after the previous one, including equal measurements from different reads. Pressure height uses 0.50 m standard deviation normally and 0.28 m during aiding, with robust weighting above 2.5σ. During aiding, errors above 0.90 m are rejected and each pressure update can change height by at most 8 cm and speed by 0.24 m/s. Pressure bias stays fixed. The timestamp identifies the driver read. The existing normal-mode driver has no hardware conversion ID. [Bosch BMP280 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp280-ds001.pdf) |

## Direct altitude control

With height control enabled, acquisition publishes the current fused height
and speed to the controller every cycle. Sensor correction gates still
protect the estimator. Sonar age, barometer freshness, covariance and
fusion status are diagnostics. They do not pause altitude control or
replace the estimate with a cached altitude.

Liftoff uses a 5 cm rise from the fusion reference for 150 ms across
at least three control updates. The moving PID setpoint then approaches the
configured target at 20 cm/s. The D term uses the signed fused vertical
speed converted to cm/s. A controlled LAND slews toward the existing 12 cm
threshold at 10 cm/s before gradual throttle-down. Configured motor limits,
takeoff timeouts, descent timeout, attitude limit, heartbeat and DISARM
remain in the control path.

Host tests simulate reaching an 80 cm target with no sonar, holding it
after pressure loss even when the fusion status is INVALID, and starting
controlled descent. They also cover the no-rise takeoff timeout.
On-aircraft operation has not been tested for this change.

## Replay and host build

Use native CMake and a host C11 compiler. Run these commands in PowerShell from the repository root.

```powershell
cmake -S tests/altitude_fusion -B build/altitude-fusion/host
cmake --build build/altitude-fusion/host --config Release
ctest --test-dir build/altitude-fusion/host -C Release --output-on-failure
python tests/altitude_fusion/replay.py "$env:USERPROFILE\Desktop\flight_controller_altitude_fusion_agent.zip" --executable build/altitude-fusion/host/Release/altitude_fusion_replay.exe --output build/altitude-fusion/replay-coast --plot --previous-policy
```

The replay also accepts a DroneLogger `samples.csv`. The chart requires
Matplotlib. Omit `--plot` for a CSV using only the Python standard library.
Pass `--offset-m` only when the physical offset is known. Replay outcomes for
the supplied takeoff approximate startup with 0.883 g stationary acceleration
and a zero reference for the already-relative pressure series. The older
recording contains neither the actual pre-arm window nor BMP280 sample
timestamps. Its pressure observations are spaced at least 100 ms apart in
the replay. Causal prefixes are compared against the full replay by the
runner. Replay quality flags describe estimator diagnostics for the policies used
in earlier builds. The current controller uses the calculated height and speed.

The replay reconstructed a height eligible for control in 176 of 186
samples, including all 75 samples previously marked invalid in orange from
1.666 to 2.776 s. Those 75 samples qualify only for IMU + BMP280 coast after
liftoff. The estimator still rejected the echo at 1.410 s that sent the
recorded controller to 107.8 cm. The revised final height was 55.52 cm with
32.69 cm estimated standard deviation. The archive provides no independent
height measurement.

The native tests cover stationary tilt, synthetic motion, missing sensors,
false echoes, reacquisition, timestamps and covariance stability. They exercise
the actual acquisition and flight-control modules with simulated sensor and
motor interfaces through takeoff, hover, a controlled landing request and loss of
sonar during hover or descent. Tests verified that pressure aiding could
keep an airborne controller active, could not confirm liftoff, and yielded
to the existing fallback when pressure became stale or the sonar timeout
elapsed. All four STM32 CMake presets passed. The desktop decoded firmware-produced v8–v11 downloads and
v7, v8, v10 and v11 live frames. On-aircraft height accuracy, loop timing
and flight behavior are still unmeasured.
