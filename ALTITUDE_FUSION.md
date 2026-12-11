# SRF05 altitude estimation

The standard firmware derives altitude and vertical speed from SRF05 echoes.
The filter in [AltitudeFusion.c](Core/Modules/Src/AltitudeFusion.c) corrects both
estimates using tilt-compensated range and predicts at constant vertical
speed between echoes. The MPU6050 still supplies attitude for tilt
compensation and stabilization. The BMP280 remains a separate
diagnostic trace referenced to ARM.

## Firmware and DroneLogger

Prediction starts on TAKEOFF or on the first manual-throttle activation.
LAND continues the same estimate. Disarm resets it before the next preflight.

Measure the vertical distance from the SRF05 face to the takeoff surface with
the aircraft resting level. Pass that distance in metres as
`-DALTITUDE_FUSION_SONAR_OFFSET_M=<measured-distance>` when configuring CMake.
Quote the entire argument in PowerShell so that the decimal stays intact.
The ~8 cm minimum useful flight height is independent of this measurement.
Without a measured offset the filter uses tilt-compensated range, keeping
the historical height reference for configured targets and landing.
A flat, unchanged surface beneath the aircraft is part of the measurement model.

In DroneLogger, select **Full precision + sensor traces** and open the
**Altitude** plot. **Raw SRF05** shows measured range, including echoes rejected
by the estimator. **Fusion altitude** shows the filtered SRF05-based height.
The sample inspector shows the raw echo, accept/reject decision, age of the
last accepted echo, and controller PID setpoint. Format 11 preserves those
fields in downloads and full-precision serial logs. Compare raw range against
an independently measured distance to assess absolute accuracy.

## SRF05 filtering

| Input or policy | Starting value and purpose |
| --- | --- |
| Prediction | Constant speed between accepted echoes. A prediction gap over 100 ms increases uncertainty and skips integration over the missing interval. |
| SRF05 validation | Driver range 8–400 cm, minimum tilt scale 0.80, normal 3.5σ and 30 cm innovation gates. Recovery after a stale track requires an echo within 25 cm of the last accepted height and at most 30 cm from the prediction. Sonar corrections are limited to 8 cm normally and 4 cm during recovery. |
| Isolated echoes during tracking | Project up to five accepted echoes from the 300 ms leading up to the last good echo to the time of the new echo using estimated vertical speed. Once the history contains three echoes, reject a new echo that disagrees with their median. The gate starts at 6 cm and widens with vertical speed and the age of the last accepted echo. The Kalman update uses the new echo only. |
| SRF05 confirmation | Typically three consistent echoes across at least 100 ms. A tight near-ground first track or a return close to a recent anchor can qualify with two across at least 45 ms. Above 45 ms observation delay, an echo is too old. For shorter delays the residual uses a constant-speed time projection and the update uses a higher measurement variance. |

## Altitude control

The controller uses the predicted estimate between accepted echoes. After
the 300 ms fresh echo window, a track with at least three accepted echoes
can guide altitude control for up to 500 ms after the last accepted echo.
This extension requires an estimated height uncertainty of at most 20 cm
and speed uncertainty of at most 0.50 m/s. A rejected echo leaves the last
accepted timestamp running toward expiry. The altitude PID uses the
estimated vertical speed for damping when speed is valid. During the
extension it holds the integral and pauses hover learning and takeoff
settling. The transition to FLYING requires the fused altitude to settle
at the configured target with recent echo support.

Liftoff uses a valid 5 cm rise from the fusion reference for 150 ms across
at least three control updates. Below the SRF05's approximately 8 cm reporting
threshold, missing echoes are expected and the bounded takeoff ramp can continue.
The moving PID setpoint then approaches the configured target at 20 cm/s.
A controlled LAND slews toward the existing 12 cm
threshold at 10 cm/s before gradual throttle-down. Configured motor limits,
takeoff timeouts, descent timeout, attitude limit, heartbeat and DISARM
remain in the control path. Loss of valid height during automatic altitude
control starts the existing gradual throttle-down from the applied collective.

Host tests simulate reaching an 80 cm target with disagreeing MPU6050 and
BMP280 inputs, tracking through an isolated false echo, and switching to
throttle-down after loss of usable SRF05 height during hover or controlled
descent. They also cover the initial absence of usable echoes and the
no-rise takeoff timeout.

## Replay and host build

Use native CMake and a host C11 compiler. Run these commands in PowerShell from the repository root.

```powershell
cmake -S tests/altitude_fusion -B build/altitude-fusion/host
cmake --build build/altitude-fusion/host --config Release
ctest --test-dir build/altitude-fusion/host -C Release --output-on-failure
python tests/altitude_fusion/replay.py "$env:USERPROFILE\Desktop\flight_controller_altitude_fusion_agent.zip" --executable build/altitude-fusion/host/Release/altitude_fusion_replay.exe --output build/altitude-fusion/replay-coast --plot --previous-policy
```

The replay reproduces the historical IMU, BMP280 and SRF05 fusion and also
accepts a DroneLogger `samples.csv`. The chart requires
Matplotlib. Omit `--plot` for a CSV using only the Python standard library.
Pass `--offset-m` only when the physical offset is known. Replay outcomes for
the supplied takeoff approximate startup with 0.883 g stationary acceleration
and a zero reference for the already-relative pressure series. The older
recording contains neither the actual pre-arm window nor BMP280 sample
timestamps. Its pressure observations are spaced at least 100 ms apart in
the replay. Causal prefixes are compared against the full replay by the
runner. Replay uses the synthetic starting references described above.

The replay reconstructed a height eligible for control in 176 of 186
samples, including all 75 samples previously marked invalid in orange from
1.666 to 2.776 s. Those 75 samples qualify only for IMU + BMP280 coast after
liftoff. The estimator still rejected the echo at 1.410 s that sent the
recorded controller to 107.8 cm. The revised final height was 55.52 cm with
32.69 cm estimated standard deviation. The archive provides no independent
height measurement.

The native tests cover stationary tilt, synthetic motion, missing sensors,
false echoes, reacquisition, delayed measurements and covariance stability.
The host flight-control tests use the actual acquisition and control modules
with simulated sensor and motor interfaces. On-aircraft height accuracy,
loop timing and flight behavior are still unmeasured.
