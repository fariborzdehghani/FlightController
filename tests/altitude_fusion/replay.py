"""Replay a DroneLogger CSV or the altitude fusion package through the firmware C core."""

import argparse
import csv
import io
import math
from pathlib import Path
import subprocess
import zipfile


def read_input(path):
    reference = []
    if path.suffix.lower() == ".zip":
        with zipfile.ZipFile(path) as package:
            with package.open("flight_1_samples.csv") as stream:
                samples = list(csv.DictReader(io.TextIOWrapper(stream, encoding="utf-8-sig")))
            if "flight_1_realtime_replay.csv" in package.namelist():
                with package.open("flight_1_realtime_replay.csv") as stream:
                    reference = list(csv.DictReader(io.TextIOWrapper(stream, encoding="utf-8-sig")))
        return samples, reference
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream)), reference


def yes(value):
    return str(value).strip().lower() in ("true", "1")


def number(row, column, fallback=math.nan):
    value = row.get(column)
    return float(value) if value else fallback


def rows_for_replay(samples):
    records, inputs = [], []
    last_tick = last_echo = last_bmp = None
    for row in samples:
        tick = int(row["timestamp_ms"])
        if last_tick == tick:
            continue
        last_tick = tick
        echo = row.get("srf05_last_echo_ms")
        # Echo timestamp and raw distance identify a completed read. The
        # result column can describe a later timeout rather than this echo.
        echo_new = bool(echo and echo != last_echo)
        if echo_new:
            last_echo = echo
        if "fusion_bmp_sample_ms" in row and row.get("fusion_status"):
            bmp_time = row.get("fusion_bmp_sample_ms")
            bmp_new = bool(bmp_time and int(bmp_time) != last_bmp)
            bmp_cm = number(row, "fusion_bmp_relative_cm")
            bmp_tick = int(bmp_time) if bmp_time else tick
        else:
            # Older recordings lack conversion timing. Approximate the
            # firmware cadence from rows and keep equal measurements.
            bmp_cm = number(row, "bmp280_relative_cm")
            bmp_tick = tick
            bmp_new = last_bmp is None or (tick - last_bmp) % 2**32 >= 100
        if bmp_new:
            last_bmp = bmp_tick

        imu_valid = yes(row.get("imu_trace_valid")) and not int(row.get("imu_timing_flags") or 0) & 12
        allow = yes(row.get("landing_active")) or (row.get("state") == "3" and
                                                    not yes(row.get("altitude_control_active")))
        if row.get("altitude_fresh"):
            recorded_valid = yes(row["altitude_fresh"])
        else:
            recorded_valid = (yes(row.get("altitude_valid")) and
                            number(row, "srf05_age_ms") <= 300 and row.get("srf05_result") != "3")

        inputs.append(" ".join(map(str, (
            row["elapsed_ms"], tick, row.get("imu_sequence") or 0, row.get("imu_timestamp_ms") or tick,
            int(imu_valid), row["pitch"], row["roll"], number(row, "accel_x_g"),
            number(row, "accel_y_g"), number(row, "accel_z_g"),
            int(echo_new), echo or 0, number(row, "srf05_raw_distance_cm"),
            int(bmp_new), bmp_tick, bmp_cm, int(allow),
        ))))
        records.append({
            "recorded_fusion_active": int(yes(row.get("fusion_controls_altitude"))),
            "recorded_altitude_cm": number(row, "altitude"),
            "recorded_fusion_cm": number(row, "fusion_height_cm"),
            "recorded_fusion_sigma_cm": number(row, "fusion_sigma_height_cm"),
            "recorded_altitude_fresh": int(recorded_valid),
            "recorded_vz_ms": number(row, "Vz") if yes(row.get("Vz_valid")) else math.nan,
            "sonar_raw_cm": number(row, "srf05_raw_distance_cm") if echo_new else math.nan,
            "recorded_bmp_cm": number(row, "bmp280_relative_cm"),
            "bmp_observation_cm": bmp_cm if bmp_new else math.nan,
        })
    return records, inputs


def run_native(executable, inputs, offset, mode):
    command = [str(executable.resolve()), mode]
    if offset is not None:
        command.append(str(offset))
    return subprocess.run(command, input="\n".join(inputs) + "\n", encoding="utf-8",
                          capture_output=True, check=True).stdout


def plot(path, rows, reference):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def values(field, predicate=lambda row: True):
        return [float(row[field]) if predicate(row) else math.nan for row in rows]

    t = [float(row["elapsed_ms"]) * 0.001 for row in rows]
    fig, (altitude, velocity, uncertainty) = plt.subplots(3, 1, sharex=True, figsize=(10, 8),
                                                          layout="constrained")
    recorded_label = "Recorded control (fusion)" if any(r["recorded_fusion_active"] for r in rows) else "Recorded control"
    if any(math.isfinite(row["recorded_fusion_cm"]) for row in rows):
        altitude.plot(t, values("recorded_fusion_cm"), label="Recorded onboard fusion",
                      color="#386cb0", linewidth=1.5)
        uncertainty.plot(t, values("recorded_fusion_sigma_cm"),
                         label="Recorded height σ", color="#386cb0", alpha=0.65)
    else:
        altitude.plot(t, values("recorded_altitude_cm", lambda r: r["recorded_altitude_fresh"]),
                      label=recorded_label, color="#386cb0", linewidth=1.5)
    for axis, column, usable in ((altitude, "fusion_cm", "control_height_valid"),
                                 (velocity, "fusion_vz_ms", "control_velocity_valid")):
        stages = (
            ("Sonar-supported fusion", "#127d65", "-",
             lambda r: r[usable] == "1" and r["control_height_baro_aided"] == "0"),
            ("IMU + BMP280 degraded", "#087d93", "--",
             lambda r: r[usable] == "1" and r["control_height_baro_aided"] == "1"),
            ("Fusion unavailable for control", "#757575", "--",
             lambda r: r[usable] == "0" and r["fusion_status"] in ("1", "2", "3")),
            ("Fusion invalid (diagnostic)", "#a85644", ":", lambda r: r["fusion_status"] == "4"),
        )
        for name, color, style, valid in stages:
            if any(valid(row) for row in rows):
                axis.plot(t, values(column, valid), label=name, color=color, linestyle=style, linewidth=2)

    if reference:
        altitude.plot([float(r["elapsed_s"]) for r in reference],
                      [float(r["altitude_cm"]) for r in reference], label="Python prototype",
                      color="#8057a4", linewidth=1.4, alpha=0.85)
    for accepted, label, color, marker in ((True, "SRF05 used", "#127d65", "o"),
                                           (False, "SRF05 unused", "#cb681d", "x")):
        points = [(time, row["sonar_raw_cm"]) for time, row in zip(t, rows)
                  if math.isfinite(row["sonar_raw_cm"]) and (row["sonar_decision"] == "1") == accepted]
        if points:
            altitude.scatter(*zip(*points), label=label, color=color, marker=marker, s=20, zorder=4)
    altitude.legend(loc="upper left", ncols=2, fontsize=9)
    altitude.set_ylabel("Height (cm)")
    velocity.set_ylabel("Vertical speed (m/s)")
    if any(math.isfinite(row["recorded_vz_ms"]) for row in rows):
        velocity.plot(t, values("recorded_vz_ms"), label=recorded_label, color="#386cb0")
        velocity.legend(loc="upper left", fontsize=9)
    uncertainty.plot(t, values("sigma_height_cm"), color="#127d65", label="Height σ")
    uncertainty.set_ylabel("Height σ (cm)")
    speed_sigma = uncertainty.twinx()
    speed_sigma.plot(t, values("sigma_vz_ms"), color="#8057a4", linestyle="--", label="Vertical speed σ")
    speed_sigma.set_ylabel("Vertical speed σ (m/s)")
    uncertainty.legend(loc="upper left", fontsize=9)
    speed_sigma.legend(loc="upper right", fontsize=9)
    uncertainty.set_xlabel("Elapsed time (s)")
    for axis in (altitude, velocity, uncertainty):
        axis.grid(alpha=0.25)
    fig.suptitle("Flight altitude replay · no independent height measurement")
    fig.savefig(path, dpi=160)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="flight_1 ZIP or a DroneLogger samples.csv")
    parser.add_argument("--executable", type=Path, required=True, help="native altitude_fusion_replay")
    parser.add_argument("--output", type=Path, required=True, help="output directory")
    parser.add_argument("--offset-m", type=float, help="independently measured sonar offset in metres")
    parser.add_argument("--plot", action="store_true", help="make a comparison PNG (requires matplotlib)")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--previous-policy", action="store_true", help="historical sonar-required fusion")
    modes.add_argument("--sonar-only", action="store_true", help="current SRF05 estimator with attitude for tilt only")
    args = parser.parse_args()
    samples, reference = read_input(args.input)
    records, inputs = rows_for_replay(samples)
    mode = "sonar-only" if args.sonar_only else "0" if args.previous_policy else "1"
    replay = run_native(args.executable, inputs, args.offset_m, mode)
    result = list(csv.DictReader(io.StringIO(replay)))
    if len(records) != len(result):
        raise RuntimeError("Native replay did not produce one estimate per input")
    for prefix in sorted({max(1, len(inputs) // 3), max(1, len(inputs) * 2 // 3)}):
        prefix_output = run_native(args.executable, inputs[:prefix], args.offset_m, mode)
        if replay.splitlines()[:prefix + 1] != prefix_output.splitlines():
            raise RuntimeError(f"Causal prefix check failed at {prefix} samples")

    args.output.mkdir(parents=True, exist_ok=True)
    joined = [row | record for row, record in zip(result, records)]
    with (args.output / "replay.csv").open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=joined[0].keys())
        writer.writeheader()
        writer.writerows(joined)
    if args.plot:
        plot(args.output / "replay.png", joined, reference)
    final = joined[-1]
    largest_step = max(abs(float(a["fusion_cm"]) - float(b["fusion_cm"]))
                       for a, b in zip(joined, joined[1:])) if len(joined) > 1 else 0.0
    usable = sum(row["control_height_valid"] == "1" for row in joined)
    aided = sum(row["control_height_baro_aided"] == "1" for row in joined)
    print(f"{len(joined)} samples; causal prefixes match; {usable} eligible height samples, "
          f"{aided} IMU + BMP280; "
          f"max step {largest_step:.2f} cm; final {final['fusion_cm']} cm (status {final['fusion_status']}); "
          f"sonar {final['sonar_accepted']} accepted / {final['sonar_rejected']} rejected; "
          f"BMP280 {final['bmp_accepted']} accepted / {final['bmp_rejected']} rejected")


if __name__ == "__main__":
    main()
