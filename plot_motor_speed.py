import argparse
import csv
import math
import sys
import time
from pathlib import Path


def import_matplotlib():
    try:
        import matplotlib.pyplot as plt
    except ModuleNotFoundError as error:
        missing = error.name
        print(f"Missing Python package: {missing}", file=sys.stderr)
        print("Install dependencies with:", file=sys.stderr)
        print("  python -m pip install matplotlib", file=sys.stderr)
        raise SystemExit(1)

    return plt


def import_serial():
    try:
        import serial
    except ModuleNotFoundError:
        print("Missing Python package: serial", file=sys.stderr)
        print("Install dependencies with:", file=sys.stderr)
        print("  python -m pip install pyserial", file=sys.stderr)
        raise SystemExit(1)

    return serial


def parse_args():
    parser = argparse.ArgumentParser(description="Read MATRIX motor speed CSV from serial and draw a graph.")
    parser.add_argument("--port", default="COM8", help="Serial port, for example COM8.")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate.")
    parser.add_argument("--csv", default="data/motor_speed_data_mm.csv", help="Output CSV file.")
    parser.add_argument("--deg-png", default="assets/motor_speed_graph.png", help="Output deg/s graph PNG file.")
    parser.add_argument("--png", default="assets/motor_speed_graph_mm.png", help="Output mm/s graph PNG file.")
    parser.add_argument("--rpm-png", default="assets/motor_speed_graph_rpm.png", help="Output RPM graph PNG file.")
    parser.add_argument("--input-csv", help="Read existing CSV instead of opening serial.")
    parser.add_argument("--wheel-diameter", type=float, default=65.0, help="Wheel diameter in millimeters.")
    parser.add_argument("--timeout", type=float, default=60.0, help="Stop if no full test is received in this many seconds.")
    parser.add_argument("--max-power", type=int, default=100, help="Last power value expected from the Arduino sketch.")
    return parser.parse_args()


def read_samples(serial_module, port, baud, timeout, max_power):
    rows = []
    start_time = time.monotonic()
    header_seen = False

    print(f"Opening {port} at {baud}. Press UP or DOWN on the robot to start the test.")

    with serial_module.Serial(port, baud, timeout=1) as ser:
        while time.monotonic() - start_time < timeout:
            raw_line = ser.readline()
            if not raw_line:
                continue

            line = raw_line.decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            if line == "power,left_deg_s,right_deg_s,avg_deg_s,battery_v":
                header_seen = True
                print(line)
                continue

            if not header_seen:
                continue

            parts = line.split(",")
            if len(parts) != 5:
                continue

            try:
                row = {
                    "power": int(parts[0]),
                    "left_deg_s": float(parts[1]),
                    "right_deg_s": float(parts[2]),
                    "avg_deg_s": float(parts[3]),
                    "battery_v": float(parts[4]),
                }
            except ValueError:
                continue

            rows.append(row)
            print(line)

            if row["power"] >= max_power:
                break

    if not rows:
        raise RuntimeError("No data received. Check COM port, close Serial Monitor, then press the robot button.")

    return rows


def read_csv(path):
    with path.open("r", newline="", encoding="utf-8") as file:
        reader = csv.DictReader(file)
        rows = []

        for raw_row in reader:
            rows.append({
                "power": int(raw_row["power"]),
                "left_deg_s": float(raw_row["left_deg_s"]),
                "right_deg_s": float(raw_row["right_deg_s"]),
                "avg_deg_s": float(raw_row["avg_deg_s"]),
                "battery_v": float(raw_row["battery_v"]),
            })

    if not rows:
        raise RuntimeError(f"No data in {path}")

    return rows


def add_mm_per_sec(rows, wheel_diameter_mm):
    wheel_circumference_mm = math.pi * wheel_diameter_mm

    for row in rows:
        row["left_mm_s"] = row["left_deg_s"] * wheel_circumference_mm / 360.0
        row["right_mm_s"] = row["right_deg_s"] * wheel_circumference_mm / 360.0
        row["avg_mm_s"] = row["avg_deg_s"] * wheel_circumference_mm / 360.0
        row["left_rpm"] = row["left_deg_s"] / 6.0
        row["right_rpm"] = row["right_deg_s"] / 6.0
        row["avg_rpm"] = row["avg_deg_s"] / 6.0


def save_csv(rows, path):
    path.parent.mkdir(parents=True, exist_ok=True)

    fieldnames = [
        "power",
        "left_deg_s",
        "right_deg_s",
        "avg_deg_s",
        "left_mm_s",
        "right_mm_s",
        "avg_mm_s",
        "left_rpm",
        "right_rpm",
        "avg_rpm",
        "battery_v",
    ]

    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def draw_deg_graph(plt, rows, path):
    path.parent.mkdir(parents=True, exist_ok=True)

    power = [row["power"] for row in rows]
    left = [row["left_deg_s"] for row in rows]
    right = [row["right_deg_s"] for row in rows]
    average = [row["avg_deg_s"] for row in rows]
    battery = sum(row["battery_v"] for row in rows) / len(rows)

    plt.figure(figsize=(9, 5))
    plt.plot(power, left, marker="o", linewidth=1.8, label="M1 left")
    plt.plot(power, right, marker="o", linewidth=1.8, label="M2 right")
    plt.plot(power, average, marker="o", linewidth=2.4, label="average")
    plt.title(f"Motor power to wheel angular speed, battery {battery:.2f} V")
    plt.xlabel("Motor command power, 0..100")
    plt.ylabel("Wheel angular speed, deg/s")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(path, dpi=160)


def draw_mm_graph(plt, rows, path, wheel_diameter_mm):
    path.parent.mkdir(parents=True, exist_ok=True)

    power = [row["power"] for row in rows]
    left = [row["left_mm_s"] for row in rows]
    right = [row["right_mm_s"] for row in rows]
    average = [row["avg_mm_s"] for row in rows]
    battery = sum(row["battery_v"] for row in rows) / len(rows)

    plt.figure(figsize=(9, 5))
    plt.plot(power, left, marker="o", linewidth=1.8, label="M1 left")
    plt.plot(power, right, marker="o", linewidth=1.8, label="M2 right")
    plt.plot(power, average, marker="o", linewidth=2.4, label="average")
    plt.title(f"Motor power to robot speed, wheel {wheel_diameter_mm:.1f} mm, battery {battery:.2f} V")
    plt.xlabel("Motor command power, 0..100")
    plt.ylabel("Robot speed, mm/s")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(path, dpi=160)


def draw_rpm_graph(plt, rows, path):
    path.parent.mkdir(parents=True, exist_ok=True)

    power = [row["power"] for row in rows]
    left = [row["left_rpm"] for row in rows]
    right = [row["right_rpm"] for row in rows]
    average = [row["avg_rpm"] for row in rows]
    battery = sum(row["battery_v"] for row in rows) / len(rows)

    plt.figure(figsize=(9, 5))
    plt.plot(power, left, marker="o", linewidth=1.8, label="M1 left")
    plt.plot(power, right, marker="o", linewidth=1.8, label="M2 right")
    plt.plot(power, average, marker="o", linewidth=2.4, label="average")
    plt.title(f"Motor power to wheel speed, battery {battery:.2f} V")
    plt.xlabel("Motor command power, 0..100")
    plt.ylabel("Wheel speed, rpm")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(path, dpi=160)


def main():
    args = parse_args()
    plt = import_matplotlib()

    csv_path = Path(args.csv)
    deg_png_path = Path(args.deg_png)
    png_path = Path(args.png)
    rpm_png_path = Path(args.rpm_png)

    if args.input_csv:
        rows = read_csv(Path(args.input_csv))
    else:
        serial_module = import_serial()
        rows = read_samples(serial_module, args.port, args.baud, args.timeout, args.max_power)

    add_mm_per_sec(rows, args.wheel_diameter)
    save_csv(rows, csv_path)
    draw_deg_graph(plt, rows, deg_png_path)
    draw_mm_graph(plt, rows, png_path, args.wheel_diameter)
    draw_rpm_graph(plt, rows, rpm_png_path)

    print(f"Saved CSV: {csv_path.resolve()}")
    print(f"Saved deg/s graph: {deg_png_path.resolve()}")
    print(f"Saved graph: {png_path.resolve()}")
    print(f"Saved RPM graph: {rpm_png_path.resolve()}")


if __name__ == "__main__":
    main()
