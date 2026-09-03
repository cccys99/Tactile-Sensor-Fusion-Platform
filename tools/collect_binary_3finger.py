"""Preflight and record the MMF1 binary stream from the three-finger firmware.

The script first checks live sensor health without creating a CSV.  It only
starts saving after every sensor, timestamp and MCU health counter passes and
the user confirms in the terminal.
"""

import argparse
import csv
import struct
import sys
import time
from pathlib import Path


SERIAL_PORT = "COM4"
BAUD_RATE = 1_000_000
SAVE_FILE = Path("three_finger_binary_capture.csv")

MAGIC = b"MMF1"
PACKET_FORMAT = "<IHHIIHBBIII30fH"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)
CRC_OFFSET = PACKET_SIZE - 2


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE, identical to the STM32 implementation."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def csv_header() -> list[str]:
    columns = [
        "timestamp_hw", "sequence", "bmp_error_mask", "imu_error_mask",
        "deadline_miss_count", "queue_overflow_count", "uart_dma_error_count",
    ]
    for finger in range(1, 4):
        columns += [f"F{finger}_P{i}_Pa" for i in range(1, 5)]
        columns += [f"F{finger}_Acc{axis}_g" for axis in "XYZ"]
        columns += [f"F{finger}_Gyro{axis}_dps" for axis in "XYZ"]
    return columns


def row_from_packet(fields: tuple) -> list[float | int]:
    (_, version, frame_size, timestamp, sequence, bmp_errors, imu_errors, _,
     deadline_misses, queue_overflows, uart_errors, *tail) = fields
    if version != 1 or frame_size != PACKET_SIZE:
        raise ValueError(f"unsupported protocol: version={version}, size={frame_size}")
    values = tail[:-1]
    pressure, accel, gyro = values[:12], values[12:21], values[21:30]
    row: list[float | int] = [timestamp, sequence, bmp_errors, imu_errors,
                              deadline_misses, queue_overflows, uart_errors]
    for finger in range(3):
        row += list(pressure[finger * 4:(finger + 1) * 4])
        row += list(accel[finger * 3:(finger + 1) * 3])
        row += list(gyro[finger * 3:(finger + 1) * 3])
    return row


def read_frame(ser, buffer: bytearray, errors: dict[str, int],
               deadline: float | None = None) -> list[float | int] | None:
    """Return one CRC-checked frame, retaining enough bytes for resynchronization."""
    while True:
        if deadline is not None and time.monotonic() >= deadline:
            return None
        buffer.extend(ser.read(ser.in_waiting or 1))
        while True:
            marker = buffer.find(MAGIC)
            if marker < 0:
                if len(buffer) > len(MAGIC) - 1:
                    del buffer[:-(len(MAGIC) - 1)]
                break
            if marker:
                del buffer[:marker]
            if len(buffer) < PACKET_SIZE:
                break

            packet = bytes(buffer[:PACKET_SIZE])
            del buffer[:PACKET_SIZE]
            if crc16_ccitt(packet[:CRC_OFFSET]) != struct.unpack_from("<H", packet, CRC_OFFSET)[0]:
                errors["crc"] += 1
                continue
            try:
                return row_from_packet(struct.unpack(PACKET_FORMAT, packet))
            except ValueError:
                errors["header"] += 1


def timing_summary(rows: list[list[float | int]]) -> tuple[float, int, int, int]:
    """Return mean/min/max timestamp step and sequence-gap count."""
    if len(rows) < 2:
        return 0.0, 0, 0, 0
    steps = [int(rows[i][0]) - int(rows[i - 1][0]) for i in range(1, len(rows))]
    gaps = sum(max(0, int(rows[i][1]) - int(rows[i - 1][1]) - 1)
               for i in range(1, len(rows)))
    return sum(steps) / len(steps), min(steps), max(steps), gaps


def fingers_from_mask(mask: int) -> str:
    fingers = [f"F{index + 1}" for index in range(3) if mask & (1 << index)]
    return ", ".join(fingers) if fingers else "none"


def bmp_sensors_from_mask(mask: int) -> str:
    sensors = [f"S{index + 1}" for index in range(12) if mask & (1 << index)]
    return ", ".join(sensors) if sensors else "none"


def print_latest_values(row: list[float | int]) -> None:
    """Show one real frame so the operator can also make a physical plausibility check."""
    print("Latest live values:")
    for finger in range(3):
        offset = 7 + finger * 10
        pressure = ", ".join(f"{float(value):.1f}" for value in row[offset:offset + 4])
        accel = ", ".join(f"{float(value):.3f}" for value in row[offset + 4:offset + 7])
        gyro = ", ".join(f"{float(value):.1f}" for value in row[offset + 7:offset + 10])
        print(f"  F{finger + 1}: P(Pa)=[{pressure}]  Acc(g)=[{accel}]  Gyro(dps)=[{gyro}]")


def preflight(ser, seconds: float) -> bool:
    """Check all live inputs before a data file is allowed to be created."""
    buffer = bytearray()
    errors = {"crc": 0, "header": 0}
    rows: list[list[float | int]] = []
    ser.reset_input_buffer()
    deadline = time.monotonic() + seconds
    print(f"Preflight: checking {seconds:.1f} s of live data on {ser.port} ...")
    while time.monotonic() < deadline:
        row = read_frame(ser, buffer, errors, deadline)
        if row is None:
            break
        rows.append(row)

    mean_dt, min_dt, max_dt, gaps = timing_summary(rows)
    bmp_mask = 0
    imu_mask = 0
    health_nonzero = False
    for row in rows:
        bmp_mask |= int(row[2])
        imu_mask |= int(row[3])
        health_nonzero |= any(int(value) != 0 for value in row[4:7])

    enough_frames = len(rows) >= max(100, int(seconds * 150))
    timing_ok = len(rows) >= 2 and min_dt == 5 and max_dt == 5 and gaps == 0
    framing_ok = errors["crc"] == 0 and errors["header"] == 0
    sensors_ok = bmp_mask == 0 and imu_mask == 0
    passed = enough_frames and timing_ok and framing_ok and sensors_ok and not health_nonzero

    print(f"Preflight frames={len(rows)}, dt={mean_dt:.3f} ms "
          f"(min={min_dt}, max={max_dt}), rate={(1000.0 / mean_dt) if mean_dt else 0.0:.2f} Hz")
    print(f"  BMP: {'PASS' if bmp_mask == 0 else 'FAIL'} (mask={bmp_mask}, sensors={bmp_sensors_from_mask(bmp_mask)})")
    print(f"  IMU: {'PASS' if imu_mask == 0 else 'FAIL'} (mask={imu_mask}, fingers={fingers_from_mask(imu_mask)})")
    print(f"  Timing: {'PASS' if timing_ok else 'FAIL'} (sequence gaps={gaps})")
    print(f"  CRC/header: {'PASS' if framing_ok else 'FAIL'} (crc={errors['crc']}, header={errors['header']})")
    print(f"  MCU counters: {'PASS' if not health_nonzero else 'FAIL'}")
    if rows:
        print_latest_values(rows[-1])

    if not passed:
        print("\nPRECHECK FAILED: no CSV has been created. Check the reported finger, "
              "reset the board if needed, then run this command again.")
    return passed


def record(ser, save_file: Path) -> None:
    """Save only post-confirmation frames and display timing/health while recording."""
    buffer = bytearray()
    errors = {"crc": 0, "header": 0}
    valid = 0
    last_timestamp: int | None = None
    intervals: list[int] = []
    latest_health: tuple[int, int, int] | None = None
    previous_sensor_state: tuple[int, int] | None = None
    previous_health: tuple[int, int, int] | None = None
    started = time.monotonic()

    ser.reset_input_buffer()
    with save_file.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(csv_header())
        print(f"\nRecording to {save_file}. Press Ctrl+C to stop.")
        try:
            while True:
                row = read_frame(ser, buffer, errors)
                if row is None:
                    continue
                writer.writerow(row)
                valid += 1
                timestamp = int(row[0])
                latest_health = (int(row[4]), int(row[5]), int(row[6]))
                sensor_state = (int(row[2]), int(row[3]))
                if sensor_state != previous_sensor_state:
                    if sensor_state[0] != 0 or sensor_state[1] != 0:
                        print("WARNING: live sensor error: "
                              f"BMP mask={sensor_state[0]} ({bmp_sensors_from_mask(sensor_state[0])}); "
                              f"IMU mask={sensor_state[1]} ({fingers_from_mask(sensor_state[1])})")
                    elif previous_sensor_state is not None:
                        print("RECOVERED: live BMP/IMU error masks returned to zero.")
                    previous_sensor_state = sensor_state
                if latest_health != previous_health:
                    if any(latest_health):
                        print("WARNING: MCU health counters changed: "
                              f"deadline={latest_health[0]}, queue={latest_health[1]}, "
                              f"uart={latest_health[2]}")
                    previous_health = latest_health
                if last_timestamp is not None:
                    intervals.append(timestamp - last_timestamp)
                last_timestamp = timestamp

                if valid % 200 == 0:
                    mean_dt = sum(intervals) / len(intervals) if intervals else 0.0
                    rate = 1000.0 / mean_dt if mean_dt else 0.0
                    print(f"frames={valid}, mean_dt={mean_dt:.3f} ms, rate={rate:.2f} Hz, "
                          f"crc_fail={errors['crc']}, bad_header={errors['header']}, "
                          f"deadline={latest_health[0]}, queue={latest_health[1]}, "
                          f"uart={latest_health[2]}")
        except KeyboardInterrupt:
            elapsed = time.monotonic() - started
            mean_dt = sum(intervals) / len(intervals) if intervals else 0.0
            print(f"\nSaved {valid} frames to {save_file} in {elapsed:.1f}s.")
            if intervals:
                print(f"timestamp interval: mean={mean_dt:.3f} ms, min={min(intervals)} ms, "
                      f"max={max(intervals)} ms, rate={1000.0 / mean_dt:.2f} Hz")
            print(f"CRC failures={errors['crc']}, bad headers={errors['header']}")
            if latest_health is not None:
                print("MCU counters: "
                      f"deadline_miss={latest_health[0]}, "
                      f"queue_overflow={latest_health[1]}, "
                      f"uart_dma_error={latest_health[2]}")


def collect(port: str, save_file: Path, preflight_seconds: float, auto_start: bool) -> None:
    # Import here so the offline protocol self-test works before pyserial is installed.
    import serial

    if save_file.exists():
        raise FileExistsError(f"Refusing to overwrite {save_file}. Choose a new --output name.")
    if preflight_seconds <= 0:
        raise ValueError("--preflight-seconds must be greater than zero")

    with serial.Serial(port, BAUD_RATE, timeout=0.1) as ser:
        if not preflight(ser, preflight_seconds):
            return
        if not auto_start:
            answer = input("\nAll checks passed. Press Enter to start saving; type q then Enter to cancel: ")
            if answer.strip().lower() in {"q", "quit", "n", "no"}:
                print("Cancelled. No CSV has been created.")
                return
        record(ser, save_file)


def self_test() -> None:
    """Verify the on-wire size, CRC and CSV mapping without hardware."""
    payload = struct.pack(
        "<IHHIIHBBIII30f",
        int.from_bytes(MAGIC, "little"), 1, PACKET_SIZE, 12345, 7, 0, 0, 0,
        0, 0, 0,
        *[float(i) for i in range(30)],
    )
    packet = payload + struct.pack("<H", crc16_ccitt(payload))
    fields = struct.unpack(PACKET_FORMAT, packet)
    row = row_from_packet(fields)
    assert len(packet) == PACKET_SIZE
    assert crc16_ccitt(packet[:CRC_OFFSET]) == fields[-1]
    assert len(row) == len(csv_header()) == 37
    assert row[0] == 12345 and row[1] == 7
    timing_rows = []
    for index in range(4):
        timing_row = row.copy()
        timing_row[0] = 12345 + index * 5
        timing_row[1] = 7 + index
        timing_rows.append(timing_row)
    assert timing_summary(timing_rows) == (5.0, 5, 5, 0)
    assert fingers_from_mask(0b010) == "F2"
    assert bmp_sensors_from_mask(0b1001) == "S1, S4"
    print(f"packet_size={PACKET_SIZE}; csv_columns={len(row)}; "
          "crc_test=PASS; preflight_logic=PASS")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Preflight and record STM32 MMF1 binary frames.")
    parser.add_argument("--port", default=SERIAL_PORT, help=f"serial port (default: {SERIAL_PORT})")
    parser.add_argument("--output", type=Path, default=SAVE_FILE,
                        help=f"new CSV output path (default: {SAVE_FILE})")
    parser.add_argument("--preflight-seconds", type=float, default=2.0,
                        help="live health-check duration before saving (default: 2.0)")
    parser.add_argument("--auto-start", action="store_true",
                        help="start saving immediately after a passing preflight")
    parser.add_argument("--self-test", action="store_true", help="verify the packet decoder only")
    args = parser.parse_args()
    try:
        if args.self_test:
            self_test()
        else:
            collect(args.port, args.output, args.preflight_seconds, args.auto_start)
    except KeyboardInterrupt:
        print("\nCancelled. No additional frames were saved.")
    except Exception as exc:
        sys.exit(f"Error: {exc}")
