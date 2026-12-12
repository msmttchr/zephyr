import argparse
import csv
import time
import serial


def parse_kv_tokens(line: str) -> dict[str, str]:
    kv: dict[str, str] = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            kv[k] = v
    return kv


def parse_wake_line(line: str) -> dict | None:
    if not line.startswith("WAKE "):
        return None
    kv = parse_kv_tokens(line)
    required = {"N", "MS", "TICKS", "CYC32", "CYC64"}
    if not required.issubset(kv.keys()):
        return None

    try:
        sleep_wakes = int(kv["SLEEP_WAKES"], 0) if "SLEEP_WAKES" in kv else ""
        return {
            "n": int(kv["N"], 0),
            "ms": int(kv["MS"], 0),
            "ticks": int(kv["TICKS"], 0),
            "cyc32": int(kv["CYC32"], 0),
            "cyc64": int(kv["CYC64"], 0),
            "sleep_wakes": sleep_wakes,
        }
    except ValueError:
        return None


def flush_uart(ser: serial.Serial, settle_s: float = 0.05) -> None:
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    time.sleep(settle_s)
    ser.reset_input_buffer()


def run_logger(
    port: str,
    baud: int,
    out_csv: str,
    max_samples: int | None = None,
    max_seconds: float | None = None,
    waker_ms_fallback: int | None = None,
) -> None:
    current_waker_ms = str(waker_ms_fallback) if waker_ms_fallback is not None else ""
    t0_pc: float | None = None
    t0_ms: int | None = None
    captured = 0
    latest = None

    with serial.Serial(port, baud, timeout=2.0) as ser, open(
        out_csv, "w", newline=""
    ) as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "sample_idx",
                "n",
                "pc_elapsed_s",
                "zeph_elapsed_s",
                "diff_s",
                "ppm",
                "ms",
                "ticks",
                "cyc32",
                "cyc64",
                "sleep_wakes",
                "waker_ms",
            ]
        )

        print(f"Opened {port} @ {baud}.")
        flush_uart(ser)

        start_wall: float | None = None

        try:
            while True:
                if max_samples is not None and captured >= max_samples:
                    print(f"\nReached max_samples ({max_samples}).")
                    break

                raw = ser.readline().decode("utf-8", errors="replace").strip()
                if not raw:
                    if (
                        max_seconds is not None
                        and start_wall is not None
                        and (time.monotonic() - start_wall) >= max_seconds
                    ):
                        print("\nReached max_seconds limit.")
                        break
                    continue

                now_pc = time.monotonic()
                if start_wall is None:
                    start_wall = now_pc

                if max_seconds is not None and (now_pc - start_wall) >= max_seconds:
                    print("\nReached max_seconds limit.")
                    break

                if raw.startswith("STREAM_START "):
                    kv = parse_kv_tokens(raw)
                    if "WAKER_MS" in kv:
                        current_waker_ms = kv["WAKER_MS"]
                    print(f"[EVENT] {raw}")
                    continue

                sample = parse_wake_line(raw)
                if sample is None:
                    print(raw)
                    continue

                if t0_pc is None or t0_ms is None:
                    t0_pc = now_pc
                    t0_ms = sample["ms"]
                    print(f"--- Baseline captured at N={sample['n']} MS={sample['ms']} ---")
                    continue

                pc_elapsed_s = now_pc - t0_pc
                zeph_elapsed_s = (sample["ms"] - t0_ms) / 1000.0
                diff_s = zeph_elapsed_s - pc_elapsed_s
                ppm = (diff_s / pc_elapsed_s) * 1e6 if pc_elapsed_s > 0 else 0.0

                captured += 1
                latest = (pc_elapsed_s, zeph_elapsed_s, diff_s, ppm)

                writer.writerow(
                    [
                        captured,
                        sample["n"],
                        f"{pc_elapsed_s:.6f}",
                        f"{zeph_elapsed_s:.6f}",
                        f"{diff_s:.6f}",
                        f"{ppm:.2f}",
                        sample["ms"],
                        sample["ticks"],
                        sample["cyc32"],
                        sample["cyc64"],
                        sample["sleep_wakes"],
                        current_waker_ms,
                    ]
                )
                f.flush()

                wakes_str = (
                    f" | wakes={sample['sleep_wakes']}"
                    if sample["sleep_wakes"] != ""
                    else ""
                )
                print(
                    f"#{sample['n']:4d} (cap={captured}) | "
                    f"t={pc_elapsed_s:6.1f}s | diff={diff_s:+7.4f}s | "
                    f"ppm={ppm:+7.2f}{wakes_str}"
                )

        except KeyboardInterrupt:
            print("\nStopped by user.")

    if latest is None:
        print("No WAKE samples captured past baseline.")
    else:
        pc_elapsed_s, zeph_elapsed_s, diff_s, ppm = latest
        print(
            f"\n=== Summary ===\n"
            f"samples={captured}, duration={pc_elapsed_s:.1f}s, "
            f"diff={diff_s:+.4f}s, ppm={ppm:+.2f} ppm"
        )
    print(f"Saved stream log to {out_csv}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Capture free-running Zephyr WAKE stream to CSV.")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out", dest="out_csv", default="wba55cg_stream.csv")
    parser.add_argument("--max-samples", type=int, default=None, help="Stop after N logged samples")
    parser.add_argument("--max-seconds", type=float, default=None, help="Stop after N seconds")
    parser.add_argument(
        "--waker-ms",
        type=int,
        default=None,
        help="Optional fallback waker_ms label if STREAM_START was missed",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    run_logger(
        port=args.port,
        baud=args.baud,
        out_csv=args.out_csv,
        max_samples=args.max_samples,
        max_seconds=args.max_seconds,
        waker_ms_fallback=args.waker_ms,
    )
