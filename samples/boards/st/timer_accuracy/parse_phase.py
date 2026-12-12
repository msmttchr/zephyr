import argparse
import csv
import time
import serial

PROMPT_TOKEN = "CONFIG_WAIT"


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
    required = {"PHASE", "LOCKED", "N", "MS", "TICKS", "CYC32", "CYC64"}
    if not required.issubset(kv.keys()):
        return None

    try:
        sleep_wakes = int(kv["SLEEP_WAKES"]) if "SLEEP_WAKES" in kv else ""
        return {
            "phase": int(kv["PHASE"]),
            "locked": int(kv["LOCKED"]),
            "n": int(kv["N"]),
            "ms": int(kv["MS"]),
            "ticks": int(kv["TICKS"]),
            "cyc32": int(kv["CYC32"]),
            "cyc64": int(kv["CYC64"]),
            "sleep_wakes": sleep_wakes,
        }
    except ValueError:
        return None


def flush_uart(ser: serial.Serial, settle_s: float = 0.05) -> None:
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    time.sleep(settle_s)
    ser.reset_input_buffer()


def wait_for_prompt(
    ser: serial.Serial,
    prompt_token: str = PROMPT_TOKEN,
    max_seconds: float | None = None,
) -> bool:
    t0 = time.monotonic()
    while True:
        if max_seconds is not None and (time.monotonic() - t0) >= max_seconds:
            return False

        raw = ser.readline().decode("utf-8", errors="replace").strip()
        if not raw:
            continue

        print(f"[PROMPT WAIT] {raw}")
        if prompt_token in raw:
            return True


def build_set_commands(
    sleep_ms: int | None = None,
    waker_ms: int | None = None,
    phase_samples: int | None = None,
    max_phases: int | None = None,
    extra_commands: list[str] | None = None,
) -> list[str]:
    cmds: list[str] = []
    if sleep_ms is not None:
        cmds.append(f"set sleep_ms {sleep_ms}")
    if waker_ms is not None:
        cmds.append(f"set waker_ms {waker_ms}")
    if phase_samples is not None:
        cmds.append(f"set phase_samples {phase_samples}")
    if max_phases is not None:
        cmds.append(f"set max_phases {max_phases}")
    if extra_commands:
        cmds.extend(extra_commands)
    return cmds


def send_line_paced(ser: serial.Serial, line: str, char_delay_s: float = 0.003) -> None:
    for ch in line.encode("utf-8"):
        ser.write(bytes([ch]))
        ser.flush()
        if char_delay_s > 0:
            time.sleep(char_delay_s)
    ser.write(b"\n")
    ser.flush()


def send_esc_cfg_and_run(
    ser: serial.Serial,
    set_commands: list[str],
    step_delay_s: float = 0.25,
    ack_timeout_s: float = 3.0,
) -> None:
    time.sleep(0.1)
    ser.reset_input_buffer()

    ser.write(b"\x1b")
    ser.flush()
    print("[CFG MODE] Sent ESC (0x1b)")

    deadline = time.monotonic() + ack_timeout_s
    while time.monotonic() < deadline:
        raw = ser.readline().decode("utf-8", errors="replace").strip()
        if not raw:
            continue
        print(f"[CFG] {raw}")
        if "CFG_CURRENT" in raw:
            break

    for cmd in set_commands:
        cleaned = cmd.strip()
        if not cleaned:
            continue
        send_line_paced(ser, cleaned, char_delay_s=0.003)
        print(f"[CFG CMD] {cleaned}")

        acked = False
        cmd_deadline = time.monotonic() + ack_timeout_s
        while time.monotonic() < cmd_deadline:
            raw = ser.readline().decode("utf-8", errors="replace").strip()
            if not raw:
                continue
            print(f"[CFG] {raw}")
            if raw.startswith("CFG_UPDATED") or raw.startswith("CFG_ERR"):
                acked = True
                break

        if not acked:
            print(f"[CFG WARN] No CFG_UPDATED/CFG_ERR seen for '{cleaned}' before timeout")

        time.sleep(step_delay_s)

    send_line_paced(ser, "run", char_delay_s=0.003)
    print("[CFG CMD] run")

def run_logger(
    port: str,
    baud: int,
    out_csv: str,
    max_seconds: float | None = None,
    wait_for_prompt_flag: bool = True,
    prompt_token: str = PROMPT_TOKEN,
    trigger_byte: bytes = b"\n",
    use_esc_cfg: bool = False,
    sleep_ms: int | None = None,
    waker_ms: int | None = None,
    phase_samples: int | None = None,
    max_phases: int | None = None,
    set_commands: list[str] | None = None,
):
    phases = {}
    current_waker_ms = str(waker_ms) if waker_ms is not None else ""
    all_set_cmds = build_set_commands(
        sleep_ms=sleep_ms,
        waker_ms=waker_ms,
        phase_samples=phase_samples,
        max_phases=max_phases,
        extra_commands=set_commands,
    )

    with serial.Serial(port, baud, timeout=2.0) as ser, open(
        out_csv, "w", newline=""
    ) as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "phase",
                "locked",
                "n",
                "pc_phase_s",
                "zeph_phase_s",
                "diff_s",
                "phase_ppm",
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

        start_wall = None

        try:
            if wait_for_prompt_flag:
                print(f"Waiting for '{prompt_token}' prompt...")
                ok = wait_for_prompt(
                    ser,
                    prompt_token=prompt_token,
                    max_seconds=max_seconds,
                )
                if not ok:
                    print("\nTimed out waiting for prompt before max_seconds limit.")
                    return

                if use_esc_cfg:
                    send_esc_cfg_and_run(ser, all_set_cmds)
                else:
                    ser.write(trigger_byte)
                    ser.flush()
                    print(f"[KEY SENT] Triggered on '{prompt_token}' ({trigger_byte!r})")

                start_wall = time.monotonic()

            while True:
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

                if start_wall is None:
                    start_wall = time.monotonic()

                if max_seconds is not None and (time.monotonic() - start_wall) >= max_seconds:
                    print("\nReached max_seconds limit.")
                    break

                if raw.startswith("PHASE_START "):
                    kv = parse_kv_tokens(raw)
                    if "WAKER_MS" in kv:
                        current_waker_ms = kv["WAKER_MS"]
                    print(f"[EVENT] {raw}")
                    continue

                if raw.startswith("CFG_") or raw.startswith("START_ACK") or raw.startswith("=== CFG MODE"):
                    print(f"[CFG] {raw}")
                    continue

                if prompt_token in raw:
                    # Re-send start/config once if a prompt line slipped through before starting
                    if use_esc_cfg:
                        send_esc_cfg_and_run(ser, all_set_cmds)
                    else:
                        ser.write(trigger_byte)
                        ser.flush()
                    continue

                sample = parse_wake_line(raw)
                if sample is None:
                    continue

                now_pc = time.monotonic()
                p = sample["phase"]

                if p not in phases:
                    phases[p] = {
                        "pc_t0": now_pc,
                        "zeph_t0_ms": sample["ms"],
                        "locked": sample["locked"],
                        "latest": {
                            "pc_phase_s": 0.0,
                            "zeph_phase_s": 0.0,
                            "diff_s": 0.0,
                            "phase_ppm": 0.0,
                            "samples": 1,
                        },
                    }
                    print(
                        f"--- Phase {p} (LOCKED={sample['locked']}) baseline captured ---"
                    )
                    continue

                st = phases[p]
                pc_phase_s = now_pc - st["pc_t0"]
                zeph_phase_s = (sample["ms"] - st["zeph_t0_ms"]) / 1000.0
                diff_s = zeph_phase_s - pc_phase_s
                phase_ppm = (diff_s / pc_phase_s) * 1e6 if pc_phase_s > 0 else 0.0

                st["latest"] = {
                    "pc_phase_s": pc_phase_s,
                    "zeph_phase_s": zeph_phase_s,
                    "diff_s": diff_s,
                    "phase_ppm": phase_ppm,
                    "samples": st["latest"]["samples"] + 1,
                }

                writer.writerow(
                    [
                        p,
                        sample["locked"],
                        sample["n"],
                        f"{pc_phase_s:.6f}",
                        f"{zeph_phase_s:.6f}",
                        f"{diff_s:.6f}",
                        f"{phase_ppm:.2f}",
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
                    f"P{p}(L={sample['locked']}) #{sample['n']:4d} | "
                    f"t={pc_phase_s:6.1f}s | diff={diff_s:+7.4f}s | "
                    f"ppm={phase_ppm:+7.2f}{wakes_str}"
                )

        except KeyboardInterrupt:
            print("\nStopped by user.")

    print_phase_summary(phases)
    print(f"Saved per-phase log to {out_csv}")


def print_phase_summary(phases: dict):
    if not phases:
        print("No phase data captured.")
        return

    print("\n=== Per-Phase Summary ===")
    for p in sorted(phases.keys()):
        st = phases[p]
        lat = st["latest"]
        print(
            f"Phase {p} (LOCKED={st['locked']}): "
            f"duration={lat['pc_phase_s']:.1f}s, "
            f"diff={lat['diff_s']:+.4f}s, "
            f"ppm={lat['phase_ppm']:+.2f} ppm"
        )

    locked_phases = [
        phases[p]["latest"]["phase_ppm"]
        for p in sorted(phases)
        if phases[p]["locked"] == 1 and phases[p]["latest"]["pc_phase_s"] > 0
    ]
    unlocked_phases = [
        phases[p]["latest"]["phase_ppm"]
        for p in sorted(phases)
        if phases[p]["locked"] == 0 and phases[p]["latest"]["pc_phase_s"] > 0
    ]
    if locked_phases and unlocked_phases:
        delta = unlocked_phases[0] - locked_phases[0]
        print(f"Delta PPM (LOCKED=0 minus LOCKED=1): {delta:+.2f} ppm")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Capture Zephyr timer accuracy phases to CSV.")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out", dest="out_csv", default="wba55cg_phases.csv")
    parser.add_argument("--max-seconds", type=float, default=None)
    parser.add_argument("--no-prompt", action="store_true", help="Do not wait for CONFIG_WAIT")
    parser.add_argument("--esc", action="store_true", help="Send ESC, set commands, and run")
    parser.add_argument("--sleep-ms", type=int, default=None)
    parser.add_argument("--waker-ms", type=int, default=None)
    parser.add_argument("--phase-samples", type=int, default=None)
    parser.add_argument("--max-phases", type=int, default=None)
    parser.add_argument(
        "--set",
        dest="set_commands",
        action="append",
        default=None,
        help="Additional 'set <param> <val>' command (repeatable)",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    run_logger(
        port=args.port,
        baud=args.baud,
        out_csv=args.out_csv,
        max_seconds=args.max_seconds,
        wait_for_prompt_flag=not args.no_prompt,
        use_esc_cfg=args.esc,
        sleep_ms=args.sleep_ms,
        waker_ms=args.waker_ms,
        phase_samples=args.phase_samples,
        max_phases=args.max_phases,
        set_commands=args.set_commands,
    )
