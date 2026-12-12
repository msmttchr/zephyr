import csv
import statistics


def detect_metric_jumps(steps: list[dict], key: str, spike_factor: float, min_abs_jump: float):
    values = [s[key] for s in steps]
    med = statistics.median(values)
    abs_devs = [abs(v - med) for v in values]
    mad = statistics.median(abs_devs)
    sigma = (
        1.4826 * mad
        if mad > 0
        else (statistics.stdev(values) if len(values) > 1 else 0.0)
    )
    threshold = max(min_abs_jump, spike_factor * sigma)
    flagged = [s for s in steps if abs(s[key] - med) > threshold]
    return med, sigma, threshold, flagged


def analyze_step_jumps(csv_path: str, spike_factor: float = 5.0):
    rows = []
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(
                {
                    "phase": int(r["phase"]),
                    "locked": int(r["locked"]),
                    "n": int(r["n"]),
                    "pc_s": float(r["pc_phase_s"]),
                    "zeph_s": float(r["zeph_phase_s"]),
                    "diff_s": float(r["diff_s"]),
                    "ms": int(r["ms"]),
                    "ticks": int(r["ticks"]),
                    "cyc64": int(r["cyc64"]),
                }
            )

    if len(rows) < 2:
        print("Not enough rows to compute per-wakeup steps.")
        return

    steps = []
    for i in range(1, len(rows)):
        prev_r = rows[i - 1]
        curr_r = rows[i]

        # Stay inside the same phase so phase baseline resets are not treated as jumps
        if curr_r["phase"] != prev_r["phase"]:
            continue

        steps.append(
            {
                "phase": curr_r["phase"],
                "locked": curr_r["locked"],
                "n": curr_r["n"],
                "pc_step_s": curr_r["pc_s"] - prev_r["pc_s"],
                "zeph_step_s": curr_r["zeph_s"] - prev_r["zeph_s"],
                "step_err_s": (curr_r["zeph_s"] - prev_r["zeph_s"])
                - (curr_r["pc_s"] - prev_r["pc_s"]),
                "dms": curr_r["ms"] - prev_r["ms"],
                "dticks": curr_r["ticks"] - prev_r["ticks"],
                "dcyc64": curr_r["cyc64"] - prev_r["cyc64"],
            }
        )

    if not steps:
        print("No intra-phase consecutive wakeups found.")
        return

    for locked_val in (1, 0):
        subset = [s for s in steps if s["locked"] == locked_val]
        if not subset:
            continue

        print(f"\n================ LOCKED={locked_val} (n={len(subset)} steps) ================")

        # 1. End-to-end vs PC step error (in seconds; min jump 3 ms)
        err_med, err_sig, err_th, err_jumps = detect_metric_jumps(
            subset, "step_err_s", spike_factor, 0.003
        )
        print(
            f"[STEP_ERR] median={err_med*1000:+.3f} ms | MAD_sigma={err_sig*1000:.3f} ms | "
            f"thresh=±{err_th*1000:.2f} ms | jumps={len(err_jumps)}"
        )
        for s in err_jumps:
            print(
                f"  ERR_JUMP  phase={s['phase']} n={s['n']}: "
                f"step_err={s['step_err_s']*1000:+.3f} ms, dms={s['dms']} ms, "
                f"dticks={s['dticks']}, dcyc64={s['dcyc64']}"
            )

        # 2. Tick delta per wakeup (min jump 2 ticks to ignore single-tick quantization)
        tick_med, tick_sig, tick_th, tick_jumps = detect_metric_jumps(
            subset, "dticks", spike_factor, 2.0
        )
        print(
            f"[DTICKS]   median={tick_med:.1f} | MAD_sigma={tick_sig:.2f} | "
            f"thresh=±{tick_th:.1f} | jumps={len(tick_jumps)}"
        )
        for s in tick_jumps:
            print(
                f"  TICK_JUMP phase={s['phase']} n={s['n']}: "
                f"dticks={s['dticks']} (med {tick_med:.1f}), dms={s['dms']} ms, "
                f"dcyc64={s['dcyc64']}"
            )

        # 3. 64-bit accumulated cycle delta per wakeup (min jump 10000 cycles)
        cyc_med, cyc_sig, cyc_th, cyc_jumps = detect_metric_jumps(
            subset, "dcyc64", spike_factor, 10000.0
        )
        print(
            f"[DCYC64]   median={cyc_med:.0f} | MAD_sigma={cyc_sig:.0f} | "
            f"thresh=±{cyc_th:.0f} | jumps={len(cyc_jumps)}"
        )
        for s in cyc_jumps:
            print(
                f"  CYC_JUMP  phase={s['phase']} n={s['n']}: "
                f"dcyc64={s['dcyc64']} (med {cyc_med:.0f}), dticks={s['dticks']}, "
                f"dms={s['dms']} ms"
            )


if __name__ == "__main__":
    analyze_step_jumps("wba55cg_phases.csv")
