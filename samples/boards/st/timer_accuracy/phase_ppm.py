import csv
import statistics


def summarize_ppm(csv_path: str = "wba55cg_phases.csv"):
    last_per_phase: dict[int, dict] = {}
    all_by_lock: dict[int, list[float]] = {1: [], 0: []}

    with open(csv_path, "r", newline="") as f:
        for r in csv.DictReader(f):
            p = int(r["phase"])
            locked = int(r["locked"])
            ppm = float(r["phase_ppm"])
            pc_s = float(r["pc_phase_s"])

            all_by_lock.setdefault(locked, []).append(ppm)
            last_per_phase[p] = {
                "phase": p,
                "locked": locked,
                "pc_phase_s": pc_s,
                "phase_ppm": ppm,
            }

    print("=== Per-Phase Final PPM ===")
    for p in sorted(last_per_phase):
        row = last_per_phase[p]
        print(
            f"  Phase {row['phase']:2d} (LOCKED={row['locked']}): "
            f"t={row['pc_phase_s']:6.1f}s | final_ppm={row['phase_ppm']:+8.2f}"
        )

    print("\n=== Phase-End PPM Summary (Recommended) ===")
    for locked_val in (1, 0):
        vals = [
            d["phase_ppm"]
            for d in last_per_phase.values()
            if d["locked"] == locked_val
        ]
        if not vals:
            print(f"LOCKED={locked_val}: no entries")
            continue
        mean_v = statistics.mean(vals)
        med_v = statistics.median(vals)
        stdev_v = statistics.stdev(vals) if len(vals) > 1 else 0.0
        print(
            f"LOCKED={locked_val} (phases={len(vals)}): "
            f"mean={mean_v:+7.2f} ppm | median={med_v:+7.2f} ppm | stdev={stdev_v:6.2f} ppm"
        )

    print("\n=== All-Rows PPM Summary (Every Wakeup Row) ===")
    for locked_val in (1, 0):
        vals = all_by_lock.get(locked_val, [])
        if not vals:
            continue
        print(
            f"LOCKED={locked_val} (rows={len(vals)}): "
            f"mean={statistics.mean(vals):+7.2f} ppm | median={statistics.median(vals):+7.2f} ppm"
        )


if __name__ == "__main__":
    summarize_ppm()
