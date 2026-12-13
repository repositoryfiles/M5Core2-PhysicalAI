from pathlib import Path
import csv
from collections import defaultdict
from statistics import mean

groups = defaultdict(list)
for path in sorted((Path(__file__).resolve().parents[1] / "data").glob("session_*_summary.csv")):
    with path.open(encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            if row["mode"] != "RL TRAIN" and row["reason"] == "Time limit" and row["fallback"] == "0":
                groups[(row["mode"], int(row["rl_updates"]))].append(float(row["rms_after3s"]))
for (mode, updates), values in groups.items():
    print(f"{mode:8s} updates={updates:5d} n={len(values)} mean RMS={mean(values):.6f} deg")
