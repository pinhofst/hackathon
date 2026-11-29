"""Print results/sweep.jsonl as a Markdown table."""

import json
import sys
from pathlib import Path

path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "results" / "sweep.jsonl"
print("| stroke | frictionloss (N) | damping (N s/m) | cart (kg) | commanded (mm) | cart travel (mm) "
      "| joint odometry (mm) | peak effort (% rated) | peak lag (rad) | RUA trip |")
print("|---|---|---|---|---|---|---|---|---|---|")
for line in path.read_text().splitlines():
    row = json.loads(line)
    result = row["result"]
    efforts = result.get("peak_efforts_percent") or {}
    joint = max(efforts, key=efforts.get) if efforts else None
    peak = f"{efforts[joint]:.0f} ({joint})" if joint else "-"
    # The contact check (peak wrist_flex load of at least 12 %) gates the odometry.
    felt = efforts.get("wrist_flex", 0.0) >= 12.0
    odometry = result.get("odometry_mm", "-") if felt else "0 (no contact felt)"
    trip = "TRIP: " + (result.get("detail") or "")[:70] if result.get("tripped") else "no"
    print(f"| {row['label']} | {row['frictionloss_N']} | {row['damping']} | {row['mass_kg']} "
          f"| {result.get('requested_mm', '-')} | {result.get('true_travel_mm', '-')} "
          f"| {odometry} | {peak} | {result.get('peak_lag_radians', '-')} | {trip} |")
