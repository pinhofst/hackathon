"""Caster-friction sweep on the SIMULATED station: one stroke per setting, results as JSON lines.

Each row restarts the station and simulator with new WHEELS_* settings (restart_sim.sh),
runs one stroke through RUA and records ground-truth cart travel, joint efforts and trips.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).parent
CLIENT = ["uv", "run", "-q", "--no-project", "--python", "3.12",
          "--with", "hebbian-rua==0.1.8", "python", str(HERE / "run_stroke.py")]

# (label, frictionloss N, damping N s/m, mass kg, simulated bar mm, believed bar mm, stroke mm)
ROWS = [
    ("free air (no bar)", 5, 10, 10, 600, 250, 120),
    ("pull", 2, 10, 10, 250, 250, 120),
    ("pull", 5, 10, 10, 250, 250, 120),
    ("pull", 8, 10, 10, 250, 250, 120),
    ("pull", 10, 10, 10, 250, 250, 120),
    ("pull", 12, 10, 10, 250, 250, 120),
    ("pull", 15, 10, 10, 250, 250, 120),
    ("pull", 20, 10, 10, 250, 250, 120),
    ("pull", 25, 10, 10, 250, 250, 120),
    ("pull", 30, 10, 10, 250, 250, 120),
    ("pull, no damping", 10, 0, 10, 250, 250, 120),
    ("pull, heavy damping", 10, 60, 10, 250, 250, 120),
    ("pull, 20 kg", 10, 10, 20, 250, 250, 120),
    # Push back after a 60 mm pull, so the bar sits inside the push window (the result is the push).
    ("push (after 60 mm pull)", 5, 10, 10, 250, 250, (60, -100)),
    ("push (after 60 mm pull)", 10, 10, 10, 250, 250, (60, -100)),
    ("push (after 60 mm pull)", 15, 10, 10, 250, 250, (60, -100)),
    ("push (after 60 mm pull)", 20, 10, 10, 250, 250, (60, -100)),
]


def main(out: Path, only: str = "") -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("a") as log:
        for label, friction, damping, mass, bar, believed, stroke in ROWS:
            if only not in label:
                continue
            strokes = [str(value) for value in (stroke if isinstance(stroke, tuple) else (stroke,))]
            environment = dict(os.environ, WHEELS_FRICTIONLOSS=str(friction), WHEELS_DAMPING=str(damping),
                               WHEELS_MASS=str(mass), WHEELS_BAR_DISTANCE=str(bar / 1000))
            subprocess.run([str(HERE / "restart_sim.sh")], env=environment, check=True,
                           stdout=subprocess.DEVNULL)
            done = subprocess.run([*CLIENT, "--bar-mm", str(believed), "--", *strokes],
                                  capture_output=True, text=True, cwd=HERE)
            lines = [line for line in done.stdout.splitlines() if line.startswith("{")]
            row = {"label": label, "frictionloss_N": friction, "damping": damping, "mass_kg": mass,
                   "result": json.loads(lines[-1]) if lines else {"error": done.stderr[-400:]}}
            log.write(json.dumps(row) + "\n")
            log.flush()
            print(json.dumps(row), flush=True)


if __name__ == "__main__":
    # Usage: python sweep.py [results.jsonl] [label filter]
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "results" / "sweep.jsonl",
         sys.argv[2] if len(sys.argv) > 2 else "")
