"""Run the standalone closed-loop vehicle-control experiment."""

import subprocess
import sys
from pathlib import Path


def main() -> None:
    project_root = Path(__file__).resolve().parent
    experiment = (
        project_root
        / "experiments"
        / "closed_loop_vehicle_control.py"
    )

    subprocess.run(
        [sys.executable, str(experiment)],
        check=True,
    )


if __name__ == "__main__":
    main()
