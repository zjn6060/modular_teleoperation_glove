#!/usr/bin/env python3
"""Run servo.calibration; reusable implementation lives in src/."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from servo.calibration import main


if __name__ == "__main__":
    main()
