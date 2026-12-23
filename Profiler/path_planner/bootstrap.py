"""Makes the Profiler-level modules (`settings`, `motionProfiler`, `hairpin`) importable."""

import sys
from pathlib import Path

PROFILER_DIR = Path(__file__).resolve().parent.parent

if str(PROFILER_DIR) not in sys.path:
    sys.path.insert(0, str(PROFILER_DIR))
