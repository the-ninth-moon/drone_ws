"""Make the workspace tools package importable for direct pytest runs."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
