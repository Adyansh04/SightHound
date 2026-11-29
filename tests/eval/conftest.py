"""Puts tests/eval/ on the import path so each test file runs alone."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
