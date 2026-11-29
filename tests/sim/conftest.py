"""Puts tests/sim/ and sim/ on the import path so each test file runs alone."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'sim'))
