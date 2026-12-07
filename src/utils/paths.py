"""Repository asset locations, independent of the current working directory."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASSET_DIR = ROOT / "asset"
