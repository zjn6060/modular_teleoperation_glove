"""Checkout and asset paths, with an explicit override for deployment layouts."""

from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
_checkout_assets = ROOT / "asset"
_default_assets = (
    _checkout_assets
    if _checkout_assets.is_dir()
    else Path(sys.prefix) / "share" / "teleglove" / "asset"
)
ASSET_DIR = Path(os.environ.get("TELEGLOVE_ASSET_DIR", str(_default_assets))).expanduser().resolve()
