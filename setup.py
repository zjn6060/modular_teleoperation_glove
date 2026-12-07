"""Include model/calibration assets in installed wheels while keeping asset/ at root."""

from pathlib import Path

from setuptools import setup

asset_root = Path(__file__).parent / "asset"
groups = {}
for path in sorted(asset_root.rglob("*")):
    if path.is_file() and not any(part.startswith(".") for part in path.relative_to(asset_root).parts):
        destination = Path("share/teleglove/asset") / path.relative_to(asset_root).parent
        groups.setdefault(str(destination), []).append(str(path.relative_to(asset_root.parent)))

setup(data_files=sorted(groups.items()))
