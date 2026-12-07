#!/usr/bin/env python3
"""Download curated NVIDIA SimReady Assets (OpenUSD) and MuJoCo Menagerie UR5e meshes."""

import subprocess
import sys
from pathlib import Path

REPO_DIR = Path(__file__).resolve().parent.parent
RAW_DIR = REPO_DIR / "raw_usd"
SIMREADY_DIR = RAW_DIR / "simready"
UR5E_DIR = RAW_DIR / "ur5e"

SIMREADY_ASSETS = [
    "warehouse_packingTable_heavyDuty_c02",
    "conveyor_belt_a02",
    "warehouse_klt_small_a01",
    "warehouse_crate_blue_a08",
    "warehouse_pallet_a01",
    "wire_machineGuard_a01",
    "barrier_fence_metal_a02",
]


def fetch_simready() -> None:
    SIMREADY_DIR.mkdir(parents=True, exist_ok=True)
    cmd = [
        "hf",
        "download",
        "nvidia/simready-assets",
        "--type",
        "dataset",
        "--local-dir",
        str(SIMREADY_DIR),
        "--exclude",
        "**/source_assets/**",
        "--exclude",
        "**/.thumbs/**",
    ]
    for asset in SIMREADY_ASSETS:
        cmd.extend(["--include", f"{asset}/**/*"])
    print("Downloading 7 curated NVIDIA SimReady assets (excluding source_assets & .thumbs)...")
    subprocess.run(cmd, check=True)


def fetch_ur5e() -> None:
    if (UR5E_DIR / "universal_robots_ur5e" / "ur5e.xml").exists():
        print("UR5e meshes already present in", UR5E_DIR)
        return
    UR5E_DIR.mkdir(parents=True, exist_ok=True)
    print("Sparse-cloning universal_robots_ur5e from google-deepmind/mujoco_menagerie...")
    subprocess.run(
        [
            "git",
            "clone",
            "--depth",
            "1",
            "--filter=blob:none",
            "--sparse",
            "https://github.com/google-deepmind/mujoco_menagerie.git",
            str(UR5E_DIR),
        ],
        check=True,
    )
    subprocess.run(
        ["git", "-C", str(UR5E_DIR), "sparse-checkout", "set", "universal_robots_ur5e"],
        check=True,
    )


def main() -> int:
    fetch_simready()
    fetch_ur5e()
    print("\nAll source assets fetched cleanly into:", RAW_DIR)
    return 0


if __name__ == "__main__":
    sys.exit(main())
