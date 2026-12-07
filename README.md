# UR5e Industrial Kitting Cell — NVIDIA SimReady Assets

Interactive browser 3D industrial robot cell built from **7 curated OpenUSD assets** in [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) (CC-BY-4.0) paired with an articulated **Universal Robots UR5e + 2-finger parallel gripper** from Google DeepMind's [`mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie).

**Live Demo:** https://sergiudanstan.github.io/simready-robot-cell/

Locally: double-click `Open demo.command` (macOS), or run `python3 -m http.server 8798 --bind 127.0.0.1` and open http://127.0.0.1:8798/. Tests: `npm test`.

## Industrial Runs

1. **Nominal Kitting & Sorting (6 parts)** — 6 mixed workpieces travel down the 90° curved industrial roller conveyor (`conveyor_belt_a02`) to the optical pick stop (`I0.0 PHOTO_EYE`); the UR5e kits 4 blue Type-A machined blocks into the 2×2 **VDA-KLT tote** (`warehouse_klt_small_a01`) and diverts 2 orange Type-B bushings into the **blue crate** (`warehouse_crate_blue_a08`).
2. **Safety Light-Curtain Breach** — operator enters the front guarded zone mid-transit; `I0.3 SAFETY_OK` drops, executing a Cat-1 hold with amber stack light.
3. **Gripper Pick Fault (Part Slip)** — on part 2, `I0.2 GRIP_OK` fails to confirm within 600 ms; robot retracts to safe home and latches red fault alarm.
4. **KLT Bin Full — Operator Swap** — fills all 4 KLT slots with Type-A blocks and pauses in `S9_HOLD` with amber stack light awaiting operator bin swap.
5. **E-Stop (`-SF1`) Mid-Cycle** — emergency stop pressed mid-transfer; all drive outputs de-energize immediately and red stack light latches.

## NVIDIA SimReady Assets Used

| Role | Asset ID | License | Source |
| :--- | :--- | :--- | :--- |
| Heavy-Duty Packing Table | `warehouse_packingTable_heavyDuty_c02` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| 90° Curved Roller Conveyor | `conveyor_belt_a02` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| VDA-KLT Small Parts Tote | `warehouse_klt_small_a01` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| Blue Industrial Parts Crate | `warehouse_crate_blue_a08` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| Euro Staging Pallet | `warehouse_pallet_a01` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| Wire-Mesh Machine Guard (×5) | `wire_machineGuard_a01` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| Metal Safety Barrier Fence | `barrier_fence_metal_a02` | CC-BY-4.0 | [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets) |
| Universal Robots UR5e | `universal_robots_ur5e` | Apache-2.0 / BSD-3-Clause | [`mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie) |

## Rebuilding `assets/cell.glb` from OpenUSD

```bash
python3.12 -m venv .venv
.venv/bin/pip install usd-core trimesh Pillow numpy scipy
.venv/bin/python tools/fetch_assets.py
.venv/bin/python tools/build_cell.py
npm test
```

## Credits and Licenses

- 3D Industrial Factory Assets: © NVIDIA Corporation, [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets), licensed under [CC-BY-4.0](https://creativecommons.org/licenses/by/4.0/).
- UR5e Visual Meshes: Google DeepMind [`mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie) / Universal Robots.
- Application & conversion pipeline code: MIT.
