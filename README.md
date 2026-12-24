# UR5e industrial kitting cell — browser simulation

An interactive 3D demonstration of a civilian conveyor-to-tote sorting and kitting cell. It combines seven curated NVIDIA SimReady OpenUSD assets, articulated UR5e visual meshes, a modeled parallel gripper, and a local Three.js browser application.

**[Open the live demo](https://sergiudanstan.github.io/simready-robot-cell/)**

## Scope and limitations

This is an educational digital-twin visualization, not a physical robot controller, safety system, or commissioning tool. The sequence, motion, and fault scenarios are simulated; digital checks do not certify real hardware, safety performance, or compliance. No PLC, robot, or real motion commands are required to run the demo.

## Run locally

The vendored browser library and converted scene are already tracked. With Python installed:

```sh
python3 -m http.server 8798 --bind 127.0.0.1
```

Open [the local demo](http://127.0.0.1:8798/). macOS users can also use `Open demo.command`.

## Verify the simulation

With Node.js installed, run the dependency-free offline tests:

```sh
npm test
```

The existing checks cover the tracked scene, simulated geometry and motion, and five scenario outcomes. The optional browser visual audit (`tests/visual_audit.py`) requires Python Playwright and local Chrome.

| Path | Contents |
| --- | --- |
| `index.html`, `css/`, `js/` | Browser demo and simulation |
| `assets/` | Converted scene and layout |
| `vendor/three/` | Bundled Three.js runtime |
| `tests/` | Offline simulation checks and visual audit |
| `tools/` | Optional asset acquisition and scene conversion |

## Simulated scenarios

- Nominal kitting and sorting
- Light-curtain event
- Gripper pick fault
- Tote-full event and simulated operator swap
- Emergency-stop event

These names describe demo scenarios only; they are not claims of hardware safety behavior.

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

## Optional asset regeneration

The tracked scene is sufficient for the demo. These commands fetch external assets; they are not required for offline tests. Review the upstream terms first, including any asset-specific restrictions. The conversion tool excludes raw source assets.

```bash
python3.12 -m venv .venv
.venv/bin/pip install usd-core trimesh Pillow numpy scipy
.venv/bin/python tools/fetch_assets.py
.venv/bin/python tools/build_cell.py
npm test
```

## Credits and Licenses

- 3D Industrial Factory Assets: © NVIDIA Corporation, [`nvidia/simready-assets`](https://huggingface.co/datasets/nvidia/simready-assets), licensed under [CC-BY-4.0](https://creativecommons.org/licenses/by/4.0/).
- UR5e visual meshes: Google DeepMind [`mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie) / Universal Robots, under the upstream [UR5e-specific license](https://github.com/google-deepmind/mujoco_menagerie/blob/main/universal_robots_ur5e/LICENSE) ([retained notice](licenses/UR5e-BSD.txt)) and [upstream repository license inventory](https://github.com/google-deepmind/mujoco_menagerie/blob/main/LICENSE).
- Three.js r160: MIT, copyright © 2010–2023 Three.js authors; see [upstream license](licenses/Three.js-r160.txt).
- NVIDIA source assets were converted into a composed glTF/GLB scene, with layout/material transformations. The original source-asset rights are not broadened by conversion or by this repository.
- Application & conversion pipeline code: MIT, as previously stated for this project's own code. This grant does not apply to third-party assets or vendor code beyond their own terms.
