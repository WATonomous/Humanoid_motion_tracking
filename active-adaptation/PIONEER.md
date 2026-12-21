# Pioneer

Pioneer (WATonomous humanoid, 27 DoF) motion tracking with MimicLite, mjlab backend.
Details: `projects/mimic-lite/docs/pioneer.md`.

## Setup

```bash
uv sync --project venv/mjlab
uv --project venv/mjlab run aa-discover-projects && uv --project venv/mjlab run aa-project enable mimic_lite
# data + meshes (not in git): private HF dataset, ask JasonLiang123 for access, then `hf auth login`
hf download JasonLiang123/pioneer-mimiclite-data --repo-type dataset --local-dir pioneer
bash pioneer/pack_data.sh unpack
```

`pioneer_data.tar.zst` (14 GB, https://huggingface.co/datasets/JasonLiang123/pioneer-mimiclite-data) holds `pioneer/data/` (9 datasets, 131k motions, ~281 h)
and `pioneer/model/meshes/`. To make a new archive: `bash pioneer/pack_data.sh`, then `hf upload JasonLiang123/pioneer-mimiclite-data pioneer/pioneer_data.tar.zst pioneer_data.tar.zst --repo-type dataset` (and the .sha256). SEED is BONES-SEED-derived: keep the repo private.

## Tools (`pioneer/`)

| Tool | Does | In | Out | Why |
|---|---|---|---|---|
| `make_gmr_input.py` | adds a free joint on `base_link` | team URDF (`WATonomous/humanoid` `assets/pioneer_whole_body_humanoid/*.urdf`) | floating-base xml | the URDF is fixed-base |
| `build_pioneer_model.py` | 27 DoF (fist welded, neck locked), light visual meshes, G1-style collision capsules with gaps at the joints | that xml | `pioneer.xml`, `pioneer_kin.xml`, `meshes_lowpoly/` | a model that simulates fast and doesn't self-collide at rest |
| `pioneer_shift_root.py` | moves the `base_link` origin from the soles up to the hip centre (+0.847917 m) | `pioneer.xml` | `pioneer_pelvis.xml` | root at the pelvis, like G1; nothing physical changes |
| `set_leg_limits.py` | sets leg torque ranges to the CubeMars motors | `pioneer_pelvis.xml` | `model/pioneer_pelvis.xml` | keeps the model in step with the motors (the sim's limits live in `pioneer.py`) |
| `g1_to_pioneer.py` | retargets motions G1 -> Pioneer (G1 FK, then GMR IK) | a G1 any4hdmi dataset | a Pioneer any4hdmi dataset | MimicLite's motions are G1's |
| `prepare_pioneer_data.sh` | downloads MimicLite's G1 datasets and runs `g1_to_pioneer.py` on each (run in an any4hdmi checkout) | HF `elijahgalahad/any4hdmi-g1-*` + local SEED conversion | the 9 datasets in `pioneer/data/` | rebuilds the training data |
| `pack_data.sh` | packs / unpacks the files git doesn't hold | `pioneer/data/`, `pioneer/model/meshes/` | `pioneer/pioneer_data.tar.zst` | share them via Hugging Face |
| `view_motion.py` | plays a trained policy on a motion in the viser web viewer; with no argument it shows a menu of `pioneer/data` | a Pioneer any4hdmi `.npz` motion (`qpos`, frames x 34), a search word, or nothing + a checkpoint (default: newest `outputs/pioneer_v1_1_*` finetune) | a browser page (URL printed) | see how a policy tracks a specific motion |

Model chain: URDF -> `make_gmr_input.py` -> `build_pioneer_model.py` -> `pioneer_shift_root.py <in> <out> 0.847917`
-> `set_leg_limits.py` -> `pioneer/model/pioneer_pelvis.xml`.

## MimicLite files (`projects/mimic-lite/`)

| File | Does |
|---|---|
| `mimic_lite/assets/pioneer.py` | registers asset `mlite-pioneer`: model path, start pose, motors |
| `cfg/task/robot/pioneer.yaml` | task `PioneerTrackBase`: G1 -> Pioneer body mapping, action scaling, randomization |
| `cfg/task/motion/pioneer/mixture_no_one_leg.yaml` | the training mix (MimicLite's G1 weights); needs ~125 GB RAM |
| `cfg/task/motion/pioneer/mixture_pc.yaml` | same with 10k SEED clips, fits 62 GB |
| `cfg/task/motion/pioneer/lafan.yaml` | LAFAN only, for smoke tests |

## Train

Server (MimicLite v1.1 recipe), from this folder:

```bash
uv run --project venv/mjlab projects/mimic-lite/scripts/train_sequential.py \
  task=tracking-base task/robot=pioneer task/motion=pioneer/mixture_no_one_leg backend=mjlab \
  algo/ppo_roa/module=large task.num_envs=32768 stages=v1_1 nproc_per_node=2 seed=0 wandb.mode=online
```

Smoke test: `projects/mimic-lite/scripts/train.py task=tracking-base task/robot=pioneer task/motion=pioneer/lafan
backend=mjlab task.num_envs=64 total_iters=3 wandb.mode=disabled`.

The first run builds an FK cache in `.cache/motion/` (about 15 GB for SEED, heavy on a hard drive): on a desktop
machine set `ANY4HDMI_CACHE_BUILD_WRITE_BUFFER_BYTES=1073741824` and run under `nice`.

## View a policy on a motion

```bash
uv --project venv/mjlab run python pioneer/view_motion.py                   # menu: pick a folder of pioneer/data, then a motion
uv --project venv/mjlab run python pioneer/view_motion.py sprint            # search pioneer/data by name
uv --project venv/mjlab run python pioneer/view_motion.py path/to/clip.npz  # any Pioneer motion file
```

Ctrl+C closes the viewer and goes back to the menu. The frame rate comes from the clip's dataset `manifest.json`.
Drift resets (the torso 0.4 m off the motion's path) are off; `--drift-reset` puts them back. Options: `--checkpoint`,
`--fps`, plus any `key=value` Hydra override. G1 motions need `g1_to_pioneer.py` first.

## Trained policy

The final policy of the PC run `outputs/pioneer_v1_1_1219_0143` (MimicLite v1.1, `mixture_pc`, 4096 envs) is in the
Hugging Face dataset, with its `cfg.yaml`:

```bash
hf download JasonLiang123/pioneer-mimiclite-data --repo-type dataset --include "checkpoints/*" --local-dir pioneer
uv --project venv/mjlab run python pioneer/view_motion.py --checkpoint pioneer/checkpoints/pioneer_v1_1_1219_0143/checkpoint_2000.pt
```
