# Pioneer in active-adaptation / MimicLite

How the WATonomous Pioneer humanoid (27 DoF: fingers welded in a fist, neck locked) is set up for motion-tracking
training with active-adaptation + MimicLite on the mjlab backend. Last updated 2026-12-18.

## Layout

```
~/Humanoid_motion_tracking/                 (WATonomous/Humanoid_motion_tracking; everything below is untracked there)
├── active-adaptation/                      clone of Agent-3154/active-adaptation (own uv env: venv/mjlab)
│   ├── projects/mimic-lite/                clone of EGalahad/mimic-lite + the Pioneer files listed below
│   └── records/                            training logs
├── pioneer_model/                          WATonomous/humanoid @ c9771911, sparse: assets/pioneer_* (URDF reference)
├── pioneer/pioneer/                 the MJCFs training uses
│   ├── pioneer_pelvis.xml                  <- training model (base origin at the hip centre)
│   ├── pioneer.xml                         same robot, base origin at the soles (older setup)
│   ├── make_gmr_input.py, build_pioneer_model.py   how pioneer.xml is built from the team URDF
│   └── meshes/
└── pioneer_data/
    ├── from_134/workspace/                 copied from the training server's container (see "Data")
    │   ├── any4hdmi/output/pioneer/        <- training datasets
    │   ├── any4hdmi/assets/pioneer/        server's pioneer.xml / pioneer_pelvis.xml (+ meshes)
    │   ├── kit/, pioneer_training_kit.zip  the server's Pioneer kit (configs + retarget scripts)
    │   ├── ckpt_finetune_2000.pt           final policy of server run 6f65036b
    │   └── active-adaptation/...           that run's logs and the container's mimic-lite Pioneer files
    ├── soles_config_backup/                the previous soles-origin pioneer.py / pioneer.yaml / motion default
    └── pioneer_lafan/, pkl_lafan/, ...     earlier local LAFAN retarget (soles origin, no longer used)
```

`~/active-adaptation` (the original checkout) was not changed by this setup; it still has the older soles-origin files.

## What upstream provides and what had to be added

Upstream active-adaptation and MimicLite have no Pioneer support. MimicLite supports G1, H2, A3 and RP1; a new robot needs
an asset file, a robot config and motion data in that robot's joint space. Nothing in the active-adaptation core was
changed. Added or changed, all inside `projects/mimic-lite/`:

| File | What it is |
|---|---|
| `mimic_lite/assets/pioneer.py` (new) | Registers asset `mlite-pioneer` (mjlab only): MJCF path, start pose, motors. |
| `mimic_lite/assets/__init__.py` (1 line) | Imports `pioneer` so the asset registers. |
| `cfg/task/robot/pioneer.yaml` (new) | Task `PioneerTrackBase`: which Pioneer bodies/joints play the G1 roles (pelvis -> `base_link`, torso_link -> `torso`, hip_yaw -> `[lr]_thigh`, knee -> `[lr]_shank_foot`, ankle_roll -> `[lr]_foot`, shoulder_yaw -> `[lr]_arm_link3`, elbow -> `[lr]_arm_link4`, wrist -> `[lr]_hand_H`), action scaling, domain randomization. |
| `cfg/task/motion/pioneer/mixture_no_one_leg.yaml` (new) | Pioneer copy of MimicLite's `g1/mixture.yaml` (same weights), minus `sonic_strict_one_leg` (that list is not public). For the training server. |
| `cfg/task/motion/pioneer/mixture_pc.yaml` (new) | Same, with SEED limited to 10,000 clips (`sonic/views/pc_subset_10k.txt`) so it fits a 62 GB PC. |
| `cfg/task/motion/pioneer/lafan.yaml` (new) | LAFAN only, for smoke tests. |
| `cfg/task/motion/pioneer/default.yaml` (new) | Points to `mixture_no_one_leg`. |
| `docs/pioneer.md` (new) | This file. |

Outside mimic-lite: `venv/mjlab/{pyproject.toml,uv.lock,.python-version}` carry the mjlab environment changes that were
already in the original checkout (Python 3.12, `active_adaptation[mjlab]`, `mimic-lite` as an editable source).

Origin of these files: the robot config and the motion configs are the server kit's (`pioneer_training_kit`), with
dataset paths changed to this PC. `pioneer.py` follows the kit's layout, with the motor table replaced (see "Motors").

## The MJCF

Chain of models:

1. **Team URDF**: `assets/pioneer_whole_body_humanoid/pioneer_whole_body_humanoid.urdf` in WATonomous/humanoid (69 joints:
   head, neck, waist, arms, hands with every finger joint, legs). Checked out at `pioneer_model/` @ c9771911.
2. **`pioneer.xml`** (27 DoF), built in two steps; both scripts are in `pioneer/`:
   - `make_gmr_input.py`: adds a free joint `floating_base` on `base_link`, puts the URDF's boxes in group 3, adds a
     floor and a light. It's GMR_Wato's `make_pioneer_xml.py` without the knee flip: the whole-body URDF already has
     negative = flexed knees, so flipping again makes them bend backwards.
   - `build_pioneer_model.py`: keeps 27 joints (waist yaw, 7 per arm, 6 per leg); welds the fingers into a loose fist
     (flexion at 80 % of range, thumb 50-60 %) and the neck straight, keeping their bodies; decimates the visual meshes
     (2.8 M -> about 150k faces, group 2, no contact, no density); replaces the collision with G1-style primitives
     named `<body>_collision` (group 3): capsules on the middle 60 % of each thigh, shank, upper arm and forearm at
     65 % of the limb's median radius, a capsule along each hand, a vertical capsule for the torso, a side-to-side
     capsule across the hips, a sphere for the head and the exact sole box for each foot. Shoulder, elbow and hip
     connector links get none, so neighbouring links leave a gap at every joint instead of overlapping. Everything
     collides with everything except links at most two joints apart (8 excluded pairs) and pairs touching at rest
     (none). It also writes `pioneer_kin.xml`, a contact-free twin for any4hdmi's GPU forward kinematics.
   Verified 2026-12-18: run on the c9771911 URDF, the two steps reproduce the trained `pioneer.xml` exactly (axes,
   ranges, masses, inertias, collision sizes, 0.0 mm body difference at a random pose). The GMR xml currently in
   `GMR_Wato/humanoid_urdf/` is an older model (8.35 kg placeholder masses, different ranges) and does not reproduce it.
   Its `base_link` origin is at the soles.
3. **`pioneer_pelvis.xml`**: the server kit's `pioneer_shift_root.py` moves the `base_link` origin up 0.847917 m to the
   hip centre by shifting every child body, geom, site and inertial of `base_link` down by the same amount. Nothing
   physical changes. This matches G1, whose root is the pelvis, and is the origin the datasets use.
4. **This repo's `pioneer/model/pioneer_pelvis.xml`**: step 3 with the leg `actuatorfrcrange` set to the
   finalized leg motors (below); a comment at the top of the file says so.

Checks run:
- Against the c9771911 URDF: all 27 joints present with the same axes and ranges; the 14 tracked bodies match to 0.0 mm
  at a random pose; total mass 44.69 kg in both. The only upstream change since the policies were first trained is the
  leg motors (b25e63c7, Nov 30).
- `pioneer.xml` vs `pioneer_pelvis.xml`: total mass and every body's world centre of mass identical at a random pose;
  the only difference is the `base_link` frame itself, 0.847917 m higher.

## Motors

The kit's `pioneer.py` uses placeholder gains (its docstring says so: kp = 0.6 x effort, damping from a 10 Hz / zeta 2
rule). They were replaced with the team's values:

| Joints | Effort (Nm) | kp | kd | Source |
|---|---:|---:|---:|---|
| Hip_F, Knee | 222 | 200 | 5 | AKH70-48 |
| Hip_A, Hip_R | 120 | 150 | 5 | AK80-64 KV80 (Hip_R was 60 before b25e63c7) |
| Ankle_P, Ankle_R | 72 | 40 | 2 | AK60-39 V3.0 KV80 (was 60) |
| waist_yaw | 60 | 150 | 5 | estimate |
| shoulders | 53 | 40 | 2 | arm_params.py |
| upper_arm_yaw, elbow, forearm_roll | 22 | 40 | 2 | arm_params.py |
| wrists | 2 | 5 | 0.2 | estimate |

Effort and velocity come from the URDF (one motor per joint); kp/kd/armature (0.01) follow the team's Isaac Lab walking
config (`pioneer_humanoid/leg_only.py`). mjlab enforces effort only, not velocity. The MJCF `actuatorfrcrange` values are
disabled (`actuatorfrclimited="false"`), so `MOTORS` in `pioneer.py` is what the simulator applies.

Action scaling in `pioneer.yaml` follows G1's rule, 0.25 x effort / kp: Hip_F and Knee 0.28, Hip_A and Hip_R 0.2, ankles
0.45, waist 0.1, shoulders 0.33, upper arm / elbow / forearm 0.14, wrists 0.1. (The kit had 0.417 everywhere, which is
the same rule applied to its placeholder gains.)

Start pose (kit): base at 0.83 m, G1's crouch mapped to Pioneer: Hip_F 0.312, Knee -0.669, Ankle_P -0.363, elbows
-0.971, shoulder pitch and roll 0.2.

## Data

Training needs motions in Pioneer's joint space, in any4hdmi format. They are made from MimicLite's G1 any4hdmi
datasets (the `elijahgalahad/any4hdmi-g1-*` Hugging Face datasets, plus SEED converted locally from the BONES-SEED G1
CSVs with `any4hdmi-convert-sonic`) by robot-to-robot retargeting: G1 forward kinematics per frame, then GMR inverse
kinematics onto Pioneer (`g1_to_pioneer.py` in the kit; `~/any4hdmi/pioneer/g1_any4hdmi_to_pioneer.py` is an earlier
local version of the same idea). Scale is Pioneer's leg length over G1's; arms are matched by rotation only, because
Pioneer's arms are about 1.8x G1's.

The full set was already converted on the training server (`prepare_pioneer_data.sh`) and was copied here, read-only
from container `85708504e010` on 134.28.40.134, to `pioneer/data/` (active-adaptation root; shipped as `pioneer/pioneer_data.tar.zst`, see PIONEER.md):

| Dataset | Motions | Hours | Weight in the mixture |
|---|---:|---:|---:|
| sonic (SEED, LIMMT-filtered: 127,609 of 142,220 clips passed) | 127,609 | 259.4 | 0.3 |
| 100style | 3,573 | 18.6 | 0.2 |
| lafan | 40 | 2.45 | 0.2 |
| ground-motions | 43 | 0.49 | 0.05 |
| real-pico | 13 | 0.26 | 0.05 |
| amass-hard (train_dynamic view) | 15 | 0.03 | 0.025 |
| extreme-demo | 15 | 0.03 | 0.025 |
| extreme-motions | 5 | 0.01 | 0.025 |
| high-dynamic-sequences | 2 | 0.02 | 0.025 |

Each manifest points to `../../../assets/pioneer/pioneer_pelvis.xml`, which resolves inside `from_134/` because the
container's folder layout was kept. Kinematics did not change with the new motors, so these motions stay valid; no new
retargeting is needed unless the robot's kinematics change.

## Training

Recipe: MimicLite v1.1 (`train_sequential.py stages=v1_1`: train 4000 / adapt 1000 / finetune 2000 updates, PPO-ROA
`module=large`, 65,536 robots in total). Server (as run 6f65036b was launched, 2 GPUs):

```bash
uv run --project venv/mjlab projects/mimic-lite/scripts/train_sequential.py \
  task=tracking-base task/robot=pioneer task/motion=pioneer/mixture_no_one_leg backend=mjlab \
  algo/ppo_roa/module=large task.num_envs=32768 stages=v1_1 nproc_per_node=2 seed=0 wandb.mode=online
```

On the server, the dataset paths in `mixture_no_one_leg.yaml` must point to the server's copy
(`/workspace/any4hdmi/output/pioneer/...`) and `PIONEER_MJCF` to its `pioneer_pelvis.xml` with the new leg limits.

This PC (RTX 4090, 62 GB RAM, one 10 TB spinning hard drive): first training stage only, PC mixture, run as a
memory-capped low-priority scope:

```bash
cd ~/Humanoid_motion_tracking/active-adaptation
AA_PROFILE_PRINT=0 OMP_NUM_THREADS=4 \
systemd-run --user --scope -p MemoryHigh=20G -p MemoryMax=40G -p MemorySwapMax=0 -p IOWeight=10 nice -n 10 \
  uv --project venv/mjlab run --frozen python projects/mimic-lite/scripts/train.py \
  task=tracking-base task/robot=pioneer task/motion=pioneer/mixture_pc backend=mjlab \
  algo/ppo_roa/module=large +exp=ppo_roa/train '+task/patches=[teacher_future_t16,root_global_xyz]' \
  algo.train_every=32 task.num_envs=2048 total_iters=200 wandb.mode=disabled
```

Verified (2026-12-18): a 64-env LAFAN smoke test completed, and the PC-mixture run (4096 envs) loaded all nine datasets,
built the FK cache and trained to iteration 71 of 200 at about 1.45 s per iteration with no errors before it was stopped
because the desktop froze (next section).

### Running on this PC without freezing it

- **Full SEED does not fit**: `full_motion: true` loads every SEED clip into RAM; the full mixture needs a machine with
  about 125 GB. Use `mixture_pc` here and `mixture_no_one_leg` on the server.
- **The FK cache build is disk-bound, not RAM-bound.** It writes about 15 GB to `.cache/motion/qpos_online_v2/`
  through a 10 GB in-RAM write buffer. On this PC's hard drive that stalls the system on I/O, and systemd-oomd reacts
  to the resulting memory pressure by killing the largest desktop app (it killed VS Code on 2026-12-18; RAM use was only
  about 15 GB). The cache is built once per dataset + model and reused afterwards (each entry has a `ready.flag`); the
  `mixture_pc` and `lafan` caches are already built. For a rebuild set
  `ANY4HDMI_CACHE_BUILD_WRITE_BUFFER_BYTES=1073741824` and `ANY4HDMI_CACHE_BUILD_NUM_WORKERS=2`, and keep the
  `MemoryHigh` / `IOWeight` limits above.
- **The 4090 also drives the display**, so a full CUDA load makes the desktop stutter. Use fewer envs (2048) and keep
  long runs on the server.
- After a crash, remove stale locks before restarting:
  `rm -rf .cache/motion/qpos_online_v2/*.lock .cache/motion/qpos_online_v2/*.tmp-*`
- Retargeting on this PC: limit threads (`OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1`), a few workers,
  `nice -n 19`. With 30 workers and no thread limit it froze the PC.

## Open issues

- If the team's kinematics change: rebuild with `make_gmr_input.py` + `build_pioneer_model.py`, re-apply the pelvis
  shift (`pioneer_shift_root.py`, kit) and the leg limits, and retarget the datasets again.
- URDF masses are CAD estimates (no part weighed; battery, computer and wiring not included). The waist and wrist
  motors are estimates.
- The existing policies (`exports/PioneerTrackBase/*`, server run 6f65036b / `ckpt_finetune_2000.pt`) were trained with
  the old leg limits and the kit's placeholder gains; retrain for the current motors.
- Sim2real: the policy's base observations refer to `base_link`, now at the hip centre. The deploy code must report the
  base state at that point.
