#!/usr/bin/env python3
"""Convert Unitree G1 any4hdmi motions into Pioneer any4hdmi motions.

Joint-space retargeting with automatic sign/offset resolution:

* Every mapped G1 joint is copied to its Pioneer counterpart. The sign is
  derived from the joint axes of both robots in a shared reference pose
  (both standing straight, arms hanging down), so no hand-tuned sign table.
* Zero-pose differences are handled with reference offsets (G1's elbow zero
  is bent 90 deg, Pioneer's is straight).
* The root is re-expressed for Pioneer: Pioneer's base frame faces -Y while
  G1's pelvis faces +X, and Pioneer's base origin sits at the floor while
  G1's sits at the pelvis. Root translation is scaled by the leg-length ratio.
* Each clip is shifted vertically so Pioneer's lowest point over the clip
  matches G1's lowest point over the clip (keeps feet on the ground).
* Joints are clipped to Pioneer's joint ranges. G1 joints without a Pioneer
  counterpart (waist roll/pitch) are dropped.

Usage (from the any4hdmi repo root):

    uv run python scripts/g1_to_pioneer.py \
        --src data/g1_test \
        --out-dir output/pioneer_test \
        --pioneer-mjcf assets/pioneer/pioneer.xml

``--src`` can be a dataset root (containing manifest.json), a single motion
.npz inside such a dataset, or an ``hf://`` dataset path.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path

import mujoco
import numpy as np

from any4hdmi.core.format import (
    MOTIONS_SUBDIR,
    find_dataset_root,
    load_manifest,
    load_motion,
    save_motion,
    write_manifest,
)
from any4hdmi.dataset.loading import resolve_input_paths
from any4hdmi.utils.mjcf import qpos_names_from_model

# ---------------------------------------------------------------------------
# Robot description
# ---------------------------------------------------------------------------

# Pioneer joint <- G1 joint. Pairing is by kinematic role and chain position;
# signs are computed automatically from the joint axes.
JOINT_MAP: dict[str, str] = {
    # legs
    "Hip_F_L": "left_hip_pitch_joint",
    "Hip_A_L": "left_hip_roll_joint",
    "Hip_R_L": "left_hip_yaw_joint",
    "Knee_L": "left_knee_joint",
    "Ankle_P_L": "left_ankle_pitch_joint",
    "Ankle_R_L": "left_ankle_roll_joint",
    "Hip_F_R": "right_hip_pitch_joint",
    "Hip_A_R": "right_hip_roll_joint",
    "Hip_R_R": "right_hip_yaw_joint",
    "Knee_R": "right_knee_joint",
    "Ankle_P_R": "right_ankle_pitch_joint",
    "Ankle_R_R": "right_ankle_roll_joint",
    # waist (Pioneer has yaw only)
    "waist_yaw": "waist_yaw_joint",
    # left arm
    "l_shoulder_pitch": "left_shoulder_pitch_joint",
    "l_shoulder_roll": "left_shoulder_roll_joint",
    "l_upper_arm_yaw": "left_shoulder_yaw_joint",
    "l_elbow": "left_elbow_joint",
    "l_forearm_roll": "left_wrist_roll_joint",
    "l_wrist_dev": "left_wrist_pitch_joint",
    "l_wrist_flex": "left_wrist_yaw_joint",
    # right arm
    "r_shoulder_pitch": "right_shoulder_pitch_joint",
    "r_shoulder_roll": "right_shoulder_roll_joint",
    "r_upper_arm_yaw": "right_shoulder_yaw_joint",
    "r_elbow": "right_elbow_joint",
    "r_forearm_roll": "right_wrist_roll_joint",
    "r_wrist_dev": "right_wrist_pitch_joint",
    "r_wrist_flex": "right_wrist_yaw_joint",
}

# Reference pose shared by both robots: standing straight, arms straight
# down. Pioneer's qpos0 already is that pose; G1 needs elbows at +90 deg.
G1_REF_POSE: dict[str, float] = {
    "left_elbow_joint": np.pi / 2,
    "right_elbow_joint": np.pi / 2,
}
PIONEER_REF_POSE: dict[str, float] = {}

G1_HIP_JOINTS = ("left_hip_pitch_joint", "right_hip_pitch_joint")
PIONEER_HIP_JOINTS = ("Hip_F_L", "Hip_F_R")

# Rotation taking Pioneer base-frame vectors into the G1 pelvis-frame
# convention (Pioneer: forward=-Y, left=+X  ->  G1: forward=+X, left=+Y).
# This is +90 deg about Z. Verified at runtime against the hip/foot layout.
Q_PIO_TO_G1 = np.array([np.cos(np.pi / 4), 0.0, 0.0, np.sin(np.pi / 4)])

MIN_AXIS_ALIGNMENT = 0.9


# ---------------------------------------------------------------------------
# Quaternion helpers (wxyz, MuJoCo convention)
# ---------------------------------------------------------------------------


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        axis=-1,
    )


def quat_to_mat(q: np.ndarray) -> np.ndarray:
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.stack(
        [
            np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
            np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
            np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
        ],
        axis=-2,
    )


def make_quats_continuous(q: np.ndarray) -> np.ndarray:
    q = q.copy()
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0:
            q[i] = -q[i]
    return q


# ---------------------------------------------------------------------------
# Model helpers
# ---------------------------------------------------------------------------


def free_joint_id(model: mujoco.MjModel) -> int:
    ids = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    if len(ids) != 1:
        raise ValueError(f"Expected exactly one free joint, found {len(ids)}")
    return ids[0]


def joint_id(model: mujoco.MjModel, name: str) -> int:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
        raise ValueError(f"Joint '{name}' not found in model")
    return jid


def ref_qpos(model: mujoco.MjModel, overrides: dict[str, float]) -> np.ndarray:
    qpos = model.qpos0.copy()
    for name, value in overrides.items():
        qpos[model.jnt_qposadr[joint_id(model, name)]] = value
    return qpos


def lowest_point_z(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    """Lowest world-z of all collision geoms (non-plane), from their local AABBs."""
    keep = (model.geom_type != mujoco.mjtGeom.mjGEOM_PLANE) & (
        (model.geom_contype != 0) | (model.geom_conaffinity != 0)
    )
    aabb = model.geom_aabb[keep]  # (G, 6): center xyz, half-size xyz
    centers, half = aabb[:, :3], aabb[:, 3:]
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    corners = centers[:, None, :] + signs[None] * half[:, None, :]  # (G, 8, 3)
    xmat = data.geom_xmat[keep].reshape(-1, 3, 3)
    world_z = np.einsum("gj,gkj->gk", xmat[:, 2, :], corners) + data.geom_xpos[keep][:, None, 2]
    return float(world_z.min())


def strip_plan(path: str | Path):
    """Which visual-only geoms/meshes to drop. Computed once in the parent process."""
    m = mujoco.MjModel.from_xml_path(str(path))
    drop = [i for i in range(m.ngeom) if m.geom_contype[i] == 0 and m.geom_conaffinity[i] == 0]
    dropped = set(drop)
    keep_mesh = sorted(
        {m.mesh(m.geom_dataid[i]).name for i in range(m.ngeom)
         if i not in dropped and m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH}
    )
    return drop, keep_mesh, m.ngeom - len(drop), m.nq


def load_light(path: str | Path, plan) -> mujoco.MjModel:
    """Load without visual meshes (Pioneer's are ~1 GB in RAM); falls back to the full model."""
    drop, keep_mesh, n_expected, nq = plan
    try:
        spec = mujoco.MjSpec.from_file(str(path))
        geoms = list(spec.geoms)
        for i in sorted(drop, reverse=True):
            spec.delete(geoms[i])
        for mesh in list(spec.meshes):
            if mesh.name not in keep_mesh:
                spec.delete(mesh)
        model = spec.compile()
        if model.ngeom == n_expected and model.nq == nq:
            return model
    except Exception:
        pass
    return mujoco.MjModel.from_xml_path(str(path))


class RobotKinematics:
    def __init__(self, model: mujoco.MjModel, hip_joints: tuple[str, str], ref: dict[str, float]):
        self.model = model
        self.data = mujoco.MjData(model)
        self.root_jid = free_joint_id(model)
        self.root_adr = int(model.jnt_qposadr[self.root_jid])
        self.root_body = int(model.jnt_bodyid[self.root_jid])
        self.ref_qpos = ref_qpos(model, ref)

        self._set(self.ref_qpos)
        rot = self.data.xmat[self.root_body].reshape(3, 3)
        pos = self.data.xpos[self.root_body]
        anchors = np.stack([self.data.xanchor[joint_id(model, j)] for j in hip_joints])
        # hip midpoint in the root-body frame
        self.hip_local = rot.T @ (anchors.mean(0) - pos)
        self.hip_height = float(anchors.mean(0)[2] - lowest_point_z(model, self.data))

    def _set(self, qpos: np.ndarray) -> None:
        self.data.qpos[:] = qpos
        mujoco.mj_kinematics(self.model, self.data)

    def ref_axis_in_root(self, name: str) -> np.ndarray:
        self._set(self.ref_qpos)
        rot = self.data.xmat[self.root_body].reshape(3, 3)
        return rot.T @ self.data.xaxis[joint_id(self.model, name)]

    def ref_value(self, name: str) -> float:
        return float(self.ref_qpos[self.model.jnt_qposadr[joint_id(self.model, name)]])

    def clip_lowest_z(self, qpos: np.ndarray) -> np.ndarray:
        out = np.empty(len(qpos))
        for i, q in enumerate(qpos):
            self._set(q)
            out[i] = lowest_point_z(self.model, self.data)
        return out


# ---------------------------------------------------------------------------
# Retargeter
# ---------------------------------------------------------------------------


class G1ToPioneer:
    def __init__(self, g1_model: mujoco.MjModel, pio_model: mujoco.MjModel, verbose: bool = True):
        self.g1 = RobotKinematics(g1_model, G1_HIP_JOINTS, G1_REF_POSE)
        self.pio = RobotKinematics(pio_model, PIONEER_HIP_JOINTS, PIONEER_REF_POSE)
        self.scale = self.pio.hip_height / self.g1.hip_height
        self.c_rot = quat_to_mat(Q_PIO_TO_G1)

        self._check_frame_convention()

        self.pairs = []  # (pio_adr, g1_adr, sign, g1_ref, pio_ref, lo, hi, pio_name, g1_name, dot)
        for pio_name, g1_name in JOINT_MAP.items():
            a_pio = self.c_rot @ self.pio.ref_axis_in_root(pio_name)
            a_g1 = self.g1.ref_axis_in_root(g1_name)
            dot = float(np.dot(a_pio, a_g1))
            if abs(dot) < MIN_AXIS_ALIGNMENT:
                raise ValueError(
                    f"Axis mismatch {pio_name} <- {g1_name}: |dot|={abs(dot):.2f} "
                    f"(pioneer {np.round(a_pio, 2)}, g1 {np.round(a_g1, 2)})"
                )
            pid = joint_id(pio_model, pio_name)
            lo, hi = pio_model.jnt_range[pid] if pio_model.jnt_limited[pid] else (-np.inf, np.inf)
            self.pairs.append(
                (
                    int(pio_model.jnt_qposadr[pid]),
                    int(g1_model.jnt_qposadr[joint_id(g1_model, g1_name)]),
                    float(np.sign(dot)),
                    self.g1.ref_value(g1_name),
                    self.pio.ref_value(pio_name),
                    float(lo),
                    float(hi),
                    pio_name,
                    g1_name,
                    dot,
                )
            )

        mapped = set(JOINT_MAP)
        unmapped_pio = [
            pio_model.joint(j).name
            for j in range(pio_model.njnt)
            if pio_model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
            and pio_model.joint(j).name not in mapped
        ]
        if unmapped_pio:
            raise ValueError(f"Pioneer joints without a G1 source: {unmapped_pio}")
        used_g1 = set(JOINT_MAP.values())
        self.dropped_g1 = [
            g1_model.joint(j).name
            for j in range(g1_model.njnt)
            if g1_model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
            and g1_model.joint(j).name not in used_g1
        ]
        if verbose:
            self.print_summary()

    def _check_frame_convention(self) -> None:
        """Make sure Q_PIO_TO_G1 maps Pioneer's left side onto G1's left side."""
        m, d = self.pio.model, self.pio.data
        self.pio._set(self.pio.ref_qpos)
        rot = d.xmat[self.pio.root_body].reshape(3, 3)
        left = rot.T @ (d.xanchor[joint_id(m, "Hip_F_L")] - d.xanchor[joint_id(m, "Hip_F_R")])
        left_in_g1 = self.c_rot @ (left / np.linalg.norm(left))
        if left_in_g1[1] < 0.9:
            raise ValueError(
                "Pioneer frame convention changed: left hip is not on +Y after rotation "
                f"({np.round(left_in_g1, 2)}). Update Q_PIO_TO_G1."
            )

    def print_summary(self) -> None:
        print(f"[g1->pioneer] leg scale (pioneer/g1 hip height): {self.scale:.3f}")
        print(f"[g1->pioneer] {'pioneer':<18} {'g1':<28} sign  offset  |dot|")
        for _, _, sign, g1_ref, pio_ref, *_rest, pio_name, g1_name, dot in self.pairs:
            offset = pio_ref - sign * g1_ref
            print(
                f"[g1->pioneer] {pio_name:<18} {g1_name:<28} {int(sign):+d}  "
                f"{offset:+.3f}  {abs(dot):.2f}"
            )
        if self.dropped_g1:
            print(f"[g1->pioneer] dropped G1 joints (no Pioneer DoF): {self.dropped_g1}")

    def convert(self, g1_qpos: np.ndarray, ground_fix: bool = True) -> tuple[np.ndarray, dict]:
        n = len(g1_qpos)
        out = np.tile(self.pio.model.qpos0, (n, 1)).astype(np.float64)

        clipped = {}
        for pio_adr, g1_adr, sign, g1_ref, pio_ref, lo, hi, pio_name, *_ in self.pairs:
            vals = sign * (g1_qpos[:, g1_adr] - g1_ref) + pio_ref
            n_clip = int(np.count_nonzero((vals < lo) | (vals > hi)))
            if n_clip:
                clipped[pio_name] = n_clip / n
            out[:, pio_adr] = np.clip(vals, lo, hi)

        ga, pa = self.g1.root_adr, self.pio.root_adr
        g1_pos = g1_qpos[:, ga : ga + 3]
        g1_quat = g1_qpos[:, ga + 3 : ga + 7]
        g1_rot = quat_to_mat(g1_quat)

        pio_quat = quat_mul(g1_quat, np.broadcast_to(Q_PIO_TO_G1, g1_quat.shape))
        pio_quat /= np.linalg.norm(pio_quat, axis=-1, keepdims=True)
        pio_quat = make_quats_continuous(pio_quat)
        pio_rot = quat_to_mat(pio_quat)

        g1_hip = g1_pos + np.einsum("nij,j->ni", g1_rot, self.g1.hip_local)
        pio_hip = self.scale * g1_hip
        pio_pos = pio_hip - np.einsum("nij,j->ni", pio_rot, self.pio.hip_local)

        out[:, pa : pa + 3] = pio_pos
        out[:, pa + 3 : pa + 7] = pio_quat

        dz = 0.0
        if ground_fix:
            g1_min = float(self.g1.clip_lowest_z(g1_qpos).min())
            pio_min = float(self.pio.clip_lowest_z(out).min())
            dz = g1_min - pio_min
            out[:, pa + 2] += dz

        return out.astype(np.float32), {"clipped_fraction": clipped, "ground_dz": dz}


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--src", required=True, help="G1 any4hdmi dataset root, motion .npz, or hf:// path.")
    p.add_argument("--out-dir", required=True, help="Output Pioneer any4hdmi dataset root.")
    p.add_argument("--pioneer-mjcf", required=True, help="Path to the Pioneer MJCF (meshes alongside).")
    p.add_argument("--g1-mjcf", default=None, help="Override the G1 MJCF (default: source manifest).")
    p.add_argument(
        "--mjcf-ref",
        default=None,
        help="MJCF string written to the output manifest, e.g. hf://<user>/pioneer@main/pioneer.xml. "
        "Default: path to --pioneer-mjcf relative to --out-dir.",
    )
    p.add_argument(
        "--copy-robot",
        action="store_true",
        help="Copy the MJCF + its meshes into <out-dir>/robot/ so the dataset is self-contained.",
    )
    p.add_argument("--dataset-name", default=None, help="Output dataset_name (default: pioneer_<src>).")
    p.add_argument("--no-ground-fix", action="store_true", help="Skip per-clip vertical ground alignment.")
    p.add_argument(
        "--filenames-path",
        default=None,
        help="Only convert motions listed in this file (paths relative to motions/; "
        "the path itself is relative to the source dataset root).",
    )
    p.add_argument("--workers", type=int, default=min(32, max(1, (os.cpu_count() or 2) - 1)), help="Parallel processes (default: up to 32).")
    p.add_argument("--skip-existing", action="store_true", help="Skip motions already written (resume).")
    p.add_argument("--verbose", action="store_true", help="Print the joint mapping and one line per clip.")
    return p.parse_args()


def _copy_robot(pioneer_xml: Path, dest_dir: Path) -> Path:
    import xml.etree.ElementTree as ET

    dest_dir.mkdir(parents=True, exist_ok=True)
    root = ET.parse(pioneer_xml).getroot()
    compiler = root.find("compiler")
    meshdir = compiler.get("meshdir", "") if compiler is not None else ""
    files = {el.get("file") for el in root.iter() if el.get("file")}
    for rel in files:
        src = pioneer_xml.parent / meshdir / rel
        dst = dest_dir / meshdir / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    shutil.copy2(pioneer_xml, dest_dir / pioneer_xml.name)
    return dest_dir / pioneer_xml.name


# --- worker process state ---------------------------------------------------
_W: dict = {}


def _worker_init(g1_xml, pio_xml, g1_plan, pio_plan, motions_dir, out_motions, ground_fix, skip):
    try:  # one thread per worker; we parallelise over processes
        import torch

        torch.set_num_threads(1)
    except ImportError:
        pass
    _W["retarget"] = G1ToPioneer(load_light(g1_xml, g1_plan), load_light(pio_xml, pio_plan), verbose=False)
    _W.update(motions_dir=Path(motions_dir), out=Path(out_motions), ground_fix=ground_fix, skip=skip)


def _worker_convert(path_str: str):
    path = Path(path_str)
    rel = path.relative_to(_W["motions_dir"])
    dst = _W["out"] / rel
    if _W["skip"] and dst.is_file():
        try:
            return str(rel), int(load_motion(dst).shape[0]), None
        except Exception:
            dst.unlink()  # partial file from an interrupted run -> redo it
    g1_qpos = load_motion(path).astype(np.float64)
    pio_qpos, info = _W["retarget"].convert(g1_qpos, ground_fix=_W["ground_fix"])
    tmp = dst.with_name(dst.name + ".tmp.npz")
    save_motion(tmp, pio_qpos)
    os.replace(tmp, dst)  # atomic: an interrupted run never leaves a half-written motion
    return str(rel), int(len(pio_qpos)), info


def _copy_aux_files(src_root: Path, out_root: Path, motions_dir: Path) -> list[str]:
    """Copy filename lists (limmt/, views/, filenames.txt, ...) so mixture filenames_path still works."""
    copied = []
    for f in src_root.rglob("*.txt"):
        if motions_dir in f.parents or ".cache" in f.parts or ".git" in f.parts:
            continue
        dst = out_root / f.relative_to(src_root)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(f, dst)
        copied.append(str(f.relative_to(src_root)))
    return copied


def main() -> None:
    args = _parse_args()

    src = resolve_input_paths(Path.cwd(), args.src)[0]
    src_root = find_dataset_root(src)
    manifest = load_manifest(src_root)
    motions_dir = (src_root / manifest.payload.get("motions_subdir", MOTIONS_SUBDIR)).resolve()
    if src.is_file():
        motion_files = [src.resolve()]
    elif args.filenames_path:
        names = (src_root / args.filenames_path).read_text().split()
        motion_files = [motions_dir / n for n in names if n.strip()]
    else:
        motion_files = sorted(motions_dir.rglob("*.npz"))
    if not motion_files:
        raise FileNotFoundError(f"No .npz motions under {motions_dir}")
    missing = [f for f in motion_files if not f.is_file()]
    if missing:
        raise FileNotFoundError(f"{len(missing)} listed motions missing, e.g. {missing[0]}")

    g1_xml = Path(args.g1_mjcf).expanduser().absolute() if args.g1_mjcf else manifest.mjcf_path
    g1_model = mujoco.MjModel.from_xml_path(str(g1_xml))
    if g1_model.nq != manifest.qpos_dim:
        raise ValueError(f"G1 model nq={g1_model.nq} != manifest qpos_dim={manifest.qpos_dim}")
    src_names = manifest.payload.get("qpos_names")
    if src_names and src_names != qpos_names_from_model(g1_model, g1_model.joint(free_joint_id(g1_model)).name):
        raise ValueError("Source manifest qpos_names do not match the G1 model joint order")

    out_root = Path(args.out_dir).expanduser().absolute()
    out_root.mkdir(parents=True, exist_ok=True)
    pioneer_xml = Path(args.pioneer_mjcf).expanduser().absolute()
    if args.copy_robot:
        pioneer_xml = _copy_robot(pioneer_xml, out_root / "robot")

    g1_plan, pio_plan = strip_plan(g1_xml), strip_plan(pioneer_xml)
    del g1_model
    retarget = G1ToPioneer(load_light(g1_xml, g1_plan), load_light(pioneer_xml, pio_plan), verbose=args.verbose)
    pio_model = retarget.pio.model
    init_args = (
        str(g1_xml), str(pioneer_xml), g1_plan, pio_plan, str(motions_dir), str(out_root / MOTIONS_SUBDIR),
        not args.no_ground_fix, args.skip_existing,
    )

    total_frames = 0
    report = {}
    jobs = [str(f) for f in motion_files]
    if args.workers <= 1:
        _worker_init(*init_args)
        results = map(_worker_convert, jobs)
    else:
        import multiprocessing as mp

        pool = mp.get_context("spawn").Pool(args.workers, initializer=_worker_init, initargs=init_args)
        results = pool.imap_unordered(_worker_convert, jobs, chunksize=2)
    from tqdm import tqdm

    bar = tqdm(total=len(jobs), desc=args.dataset_name or out_root.name, unit="clip", dynamic_ncols=True, file=sys.stdout)
    for rel, n_frames, info in results:
        total_frames += n_frames
        if info is not None:
            report[rel] = info
        if args.verbose and info is not None:
            worst = sorted(info["clipped_fraction"].items(), key=lambda kv: -kv[1])[:4]
            worst_txt = ", ".join(f"{k} {v:.0%}" for k, v in worst) or "none"
            bar.write(f"{rel}  frames={n_frames}  dz={info['ground_dz']:+.3f}  clipped: {worst_txt}")
        bar.update(1)
    bar.close()
    if args.workers > 1:
        pool.close()
        pool.join()

    aux = _copy_aux_files(src_root, out_root, motions_dir)
    if aux and args.verbose:
        print(f"[g1->pioneer] copied filename lists: {aux[:5]}{' ...' if len(aux) > 5 else ''}")

    mjcf_ref = args.mjcf_ref or Path(os.path.relpath(pioneer_xml, out_root))
    if isinstance(mjcf_ref, Path):
        mjcf_ref = out_root / mjcf_ref  # write_manifest re-relativizes local paths
    write_manifest(
        out_root,
        dataset_name=args.dataset_name or f"pioneer_{manifest.dataset_name}",
        mjcf=mjcf_ref,
        timestep=manifest.timestep,
        qpos_names=qpos_names_from_model(pio_model, pio_model.joint(free_joint_id(pio_model)).name),
        num_motions=len(motion_files),
        source={
            "converter": "scripts/g1_to_pioneer.py",
            "source_dataset": manifest.dataset_name,
            "source_root": str(src_root),
            "source_mjcf": manifest.payload.get("mjcf"),
            "source_filenames_path": args.filenames_path,
            "leg_scale": retarget.scale,
            "ground_fix": not args.no_ground_fix,
            "dropped_g1_joints": retarget.dropped_g1,
        },
        total_hours=total_frames * manifest.timestep / 3600.0,
    )
    (out_root / "conversion_report.json").write_text(json.dumps(report, indent=2) + "\n")
    if args.verbose:
        print(f"[g1->pioneer] wrote {len(motion_files)} motion(s) to {out_root}")


if __name__ == "__main__":
    main()
