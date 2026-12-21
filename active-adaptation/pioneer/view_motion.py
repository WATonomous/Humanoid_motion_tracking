#!/usr/bin/env python3
"""Watch a trained Pioneer tracking policy play a motion, in the viser web viewer.

    cd ~/Humanoid_motion_tracking/active-adaptation
    uv --project venv/mjlab run python pioneer/view_motion.py                  # pick a motion from pioneer/data
    uv --project venv/mjlab run python pioneer/view_motion.py sprint           # search pioneer/data by name
    uv --project venv/mjlab run python pioneer/view_motion.py path/to/clip.npz # any Pioneer motion file

Picking: choose a folder of pioneer/data, then a motion, by number; or type part of a name to
narrow the list. The viewer's URL is printed (http://localhost:8080, or the next free port);
one robot plays the motion in real time from its first frame and loops it. Ctrl+C closes the
viewer and goes back to the picker (when no motion was given on the command line).

A motion is an any4hdmi .npz with `qpos` (frames x 34: root xyz, root quat wxyz, the 27
joints). Its frame rate comes from the manifest.json of the dataset it sits in (lafan and
real-pico 30, sonic 120, the rest 50), else 30; --fps overrides. G1 motions must be retargeted
first (pioneer/g1_to_pioneer.py, in an any4hdmi checkout).

The robot is not reset when it drifts 0.4 m off the motion's path (training's root_pos_error,
a timeout, not a fall); --drift-reset puts that back. Falls (body / orientation errors) still
reset it to the start.

The policy runs as it was trained (MimicLite v1.1 finetune: ppo_roa large, patches
teacher_future_t16 + root_window_xyz): --checkpoint defaults to the newest
outputs/pioneer_v1_1_*/stages/03-finetune/checkpoint_latest.pt. Any extra key=value argument
is passed on as a Hydra override. Each motion is wrapped in a one-off dataset under
.cache/view_motion/ (a copy of the lafan manifest pointing at pioneer/model/pioneer_pelvis.xml).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]  # active-adaptation
DATA = ROOT / "pioneer/data"
MJCF = ROOT / "pioneer/model/pioneer_pelvis.xml"
TEMPLATE = DATA / "lafan/manifest.json"
PLAY = ROOT / "projects/mimic-lite/scripts/play.py"
TRAINED_AS = ["algo/ppo_roa/module=large", "+exp=ppo_roa/finetune",
              "+task/patches=[teacher_future_t16,root_window_xyz]"]
PAGE = 40  # motions listed at once


def newest_checkpoint() -> Path:
    runs = sorted((ROOT / "outputs").glob("pioneer_v1_1_*/stages/03-finetune/checkpoint_latest.pt"),
                  key=lambda p: p.stat().st_mtime)
    if not runs:
        raise SystemExit("no outputs/pioneer_v1_1_*/stages/03-finetune checkpoint; pass --checkpoint")
    return runs[-1].resolve()


def all_motions() -> dict[str, list[Path]]:
    """pioneer/data folder -> its motions (sorted)."""
    out = {}
    for d in sorted(p for p in DATA.iterdir() if p.is_dir()):
        files = sorted((d / "motions" if (d / "motions").is_dir() else d).rglob("*.npz"))
        if files:
            out[d.name] = files
    return out


def label(f: Path) -> str:
    try:
        return str(f.relative_to(DATA))
    except ValueError:
        return str(f)


def ask(prompt: str) -> str:
    try:
        return input(prompt).strip()
    except EOFError:
        raise SystemExit(0) from None


def choose(items: list[Path], title: str) -> Path | None:
    """Number or text filter; Enter on an empty filter lists everything; b = back."""
    shown = items
    while True:
        print(f"\n{title}: {len(shown)} of {len(items)} motion(s)")
        for i, f in enumerate(shown[:PAGE], 1):
            print(f"  {i:3d}  {label(f)}")
        if len(shown) > PAGE:
            print(f"  ... {len(shown) - PAGE} more: type part of a name to narrow the list")
        a = ask("number, text to search, Enter = all, b = back: ")
        if a.lower() == "b":
            return None
        if a.isdigit() and 1 <= int(a) <= min(len(shown), PAGE):
            return shown[int(a) - 1]
        words = a.lower().split()
        hits = [f for f in items if all(w in label(f).lower() for w in words)]
        if words and len(hits) == 1:  # one match: play it
            return hits[0]
        if hits:
            shown = hits
        else:
            print(f"  nothing matches '{a}'")


def pick(search: str | None = None) -> Path:
    groups = all_motions()
    if search:
        hits = [f for fs in groups.values() for f in fs if all(w in label(f).lower() for w in search.lower().split())]
        if len(hits) == 1:
            return hits[0]
        if hits:
            got = choose(hits, f"matches for '{search}'")
            if got:
                return got
        else:
            print(f"nothing in pioneer/data matches '{search}'")
    while True:
        names = list(groups)
        print("\nmotion folders in pioneer/data:")
        for i, n in enumerate(names, 1):
            print(f"  {i:3d}  {n:24s} {len(groups[n]):4d} motion(s)")
        a = ask("folder number, or text to search every folder (q = quit): ")
        if a.lower() == "q":
            raise SystemExit(0)
        if a.isdigit() and 1 <= int(a) <= len(names):
            got = choose(groups[names[int(a) - 1]], names[int(a) - 1])
        elif a:
            words = a.lower().split()
            hits = [f for fs in groups.values() for f in fs if all(w in label(f).lower() for w in words)]
            got = choose(hits, f"matches for '{a}'") if hits else print(f"  nothing matches '{a}'")
        else:
            continue
        if got:
            return got


def dataset_fps(f: Path) -> float:
    for parent in f.parents:
        if (parent / "manifest.json").exists():
            return round(1.0 / json.loads((parent / "manifest.json").read_text())["timestep"], 4)
    return 30.0


def make_dataset(f: Path, fps: float) -> Path:
    m = json.loads(TEMPLATE.read_text())
    with np.load(f) as d:
        if "qpos" not in d:
            raise SystemExit(f"{f}: no 'qpos' array (keys: {list(d.keys())}); is it an any4hdmi motion?")
        q = d["qpos"]
    if q.ndim != 2 or q.shape[1] != len(m["qpos_names"]):
        raise SystemExit(f"{f}: qpos is {q.shape}, Pioneer's is (frames, {len(m['qpos_names'])}) "
                         "(a G1 motion? retarget it with pioneer/g1_to_pioneer.py first)")
    if not np.isfinite(q).all():
        raise SystemExit(f"{f}: qpos has NaN / inf")
    h = hashlib.sha1(f.read_bytes() + str(fps).encode()).hexdigest()[:8]
    out = ROOT / ".cache/view_motion" / f"{f.stem}-{h}"
    if not (out / "manifest.json").exists():
        (out / "motions").mkdir(parents=True, exist_ok=True)
        shutil.copy2(f, out / "motions" / f.name)
        m.update(dataset_name=f"view_{f.stem}", mjcf=str(MJCF), timestep=1.0 / fps, num_motions=1,
                 total_hours=len(q) / fps / 3600, source={"kind": "view_motion", "file": str(f)})
        (out / "manifest.json").write_text(json.dumps(m, indent=1))
    print(f"\n[view_motion] {label(f)}: {len(q)} frames at {fps:g} fps ({len(q) / fps:.1f} s)")
    return out


def view(f: Path, a: argparse.Namespace, ckpt: Path, extra: list[str]) -> None:
    data = make_dataset(f, a.fps or dataset_fps(f))
    out = ROOT / "outputs/view_motion" / f"{time.strftime('%m%d_%H%M%S')}-{f.stem}"
    cmd = [sys.executable, str(PLAY), "task=tracking-base", "task/robot=pioneer", "task/motion=pioneer/lafan",
           f"task.command.motion_cfgs.lafan.path={data}", "backend=mjlab", *TRAINED_AS,
           f"checkpoint_path={ckpt}", "task.num_envs=1", "headless=false", f"hydra.run.dir={out}",
           *([] if a.drift_reset else ["task.termination.root_pos_error.enabled=false"]), *extra]
    env = dict(os.environ, AA_PROFILE_PRINT="0", OMP_NUM_THREADS=os.environ.get("OMP_NUM_THREADS", "4"))
    print("[view_motion] starting the viewer (about a minute); its URL is printed below. Ctrl+C to close.",
          flush=True)
    # its own session: Ctrl+C reaches only this script (play.py keeps running through SIGINT),
    # which then stops the viewer
    p = subprocess.Popen(cmd, cwd=ROOT, env=env, start_new_session=True)
    try:
        p.wait()
    except KeyboardInterrupt:
        old = signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl+C (uv forwards one) can't skip this
        p.terminate()
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
        signal.signal(signal.SIGINT, old)
        print("\n[view_motion] viewer closed")


def _interrupt(*_) -> None:
    raise KeyboardInterrupt


def main() -> None:
    for sig in (signal.SIGTERM, signal.SIGHUP):  # killed or terminal closed: still stop the viewer
        signal.signal(sig, _interrupt)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("motion", nargs="?", help="a .npz motion, or text to search pioneer/data for "
                    "(default: pick from a menu)")
    ap.add_argument("--checkpoint", type=Path, help="default: the newest pioneer_v1_1 finetune")
    ap.add_argument("--fps", type=float, help="the motion's frame rate (default: its dataset's manifest, else 30)")
    ap.add_argument("--drift-reset", action="store_true",
                    help="reset the robot when it drifts 0.4 m off the motion's path, as in training")
    a, extra = ap.parse_known_args()  # anything else (key=value): more Hydra overrides
    if bad := [x for x in extra if "=" not in x]:
        ap.error(f"unrecognized arguments: {' '.join(bad)}")
    ckpt = (a.checkpoint or newest_checkpoint()).resolve()
    if not ckpt.exists():
        raise SystemExit(f"{ckpt}: no such checkpoint")
    print(f"[view_motion] policy {ckpt}")
    given = Path(a.motion) if a.motion else None
    if given is not None and given.suffix == ".npz":
        if not given.exists():
            raise SystemExit(f"{given}: no such file")
        view(given.resolve(), a, ckpt, extra)
        return
    search = a.motion
    while True:
        view(pick(search), a, ckpt, extra)
        search = None


if __name__ == "__main__":
    main()
