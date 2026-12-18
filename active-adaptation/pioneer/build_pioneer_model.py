"""Build pioneer's simulation model, used from retargeting through training, from the GMR xml.

    python build_pioneer_model.py ~/Humanoid_motion_tracking/GMR_Wato/humanoid_urdf/pioneer_humanoid.xml

needs: pip install trimesh fast-simplification  (once, in the gmr env)

Writes next to the input xml:
    meshes_lowpoly/*.obj   the visual meshes decimated (2.8 M faces -> about --faces in total), same units
    pioneer.xml            the robot: training, playback, retargeting
    pioneer_kin.xml        the same robot with contacts disabled: the motion datasets' manifest points here, because
                           any4hdmi's GPU forward kinematics also runs collision detection

pioneer.xml compared with the GMR xml:
- 27 joints: waist yaw, 7 per arm, 6 per leg. Fingers are welded into a loose fist (flexion joints at 80% of their
  range, thumb 50-60%), the neck straight; the bodies are kept, their joints and the finger couplings removed. Body and
  joint names are unchanged.
- visuals: the decimated meshes, group 2, non-colliding, so loading takes well under a second and the viewer shows
  the robot.
- collision, the way Unitree's G1 model does it: thin primitives on the main segments only, named <body>_collision,
  group 3. Capsules on the middle 60% of each thigh, shank, upper arm and forearm at 65% of the limb's median radius,
  a capsule along each hand, a vertical capsule for the torso, a side-to-side one across the hips, a sphere for the
  head, and the exact sole box for each foot. Shoulder, elbow and hip connector links have none, so neighbouring
  links leave a gap at every joint instead of overlapping.
- contacts: everything collides with everything (contype = conaffinity = 1) except links at most two joints apart
  and any pairs listed in EXCLUDE.
- no floor, lights or skybox (mjlab adds terrain), no joint actuatorfrcrange (torque limits live in the asset's
  Motor groups).
"""
import argparse
import os
import re

import mujoco
import numpy as np

KEEP_JOINT = re.compile(r"^(waist_yaw|[lr]_(shoulder_pitch|shoulder_roll|upper_arm_yaw|elbow|forearm_roll|wrist_dev|wrist_flex)"
                        r"|(Hip_F|Hip_A|Hip_R|Knee|Ankle_P|Ankle_R)_[LR])$")
# G1-style collision model: thin primitives on the main segments only, kept clear of the joints, so neighbouring
# links leave a gap instead of overlapping (shoulder, elbow and hip connector links get no collision at all)
LIMB = re.compile(r"^([lr]_thigh|[lr]_shank_foot|[lr]_arm_link3|[lr]_forearm)$")   # capsule between its two joints
LIMB_SPAN = (0.2, 0.8)     # capsule end centres at these fractions of the joint-to-joint length
LIMB_RADIUS = 0.65         # x the limb's median mesh radius around that axis
HAND = re.compile(r"^[lr]_hand_H$")                       # capsule along the closed hand
UPRIGHT = re.compile(r"^(torso)$")                        # vertical capsule
LATERAL = re.compile(r"^(base_link)$")                    # side-to-side capsule across the hips
SPHERE = re.compile(r"^(head)$")
TRUNK_RADIUS = 0.7         # x the smaller half-width of the link
# extra pairs to keep out of contact (none needed on the whole-body model: its hands hang clear of the thighs)
EXCLUDE = []
SOLE_BOX = re.compile(r"^[lr]_foot$")                     # the feet keep their exact sole box for ground contact
NEIGHBOUR_JOINTS = 2
# locked joints are welded at these fractions of their upper limit (0 = their zero pose): a loose fist
FIST = [(re.compile(r"^[lr]_([irl]_)?(mcp|pip|dip)$"), 0.8), (re.compile(r"^[lr]_th_(mcp|ip)$"), 0.6),
        (re.compile(r"^[lr]_th_[cf]$"), 0.5)]


def lock_at(body, joint, angle):
    """Weld a hinge at `angle`: fold the joint's rotation into the body's frame (pos/quat relative to its parent)."""
    axis = np.asarray(joint.axis, float) / np.linalg.norm(joint.axis)
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, axis, angle)
    Rq = np.zeros(9)
    mujoco.mju_quat2Mat(Rq, q)
    anchor = np.asarray(joint.pos, float)
    Rb = np.zeros(9)
    mujoco.mju_quat2Mat(Rb, np.asarray(body.quat, float))
    body.pos = np.asarray(body.pos, float) + Rb.reshape(3, 3) @ (anchor - Rq.reshape(3, 3) @ anchor)
    new = np.zeros(4)
    mujoco.mju_mulQuat(new, np.asarray(body.quat, float), q)
    body.quat = new


def body_vertices(model):
    """Mesh vertices of every body, in that body's frame."""
    out = {}
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        m = model.geom_dataid[g]
        v = model.mesh_vert[model.mesh_vertadr[m]: model.mesh_vertadr[m] + model.mesh_vertnum[m]]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, model.geom_quat[g])
        out.setdefault(int(model.geom_bodyid[g]), []).append(v @ R.reshape(3, 3).T + model.geom_pos[g])
    from scipy.spatial import ConvexHull

    # convex hull points: the fits below then depend on the shape, not on where the CAD mesh happens to be dense
    hulls = {}
    for b, v in out.items():
        v = np.concatenate(v)
        hulls[b] = v[ConvexHull(v).vertices] if len(v) >= 4 else v
    return hulls


def trimmed(x):
    return x.min(axis=0), x.max(axis=0)


def limb_axis(model, data, bid):
    """The limb's own joint and the next joint down its chain, both in the body's frame."""
    R, x = data.xmat[bid].reshape(3, 3), data.xpos[bid]
    p0 = R.T @ (data.xanchor[model.body_jntadr[bid]] - x)
    child = bid
    while True:
        kids = [b for b in range(model.nbody) if model.body_parentid[b] == child and b != child]
        if len(kids) != 1:
            raise ValueError(f"{model.body(bid).name}: limb chain branches")
        child = kids[0]
        if model.body_jntnum[child]:
            return p0, R.T @ (data.xanchor[model.body_jntadr[child]] - x)


def fit_capsule(v, p0, p1, pull_in_distal):
    """Capsule from the limb's joint to the next one, radius covering 80% of the hull points along it."""
    axis = (p1 - p0) / np.linalg.norm(p1 - p0)
    t = (v - p0) @ axis
    inside = (t >= 0) & (t <= np.linalg.norm(p1 - p0))
    radial = np.linalg.norm((v - p0) - np.outer(t, axis), axis=1)[inside]
    r = float(np.percentile(radial, 80))
    if pull_in_distal:  # stop the sphere at the joint, e.g. the shank must not reach below the ankle
        p1 = p1 - axis * r
    return p0, p1, r


def fit_obb(v):
    c = v.mean(0)
    _, _, vt = np.linalg.svd(v - c, full_matrices=False)
    R = vt.copy()
    if np.linalg.det(R) < 0:
        R[2] *= -1
    local = (v - c) @ R.T
    lo, hi = trimmed(local)
    centre = c + ((lo + hi) / 2) @ R
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, R.T.flatten())
    return centre, quat, (hi - lo) / 2


def fit_sole_box(v):
    lo, hi = trimmed(v)
    return (lo + hi) / 2, (hi - lo) / 2


def decimate_meshes(spec, src_dir, out_dir, total_faces):
    import fast_simplification
    import trimesh

    os.makedirs(out_dir, exist_ok=True)
    loaded, faces = {}, 0
    for mesh in spec.meshes:
        path = os.path.join(src_dir, spec.meshdir or "", mesh.file)
        if not os.path.isfile(path):
            path = os.path.join(src_dir, mesh.file)
        tm = trimesh.load(path, force="mesh", process=False)
        loaded[mesh.name] = tm
        faces += len(tm.faces)
    keep = min(1.0, total_faces / max(faces, 1))
    for mesh in spec.meshes:
        tm = loaded[mesh.name]
        target = 1.0 - max(keep, min(1.0, 200 / max(len(tm.faces), 1)))
        if target > 0.01:
            pts, fcs = fast_simplification.simplify(np.asarray(tm.vertices, np.float32), np.asarray(tm.faces), target)
            tm = trimesh.Trimesh(pts, fcs, process=False)
        name = os.path.splitext(os.path.basename(mesh.file))[0] + ".obj"
        tm.export(os.path.join(out_dir, name))
        mesh.file = os.path.join(os.path.basename(out_dir), name)
    spec.meshdir = ""
    print(f"meshes: {faces} faces -> about {int(faces * keep)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("xml", help="the GMR pioneer xml (with meshes)")
    ap.add_argument("--faces", type=int, default=150_000, help="total visual faces to keep")
    a = ap.parse_args()
    src = os.path.abspath(os.path.expanduser(a.xml))
    folder = os.path.dirname(src)

    # fit the collision shapes on the full-resolution meshes
    full = mujoco.MjModel.from_xml_path(src)
    full_data = mujoco.MjData(full)
    mujoco.mj_kinematics(full, full_data)
    verts = body_vertices(full)

    spec = mujoco.MjSpec.from_file(src)
    spec.modelname = "pioneer"
    for g in list(spec.geoms):
        if g.name == "floor":
            spec.delete(g)
    for light in list(spec.lights):
        spec.delete(light)
    for t in list(spec.textures):
        spec.delete(t)
    for mat in list(spec.materials):
        if any(mat.textures):
            spec.delete(mat)
    for eq in list(spec.equalities):
        if not (KEEP_JOINT.match(eq.name1 or "") and KEEP_JOINT.match(eq.name2 or "")):
            spec.delete(eq)
    for j in list(spec.joints):
        if j.type == mujoco.mjtJoint.mjJNT_FREE:
            continue
        if not KEEP_JOINT.match(j.name):
            frac = next((f for rx, f in FIST if rx.match(j.name)), 0.0)
            if frac and j.type == mujoco.mjtJoint.mjJNT_HINGE:
                lock_at(j.parent, j, frac * j.range[1])
            spec.delete(j)
        else:
            j.actfrclimited = mujoco.mjtLimited.mjLIMITED_FALSE

    decimate_meshes(spec, folder, os.path.join(folder, "meshes_lowpoly"), a.faces)
    for g in list(spec.geoms):
        if g.type == mujoco.mjtGeom.mjGEOM_MESH:
            g.contype, g.conaffinity, g.group = 0, 0, 2
        else:
            spec.delete(g)  # the old bounding boxes

    shapes = []
    for body in spec.bodies:
        name = body.name
        bid = full.body(name).id if name else -1
        if bid not in verts:
            continue
        v = verts[bid]
        kw = dict(name=f"{name}_collision", contype=1, conaffinity=1, condim=3, group=3, rgba=[0.9, 0.4, 0.2, 0.4])
        R0, x0 = full_data.xmat[bid].reshape(3, 3), full_data.xpos[bid]
        w = v @ R0.T + x0                        # hull points in the world frame, zero pose
        lo, hi = w.min(0), w.max(0)
        c, half = (lo + hi) / 2, (hi - lo) / 2
        to_body = lambda p: R0.T @ (p - x0)
        if LIMB.match(name):
            p0, p1 = limb_axis(full, full_data, bid)
            axis = p1 - p0
            t = (v - p0) @ axis / (axis @ axis)
            inside = (t > 0) & (t < 1)
            radial = np.linalg.norm((v - p0) - np.outer(t, axis), axis=1)[inside]
            r = LIMB_RADIUS * float(np.median(radial))
            a, b = p0 + LIMB_SPAN[0] * axis, p0 + LIMB_SPAN[1] * axis
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=np.concatenate([a, b]), size=[r, 0, 0], **kw)
            shapes.append(f"{name}: capsule r {100 * r:.1f} cm, {100 * np.linalg.norm(b - a):.1f} cm long")
        elif HAND.match(name):
            pc, q, h = fit_obb(v)
            Rh = np.zeros(9)
            mujoco.mju_quat2Mat(Rh, q)
            Rh = Rh.reshape(3, 3)
            k = int(np.argmax(h))
            r = 0.8 * float(np.median(np.delete(h, k)))
            d = Rh[:, k] * max(h[k] - r, 0.0)
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=np.concatenate([pc - d, pc + d]), size=[r, 0, 0], **kw)
            shapes.append(f"{name}: capsule r {100 * r:.1f} cm, {200 * np.linalg.norm(d):.1f} cm long")
        elif UPRIGHT.match(name) or LATERAL.match(name):
            k = 2 if UPRIGHT.match(name) else 0
            r = TRUNK_RADIUS * float(np.min(np.delete(half, k)))
            d = np.eye(3)[k] * max(half[k] - r, 0.0)
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=np.concatenate([to_body(c - d), to_body(c + d)]),
                          size=[r, 0, 0], **kw)
            shapes.append(f"{name}: capsule r {100 * r:.1f} cm, {200 * np.linalg.norm(d):.1f} cm long")
        elif SPHERE.match(name):
            r = TRUNK_RADIUS * float(half.min())
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, pos=to_body(c), size=[r, 0, 0], **kw)
            shapes.append(f"{name}: sphere r {100 * r:.1f} cm")
        elif SOLE_BOX.match(name):
            c, h = fit_sole_box(v)
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=c, size=h, **kw)
            shapes.append(f"{name}: sole box {np.round(200 * h, 1)} cm")

    # contact exclusions between links at most NEIGHBOUR_JOINTS joints apart
    model = spec.compile()
    parent, jnum = model.body_parentid, model.body_jntnum
    coll = sorted({int(model.geom_bodyid[g]) for g in range(model.ngeom) if model.geom(g).name.endswith("_collision")})

    def chain(b):
        out = [b]
        while b:
            b = parent[b]
            out.append(b)
        return out

    def joints_between(b1, b2):
        c1, c2 = chain(b1), chain(b2)
        common = next(x for x in c1 if x in c2)
        return sum(jnum[x] for x in c1[: c1.index(common)]) + sum(jnum[x] for x in c2[: c2.index(common)])

    excluded = []
    for i, b1 in enumerate(coll):
        for b2 in coll[i + 1:]:
            if joints_between(b1, b2) <= NEIGHBOUR_JOINTS and parent[b1] != b2 and parent[b2] != b1:
                spec.add_exclude(bodyname1=model.body(b1).name, bodyname2=model.body(b2).name)
                excluded.append((model.body(b1).name, model.body(b2).name))
    for b1, b2 in EXCLUDE:
        spec.add_exclude(bodyname1=b1, bodyname2=b2)
        excluded.append((b1, b2))
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # links that already touch standing still (arms hanging against the hips) can't usefully collide: exclude them too
    rest = sorted({tuple(sorted((model.body(model.geom_bodyid[c.geom1]).name,
                                 model.body(model.geom_bodyid[c.geom2]).name))) for c in data.contact[: data.ncon]})
    for b1, b2 in rest:
        spec.add_exclude(bodyname1=b1, bodyname2=b2)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    touching = sorted({tuple(sorted((model.body(model.geom_bodyid[c.geom1]).name,
                                     model.body(model.geom_bodyid[c.geom2]).name))) for c in data.contact[: data.ncon]})

    # clearance between collision shapes standing still (pairs that can touch), smallest first
    cg = [g for g in range(model.ngeom) if model.geom(g).name.endswith("_collision")]
    gaps = []
    for i, g1 in enumerate(cg):
        for g2 in cg[i + 1:]:
            b1, b2 = model.geom_bodyid[g1], model.geom_bodyid[g2]
            if b1 == b2 or model.body_parentid[b1] == b2 or model.body_parentid[b2] == b1:
                continue
            sig = (min(b1, b2) << 16) + max(b1, b2)
            if sig in set(model.exclude_signature[: model.nexclude]):
                continue
            gaps.append((mujoco.mj_geomDistance(model, data, g1, g2, 0.5, None), model.body(b1).name, model.body(b2).name))
    gaps.sort()

    out = os.path.join(folder, "pioneer.xml")
    spec.to_file(out)
    # the kinematics-only twin for datasets
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT | mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    for g in spec.geoms:
        g.contype = g.conaffinity = 0
    spec.modelname = "pioneer_kin"
    spec.to_file(os.path.join(folder, "pioneer_kin.xml"))

    low = min(data.geom_xpos[g, 2] - (model.geom_size[g, 0] if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE
              else np.abs(data.geom_xmat[g].reshape(3, 3)[2]) @ model.geom_size[g])
              - (np.abs(data.geom_xmat[g].reshape(3, 3)[2, 2]) * model.geom_size[g, 1]
                 if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE else 0)
              for g in range(model.ngeom) if model.geom(g).name.endswith("_collision"))
    names = [model.joint(j).name for j in range(model.njnt) if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE]
    print("\n".join(shapes))
    print(f"wrote {out} and pioneer_kin.xml")
    print(f"{len(names)} joints, mass {model.body_subtreemass[1]:.2f} kg, {len(excluded)} neighbour pairs excluded, "
          f"plus {len(rest)} touching at rest: {rest}")
    print(f"zero pose: lowest point z = {low:.3f} m (base_link pos z for the asset: {max(0.0, -low) + 0.002:.3f}); "
          f"self-contacts: {touching or 'none'}")
    print("closest pairs standing still: " + ", ".join(f"{n1}-{n2} {100 * g:.1f} cm" for g, n1, n2 in gaps[:6]))


if __name__ == "__main__":
    main()
