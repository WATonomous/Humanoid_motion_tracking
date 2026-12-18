"""Step 1 of 2: the team's whole-body URDF -> the floating-base xml that build_pioneer_model.py takes.

    python make_gmr_input.py <pioneer_whole_body_humanoid.urdf> <out.xml>
    python build_pioneer_model.py <out.xml>          # writes pioneer.xml, pioneer_kin.xml, meshes_lowpoly/ next to it

Put <out.xml> next to the URDF (its meshes/ are found relative to it). Use the URDF from WATonomous/humanoid,
assets/pioneer_whole_body_humanoid/ (checked against c9771911: these two steps reproduce the pioneer.xml the policies
were trained on exactly, joints, masses, inertias and collision shapes).

Same recipe as GMR_Wato/make_pioneer_xml.py, minus its knee flip: the whole-body URDF already has negative = flexed
knees, so flipping them again makes the knees bend backwards.
"""
import sys

import mujoco

src, dst = sys.argv[1], sys.argv[2]
spec = mujoco.MjSpec.from_file(src)
spec.body("base_link").add_freejoint(name="floating_base")
for g in spec.geoms:
    if g.type == mujoco.mjtGeom.mjGEOM_BOX:
        g.group = 3
w = spec.worldbody
w.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], rgba=[0.8, 0.8, 0.8, 1])
w.add_light(pos=[0, 0, 3], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
spec.compile()
open(dst, "w").write(spec.to_xml())
