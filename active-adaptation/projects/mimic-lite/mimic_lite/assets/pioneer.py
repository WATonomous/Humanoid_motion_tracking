"""Pioneer humanoid, 27 DoF (fingers welded in a fist, neck locked), mjlab backend only.

MJCF: pioneer_pelvis.xml = the built pioneer.xml with the base_link origin moved from the soles up to the hip centre
(+0.847917 m, pioneer_shift_root.py); kinematics, masses and inertias unchanged. The motion datasets (G1 -> Pioneer
any4hdmi conversions) use this origin.

Layout follows the server kit (pioneer_training_kit); the kit's placeholder gains are replaced with the team's motors.
"""

import os

from active_adaptation.registry import Registry

from .humanoid import Motor, make_biped

_AA = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 4))  # the active-adaptation root
PIONEER_MJCF = os.environ.get("PIONEER_MJCF", os.path.join(_AA, "pioneer/model/pioneer_pelvis.xml"))

INIT_POS = (0.0, 0.0, 0.83)
# Same crouch as G1's INIT_JOINT_POS, mapped through the kit's g1_to_pioneer.py signs.
INIT_JOINT_POS = {
    "Hip_F_.*": 0.312,
    "Knee_.*": -0.669,
    "Ankle_P_.*": -0.363,
    "[lr]_elbow": -0.971,
    "[lr]_shoulder_pitch": 0.2,
    "[lr]_shoulder_roll": 0.2,
}

# Motors from the team's whole-body model (assets/pioneer_whole_body_humanoid in WATonomous/humanoid @ c9771911): effort and
# velocity are each joint's motor (exact for legs and arms, an estimate for the waist and wrists); kp/kd/armature follow
# the team's Isaac Lab walking config (pioneer_humanoid/leg_only.py). Legs: the finalized CubeMars set (b25e63c7, Nov 30):
# AKH70-48 hip pitch and knee, AK80-64 KV80 hip roll and yaw, AK60-39 V3.0 KV80 ankles. mjlab applies effort, not velocity.
MOTORS = (
    #      joints                                         effort   vel     kp     kd   armature
    Motor((r"Hip_F_[LR]", r"Knee_[LR]"),                  222.0,  3.665, 200.0, 5.0, 0.01),
    Motor((r"Hip_A_[LR]", r"Hip_R_[LR]"),                 120.0,  7.854, 150.0, 5.0, 0.01),
    Motor((r"Ankle_[PR]_[LR]",),                           72.0, 10.262,  40.0, 2.0, 0.01),
    Motor(("waist_yaw",),                                  60.0,  6.0,   150.0, 5.0, 0.01),
    Motor((r"[lr]_shoulder_.*",),                          53.0,  6.0,    40.0, 2.0, 0.01),
    Motor((r"[lr]_(upper_arm_yaw|elbow|forearm_roll)",),   22.0,  6.0,    40.0, 2.0, 0.01),
    Motor((r"[lr]_wrist_.*",),                              2.0,  6.0,     5.0, 0.2, 0.01),
)


def make_cfg(backend):
    if backend != "mjlab":
        raise ValueError("Pioneer asset is only set up for backend=mjlab.")
    return make_biped(
        backend,
        mjcf=PIONEER_MJCF,
        urdf=None,
        pos=INIT_POS,
        joint_pos=INIT_JOINT_POS,
        motors=MOTORS,
        root="base_link",
        feet=r"^(l_foot|r_foot)$",
    )


Registry.instance().register("asset", "mlite-pioneer", make_cfg)
