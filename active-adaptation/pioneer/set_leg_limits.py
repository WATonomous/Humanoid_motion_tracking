"""Set the leg actuatorfrcrange in a Pioneer MJCF to the finalized CubeMars motors (WATonomous/humanoid b25e63c7).

    python set_leg_limits.py <in.xml> <out.xml>

Hip_R 120 Nm, ankles 72 Nm (Hip_F, Knee and Hip_A are unchanged at 222 / 222 / 120). Documentation only: the joints
have actuatorfrclimited="false", and the simulator takes torque limits from MOTORS in mimic_lite/assets/pioneer.py.
"""
import re
import sys

LIMITS = {"Hip_R": 120, "Ankle_P": 72, "Ankle_R": 72}

src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()


def fix(m):
    tag, base = m.group(0), m.group(1).rsplit("_", 1)[0]
    if base not in LIMITS:
        return tag
    return re.sub(r'actuatorfrcrange="[^"]*"', f'actuatorfrcrange="-{LIMITS[base]} {LIMITS[base]}"', tag)


open(dst, "w").write(re.sub(r'<joint name="([^"]+)"[^>]*>', fix, s))
