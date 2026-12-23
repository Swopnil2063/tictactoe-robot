# ARM MATH: works out the joint numbers that lift the gripper straight up.
#
# Seen from the side, the arm is a triangle:
#
#        elbow
#         /\
#   link1/  \ link2
#       /    \
#  shoulder   wrist
#
# To lift the gripper, we lift the wrist point straight up, then ask:
# "what must the shoulder and elbow angles be to reach that new point?"
# Finding angles from a position is called INVERSE KINEMATICS.
#
# The link lengths come from the ROBOTIS OpenMANIPULATOR-X model.
# The zero angles were checked against the nine squares taught by hand,
# so this is good for small lifts, not a perfect model of the arm.

import math

LINK1 = 130.23                     # mm, shoulder to elbow
LINK2 = 124.0                      # mm, elbow to wrist
COUNTS_PER_RADIAN = 4096 / (2 * math.pi)

SHOULDER_ZERO = 2048               # shoulder count when link 1's base frame is upright
LINK1_BEND = math.atan2(24, 128)   # the upper arm isn't straight: its elbow sits 24 mm forward
LEVEL_SUM = 4064                   # shoulder + elbow counts when link 2 is level


def raise_position(position, height_mm):
    # position = {11: base, 12: shoulder, 13: elbow, 14: wrist}
    # Returns a new position with the gripper height_mm higher, at the same spot
    # over the board and with the same tilt. Returns None if the arm can't reach.
    shoulder = position[12]
    elbow = position[13]
    wrist = position[14]

    # 1. Turn counts into angles.
    #    lean = how far link 1 leans forward from straight up
    #    drop = how far link 2 points below level
    lean = (shoulder - SHOULDER_ZERO) / COUNTS_PER_RADIAN + LINK1_BEND
    drop = (shoulder + elbow - LEVEL_SUM) / COUNTS_PER_RADIAN

    # 2. Where is the wrist now, measured from the shoulder?
    forward = LINK1 * math.sin(lean) + LINK2 * math.cos(drop)
    up = LINK1 * math.cos(lean) - LINK2 * math.sin(drop)

    # 3. Where do we want it? Same distance forward, but higher.
    up = up + height_mm

    # 4. Solve the triangle (law of cosines).
    distance = math.sqrt(forward ** 2 + up ** 2)
    if distance > LINK1 + LINK2 - 3 or distance < 40:
        return None                        # too far (almost straight) or too close

    angle_to_wrist = math.atan2(forward, up)
    corner = math.acos((LINK1 ** 2 + distance ** 2 - LINK2 ** 2) / (2 * LINK1 * distance))
    new_lean = angle_to_wrist - corner     # minus = elbow stays on the upper side

    link2_forward = forward - LINK1 * math.sin(new_lean)
    link2_up = up - LINK1 * math.cos(new_lean)
    new_drop = math.atan2(-link2_up, link2_forward)

    # 5. Turn angles back into counts.
    new_shoulder = shoulder + round((new_lean - lean) * COUNTS_PER_RADIAN)
    new_sum = shoulder + elbow + round((new_drop - drop) * COUNTS_PER_RADIAN)
    new_elbow = new_sum - new_shoulder

    # Keep shoulder + elbow + wrist the same, so the gripper keeps its tilt.
    new_wrist = shoulder + elbow + wrist - new_shoulder - new_elbow

    return {11: position[11], 12: new_shoulder, 13: new_elbow, 14: new_wrist}
