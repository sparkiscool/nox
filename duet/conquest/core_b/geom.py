"""The Conquest core's shared numbers, open props (Spark 5 Dec call: "let's just not do the fucking prop guards and just fully
space them out more"). Frame: x nose, y left, z up, prop plane z 0, thrust centre the origin; mm, g, N.
Tags: C drawn here, M measured on a mesh, E estimate. A number used by more than one script lives here. The ducted study's
numbers are in geom_ducted.py.
"""
import math
import os

D, R = 254.0, 127.0                 # 1045 prop (C, V2's)
GAP = float(os.environ.get("CB_GAP", 105.0))  # tip-to-tip gap between neighbouring props, square X: 105 mm (0.41 D), interaction
                                    # loss 0.92 % at equal power (E, band 0.41 to 1.71: duet/conquest/spacing/spacing.json pick, from
                                    # published hover tests; a parameter)
S = D + GAP                         # neighbouring motors' spacing 359.0 (C)
A = S / 2                           # props at (+-A, +-A): 179.5 (C)
TIP_TO_TIP = GAP
CENTRE_R = math.sqrt(2) * A - R     # clear circle in the middle, inside the four discs (plan): 126.8 (C)
WASH_MARGIN = 10.0                  # no printed part or 6 x 4 tube within the discs + this in plan (only arms and 3 mm rods), DEFAULT
WASH_R = R + WASH_MARGIN            # 137 (C)

# motors and mounts (V2's)
Z_MOTOR_TOP, Z_MOTOR_BOT = -11.0, -37.0
Z_PLATE = (-40.0, -37.0)            # V2's motor plate (C)
Z_ARM = -47.0                       # arm axis under the plate (C)
Z_PROP = (0.0, 7.0)                 # the prop's swept band (V2's 1045 mesh, M)

# the pack, upright in the centre (Spark 5 Dec); V2's Zeee 4S 5200, 138 x 47 x 48, 475 g (C)
PACK_L, PACK_W, PACK_H, PACK_G = 138.0, 47.0, 48.0, 475.0
Z_PACK_BOT = -103.0                 # C (DEFAULT; pack_place.py)
Z_PACK_TOP = Z_PACK_BOT + PACK_L    # +35

# collars on the pack tower (z of each ring's axis)
Z_COLLAR = dict(low=Z_PACK_BOT + 6.0, mid=Z_ARM, top=3.0)

MOTORS = [(A, A), (-A, A), (-A, -A), (A, -A)]      # V2's numbering: 1 front left, 2 rear left, 3 rear right, 4 front right
V2_A = 133.35

# the side bumpers' frames (one each side, outside the slipstream): a planar frame in the plane y = +-Y_SIDE, nodes at x 0 and
# +-X_SIDE, levels Z_SIDE (the bumper's old stud heights, duet/conquest/side_bumper/hardpoints_needed.json, DEFAULT until the
# bumper worker writes the new ones)
X_SIDE = 60.0
Z_SIDE = (-33.72, 63.72)
Y_SIDE = A + math.sqrt((R + 25.0) ** 2 - (A - X_SIDE) ** 2)    # the end nodes 25 outside the discs in plan: 273.4 (C)


def wash_gap(x, y):
    """plan distance from (x, y) to the nearest disc edge (negative: inside a disc)"""
    return min(math.hypot(x - mx, y - my) for mx, my in MOTORS) - R
