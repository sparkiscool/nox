"""The ducted study's numbers (superseded 5 Dec: Spark dropped the ducts for open props spaced out; geom.py is the open core). Kept
so structure.py and the ducted panels can be rerun as they were. Frame: x nose, y left, z up, prop plane z 0; mm, g, N.
"""
import math

D, R = 254.0, 127.0                 # 1045 prop (C, V2's)
TIP = 2.0                           # radial tip clearance, DEFAULT (aero.py tolerance stack)
RI = R + TIP                        # duct inner radius 129.0 (C)
WALL = 2.0                          # duct skin, the print floor (Spark)
RO = RI + WALL                      # 131.0 (C)
SHARED = 4.0                        # two skins where two ducts meet (they touch, bonded; 4.0 clears the solid check's 3 mm neck floor at the junction feet, DEFAULT)
S = 2 * RI + SHARED                 # centre spacing 262.0 (C)
A = S / 2                           # props at (+-A, +-A): 131.0 (C)
TIP_TO_TIP = S - D                  # 8.0 (C)

# the duct: "short duct, lip 0.06 D" (aero.py pick, DEFAULT; alternative the rounded ring guard)
Z_THROAT = 9.0                      # the straight wall's top, 2 above the prop's swept top (+7) (C)
H_DUCT = 38.0                       # straight wall depth (C)
Z_DBOT = Z_THROAT - H_DUCT          # -29 (C)
LIP = 15.0                          # quarter-round lip radius (C)
Z_LIPTOP = Z_THROAT + LIP           # +24 (C)
BAND = 0.0                          # no bands: a 4 x 4 band on the 2.0 skin reads as a neck in the solid check; the lip is the stiffener (C)

# motors and mounts (V2's)
Z_MOTOR_TOP, Z_MOTOR_BOT = -11.0, -37.0
Z_PLATE = (-40.0, -37.0)            # V2's motor plate (C)
Z_ARM = -47.0                       # arm axis under the plate (C)

# the pack, upright in the centre diamond (Spark 5 Dec); V2's Zeee 4S 5200, 138 x 47 x 48, 475 g (C)
PACK_L, PACK_W, PACK_H, PACK_G = 138.0, 47.0, 48.0, 475.0
Z_PACK_BOT = -103.0                 # C (DEFAULT; pack_place.py)
Z_PACK_TOP = Z_PACK_BOT + PACK_L    # +35
DIAMOND_R = math.sqrt(2) * A - RO   # inscribed radius between the four ducts' walls: 53.1 (C)
DIAMOND_R_LIP = math.sqrt(2) * A - (RO + LIP)   # at the lips: 38.1 (C)
TOWER_R = 48.0                      # the lips are cut back to this radius round the pack tower and its cap's rod bosses (C)

# collars on the pack tower (z of each ring's axis)
Z_COLLAR = dict(low=Z_PACK_BOT + 6.0, mid=Z_ARM, top=3.0)

# the junctions (two ducts' shared wall) and the outer splices, at duct quarter ends (C)
J = dict(front=(A, 0.0), back=(-A, 0.0), left=(0.0, A), right=(0.0, -A))
SPLICE_SIDE = [(sx * A, sy * (A + RO)) for sx in (1, -1) for sy in (1, -1)]   # (+-130.2, +-261.2)
SPLICE_END = [(sx * (A + RO), sy * A) for sx in (1, -1) for sy in (1, -1)]    # (+-261.2, +-130.2)

MOTORS = [(A, A), (-A, A), (-A, -A), (A, -A)]      # V2's numbering: 1 front left, 2 rear left, 3 rear right, 4 front right
V2_A = 133.35
