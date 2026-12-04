import sys, json, numpy as np
sys.path.insert(0, '.')
from duet.bumpers import drones as DR
from duet.lib import bumper as BU, geom as G, domegeo as DG

for d in ('overseer', 'scout'):
    D = DR.load(d)
    for n, nd in D['nodes'].items():
        rec = nd['rec']
        th = rec.get('th', rec.get('theta'))
        sp = BU.dome(rec['R'], th, rec['rs'], rec.get('rho', rec.get('infill')), sink=rec['sink'], screw='M2')
        plain = BU.solid(dict(nd, collars=[]), sp)
        vp = plain.volume()
        out = []
        for (dv, c, s1) in nd['collars']:
            ang = np.degrees(np.arccos(np.clip(dv[2], -1, 1)))
            col = G.cyl([0, 0, 0], dv * s1, c + BU.SLOT_GAP, seg=24)
            iv = (plain ^ col).volume()
            # how far the collar's top stands above the foot plane, and where along it it enters
            out.append((round(ang, 1), round(c, 2), round(s1, 1), round(iv, 1)))
        hit = [o for o in out if o[3] > 0.05]
        sh = DG.shape(rec['R'], th, rec['rs'])
        print(d, n, 'th', th, 'sink', rec['sink'], 'zb(node) %.2f xb %.2f xf %.2f' % (sh['zb'] - rec['sink'], sh['xb'], sh['xb'] + 2),
              'collars(angle,r,mouth,vol_in_dome):', out, 'hits', len(hit), flush=True)
