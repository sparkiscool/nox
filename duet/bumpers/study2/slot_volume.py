import sys, json, numpy as np, trimesh
sys.path.insert(0, '.')
from duet.bumpers import drones as DR
from duet.lib import bumper as BU, geom as G
for d in ('overseer', 'scout'):
    D = DR.load(d)
    A = D['A']; key = D['cfg']['key']
    parts = {p['name']: p for p in A['parts']}
    for n, nd in D['nodes'].items():
        rec = nd['rec']; p = parts[f'dome {n}']
        f = p['mesh']; f = DR.ROOT + f[f.rindex('/duet/'):]
        m = trimesh.load(f, force='mesh')
        if p.get('pose') is not None:
            m.apply_transform(np.asarray(p['pose'], float))
        V = (m.vertices - nd['p']) @ nd['Rm']
        ml = trimesh.Trimesh(V, m.faces)
        th = rec.get('th', rec.get('theta'))
        sp = BU.dome(rec['R'], th, rec['rs'], rec.get('rho', rec.get('infill')), sink=rec['sink'], screw='M2')
        bare = dict(nd, collars=[])
        plain = BU.solid(bare, sp)
        vp = plain.volume()
        print(d, n, 'R', rec['R'], 'th', th, 'sink', rec['sink'], 'V mesh %.0f plain %.0f slot %.1f%%' % (ml.volume, vp, 100 * (1 - ml.volume / vp)),
              'z %.2f..%.2f' % (V[:, 2].min(), V[:, 2].max()), 'r %.2f' % np.hypot(V[:, 0], V[:, 1]).max(), 'wt', ml.is_watertight, flush=True)
