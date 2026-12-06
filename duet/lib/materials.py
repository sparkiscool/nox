"""Printed materials for the Duet designs. The spools (Spark, 6 Dec): PCTG = 3D-Fuel Pro PCTG ("Tough Pro PCTG"), translucent
black; PCTG-CF = RANKI Carbon Fiber PCTG. The split (Spark, 6 Dec, relayed: "anything that would need flex we should go pctg
and anything thats a mount we go cf"), applied to the Overseer V2 (duet/overseer/v2.py):
    everything with sockets or nodes or crash loads: the core, every node, the motor pods, the head mount   PCTG
    small bolt-on mounts: the motor plates, electronics adapters and stack layers, sensor brackets        PCTG-CF (hardened nozzle)
    crush domes                                          foaming TPU
    covers and fairings, no load, away from heat         foaming PLA
    feet and skids                                       TPU 95A (as before)
Was (Spark, 2 Dec): arms, rod sockets on the arm path and motor mounts PCTG-CF; cage nodes, core and hubs PCTG (designs that set
their own material keys, such as the Scout's POD_MAT, keep them until their owners move them).
It replaces the PCTG-only rule for the Duet designs only. Keys are what design.part(material=...) and design.node(material=...)
take. Values from duet/research/print_materials.json (printed-part values, makers' TDS and tests; tags there); where the
research found none the value here says how it was set. Units: g/cm3, MPa, C.

bearing_MPa is a printed socket's bearing capacity in the frame model (the repo's 40 MPa for PCTG, tools/scout_cage_loads.py,
kept), scaled for another material by its XY strength over PCTG's (E). shear_MPa is the epoxy bond in the socket (10 MPa,
unchanged by the print material, E).
"""
import json, os

RESEARCH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "research", "print_materials.json")
_R = json.load(open(RESEARCH))["materials"] if os.path.exists(RESEARCH) else {}


def _v(key, field, default):
    v = (_R.get(key) or {}).get(field)
    return float(v) if isinstance(v, (int, float)) else default


PCTG_XY = _v("pctg", "strength_xy_MPa", 44.0)
MAT = {
    "pctg": dict(rho=_v("pctg", "density_g_cm3", 1.23), E=_v("pctg", "E_xy_MPa", 1810.0),
                 strength_xy=PCTG_XY, strength_z=_v("pctg", "strength_z_MPa", 25.7),
                 elong=_v("pctg", "elongation_pct", 3.9), hdt=_v("pctg", "hdt_c", 64.0), bearing=40.0, label="PCTG", spool="3D-Fuel Pro PCTG, translucent black"),
    "pctg_cf": dict(rho=_v("pctg_cf", "density_g_cm3", 1.28), E=_v("pctg_cf", "E_xy_MPa", 2460.0),
                    strength_xy=_v("pctg_cf", "strength_xy_MPa", 44.0), strength_z=_v("pctg_cf", "strength_z_MPa", 25.7),
                    elong=_v("pctg_cf", "elongation_pct", 4.0), hdt=_v("pctg_cf", "hdt_c", 64.0), label="PCTG-CF",
                    spool="RANKI Carbon Fiber PCTG"),
    "pla_foam": dict(rho=_v("pla_foam", "density_g_cm3", 0.9), E=_v("pla_foam", "E_xy_MPa", 1688.0),
                     strength_xy=_v("pla_foam", "strength_xy_MPa", 24.4), strength_z=_v("pla_foam", "strength_z_MPa", 20.8),
                     elong=_v("pla_foam", "elongation_pct", 8.8), hdt=_v("pla_foam", "hdt_c", 50.0), label="foaming PLA"),
    # domes: printed from the foaming TPU spool; its density is the foaming setting (0.55 fully foamed at 220 C, about 1.2
    # unfoamed at 190 C). The dome law takes it as wall_rho (duet/lib/dome_model.py); rho here is the setting the build uses.
    "tpu_foam": dict(rho=_v("tpu95a", "density_g_cm3", 1.20), rho_foamed=_v("tpu_foam", "density_g_cm3", 0.55),
                     E=None, strength_xy=None, strength_z=None, elong=None, hdt=None, label="foaming TPU"),
    "tpu": dict(rho=_v("tpu95a", "density_g_cm3", 1.20), E=_v("tpu95a", "E_xy_MPa", 9.2),
                strength_xy=_v("tpu95a", "strength_xy_MPa", 29.6), strength_z=_v("tpu95a", "strength_z_MPa", 23.2),
                elong=_v("tpu95a", "elongation_pct", 700.0), hdt=None, label="TPU 95A"),
    "petg": dict(rho=1.27, E=1900.0, strength_xy=40.0, strength_z=24.0, elong=None, hdt=70.0, bearing=40.0, label="PETG"),
}
for k, m in MAT.items():
    if m.get("strength_xy") and "bearing" not in m:
        m["bearing"] = round(40.0 * m["strength_xy"] / PCTG_XY, 1)
SHEAR_MPA = 10.0


def rho(material):
    """g/mm3 for a part's mass from its mesh volume; unknown keys (bought, carbon) fall back to PCTG"""
    return MAT.get(material, MAT["pctg"])["rho"] * 1e-3


def bearing(material):
    return MAT.get(material, MAT["pctg"]).get("bearing") or MAT["pctg"]["bearing"]


def heat_ok(material, temp_c):
    """a part near heat: foaming PLA keeps 5 C under its HDT (Polymaker 50 C, Bambu Aero 48 C: keep covers under 45 C)"""
    h = MAT.get(material, {}).get("hdt")
    return h is None or temp_c <= h - 5.0


if __name__ == "__main__":
    for k, m in MAT.items():
        print(k, {x: m.get(x) for x in ("rho", "E", "strength_xy", "strength_z", "bearing", "hdt")})
