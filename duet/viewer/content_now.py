"""one card at the top of the page's overnight block: where each V2 stands (Spark 4 Dec 19:09Z: "Is the new design structure at
least pushed let me see it"). Run last of the content scripts. Reads committed results only.
    python3 duet/viewer/content_now.py
"""
import json, os

ROOT = "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
T = "V2 as it stands (4 Dec)"


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != T]
    O = json.load(open(os.path.join(ROOT, "duet/results/overseer_duet_topo_landing.json")))
    S = json.load(open(os.path.join(ROOT, "duet/results/landing_scout.json")))
    o, s = O["summary"], S["summary"]
    card = dict(title=T, wide=True, list=[
        (f"Overseer V2: the cage research pick on a core raised 10 mm, 8 feet and 8 top bumpers, 1.5x deep sockets on the landing "
         f"path. {O['mass_g']:.1f} g against 2168.7 for V1, hover 8.7 min against 10.0 (E). Lands {o['worst_cm']:.1f} cm worst "
         f"against 35.4 for V1, one foot first at 30 deg (F). Topology: one node 7 g lighter so far; a second pass on the core, "
         f"head, carrier and pods is running."),
        (f"Scout V2: in progress, shown as it stands. {S['mass_g']:.1f} g against 728.3 for V1 (E); lands {s['worst_cm']:.1f} cm "
         f"worst, one foot first (F). Topology on every printed part is running."),
        "The 3D view shows both V2 frames beside V1; nothing new to print since the bumpers.",
    ])
    ov["groups"][0:0] = [card]
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("now card:", card["list"][0][:100])


if __name__ == "__main__":
    main()
