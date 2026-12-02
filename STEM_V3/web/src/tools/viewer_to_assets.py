#!/usr/bin/env python3
"""Pull the CAD scene out of the v3.1 motion-study viewer into the console's assets.

    python3 tools/viewer_to_assets.py "5-Bar_Seat_Mechanism_v3.1_-_Motion_Study_standalone.html"

Writes assets/scene.json and assets/mesh.gz.b64 (gzip, then base64; the page
inflates it with the browser's DecompressionStream). Changes from the viewer:
  * parts the viewer hides are dropped, and so is the old base swivel (groups
    BASE / PIN_base and its parts in the ground group): the v3.1 rig only has
    the seat swivel (STEP "5-Bar Mechanism v3.1 as built with seat", Dec 2026);
  * the seat pinion ratio is 100/12 (ring 100 teeth, pinion 12, counted from the
    meshes), not the viewer's 5.3; the unused seatA pinion is dropped;
  * the animation sequences are dropped (the console shows the real rig).
"""
import base64, gzip, json, re, struct, sys
from pathlib import Path

src = Path(sys.argv[1]).read_text(encoding="utf-8", errors="replace")
scene = json.loads(re.search(r'<script id="sceneData" type="application/json">(.*?)</script>', src, re.S).group(1))
mesh = base64.b64decode(re.search(r'<script id="meshData" type="text/plain">(.*?)</script>', src, re.S).group(1).strip())

BASE_SWIVEL_IN_GROUND = ("Lazy Suzan Inner Race", "Reflex Lazy Suzan Motor Mount", "RMD X6-40 V2 Stator v3.1")
def keep(p):
    if p["hidden"] or p["group"] in ("BASE", "PIN_base", "PIN_seatA"):
        return False
    if p["group"] == "G" and any(p["name"].startswith(n) for n in BASE_SWIVEL_IN_GROUND):
        return False
    return True

old_parts = scene["parts"]
kept = [i for i, p in enumerate(old_parts) if keep(p)]
spring_ends = {i for s in scene["springs"] for i in s["endA"] + s["endB"]}
kept = sorted(set(kept) | spring_ends)
new_index = {old: new for new, old in enumerate(kept)}

used_protos = sorted({old_parts[i]["proto"] for i in kept})
proto_index = {old: new for new, old in enumerate(used_protos)}
blob = bytearray()
protos = []
for old in used_protos:
    p = scene["protos"][old]
    v = mesh[p["vOff"]:p["vOff"] + p["nV"] * 12]
    idx = mesh[p["iOff"]:p["iOff"] + p["nI"] * 4]
    while len(blob) % 4:
        blob.append(0)
    vOff = len(blob); blob += v
    iOff = len(blob); blob += idx
    protos.append({"name": p["name"], "vOff": vOff, "nV": p["nV"], "iOff": iOff, "nI": p["nI"]})

parts = []
for i in kept:
    p = dict(old_parts[i]); p["proto"] = proto_index[p["proto"]]
    p.pop("hidden", None)
    p["M"] = [round(x, 5) for x in p["M"]]
    parts.append(p)
springs = []
for s in scene["springs"]:
    s = dict(s); s["endA"] = [new_index[i] for i in s["endA"]]; s["endB"] = [new_index[i] for i in s["endB"]]
    springs.append(s)
pin = dict(scene["pinions"]["seatB"]); pin["ratio"] = 100 / 12

out = {
    "source": "5-Bar Seat Mechanism v3.1 motion study (viewer data), seat swivel only",
    "protos": protos, "parts": parts, "joints": scene["joints"], "lens": scene["lens"], "branch": scene["branch"],
    "axes": scene["axes"], "pinions": {"seat": pin}, "springs": springs, "frame": scene["frame"],
    "limits": scene["limits"], "cadStates": scene["cadStates"], "cadPoses": scene["cadPoses"],
}
here = Path(__file__).resolve().parent.parent / "assets"
(here / "scene.json").write_text(json.dumps(out, separators=(",", ":")))
(here / "mesh.gz.b64").write_text(base64.b64encode(gzip.compress(bytes(blob), 9, mtime=0)).decode())
print(f"{len(parts)} parts, {len(protos)} meshes, {len(blob)/1e6:.1f} MB raw -> "
      f"{(here / 'mesh.gz.b64').stat().st_size/1e6:.2f} MB gz+b64, scene {(here / 'scene.json').stat().st_size/1e3:.0f} kB")
