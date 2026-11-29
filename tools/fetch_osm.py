"""ISAAC PORT: fetch a real city area from OpenStreetMap (Overpass API) and save it for the Isaac `osm_*` environments.

    python3 tools/fetch_osm.py bryant_park                 # a preset
    python3 tools/fetch_osm.py myplace LAT LON [RADIUS_M]   # any place; the drones fly around (LAT, LON)

The drones' origin (0, 0) is placed at (LAT, LON). Pick an open spot (a park or a plaza), because
buildings within 5.5 m of the origin are removed at build time (and the run reports how many).
Output: rotorpy/rotorpy/isaac_envs/data/osm_<name>.json, in local metres (x east, y north).
Data (c) OpenStreetMap contributors, ODbL 1.0 (https://www.openstreetmap.org/copyright).
"""
import datetime
import json
import math
import os
import sys
import urllib.parse
import urllib.request

PRESETS = {
    "bryant_park": (40.75362, -73.98317, 300.0),     # Bryant Park lawn, Midtown Manhattan, New York
}
ROAD_WIDTH = {"motorway": 16, "trunk": 16, "primary": 14, "secondary": 12, "tertiary": 10, "residential": 8,
              "unclassified": 8, "living_street": 6, "service": 5, "pedestrian": 5}

name = sys.argv[1]
if len(sys.argv) >= 4:
    lat0, lon0 = float(sys.argv[2]), float(sys.argv[3])
    radius = float(sys.argv[4]) if len(sys.argv) > 4 else 300.0
else:
    lat0, lon0, radius = PRESETS[name]

q = (f'[out:json][timeout:90];(way["building"](around:{radius},{lat0},{lon0});'
     f'way["highway"](around:{radius * 1.1},{lat0},{lon0});'
     f'way["leisure"~"park|garden|playground"](around:{radius * 1.1},{lat0},{lon0});'
     f'way["landuse"="grass"](around:{radius * 1.1},{lat0},{lon0}););out geom tags;')
req = urllib.request.Request("https://overpass-api.de/api/interpreter",
                             data=urllib.parse.urlencode({"data": q}).encode(),
                             headers={"User-Agent": "isaac-coordination-sim/0.1"})
raw = json.load(urllib.request.urlopen(req, timeout=120))

R_EARTH = 6378137.0


def xy(lat, lon):
    return [round(math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0)), 3),
            round(math.radians(lat - lat0) * R_EARTH, 3)]


def parse_len(s):
    s = s.strip().lower().replace(",", ".")
    try:
        if s.endswith("ft") or s.endswith("'"):
            return float(s.rstrip("ft'").strip()) * 0.3048
        return float(s.rstrip("m").strip())
    except ValueError:
        return None


out = {"meta": {"name": name, "lat0": lat0, "lon0": lon0, "radius_m": radius,
                "fetched_utc": datetime.datetime.utcnow().isoformat(timespec="seconds") + "Z",
                "source": "OpenStreetMap via overpass-api.de",
                "license": "(c) OpenStreetMap contributors, ODbL 1.0, https://www.openstreetmap.org/copyright"},
       "buildings": [], "roads": [], "parks": []}
for e in raw["elements"]:
    if e.get("type") != "way" or "geometry" not in e:
        continue
    t = e.get("tags", {})
    pts = [xy(p["lat"], p["lon"]) for p in e["geometry"]]
    if "building" in t:
        h, src = None, "default"
        if "height" in t and parse_len(t["height"]):
            h, src = parse_len(t["height"]), "height"
        elif "building:levels" in t and parse_len(t["building:levels"]):
            h, src = parse_len(t["building:levels"]) * 3.2 + 1.0, "levels"
        mh = parse_len(t.get("min_height", "0")) or 0.0
        out["buildings"].append({"id": e["id"], "h": h, "min_h": mh, "src": src, "kind": t.get("building", "yes"),
                                 "material": t.get("building:material", ""), "pts": pts})
    elif "highway" in t:
        if t["highway"] in ROAD_WIDTH:
            w = parse_len(t.get("width", "")) or ROAD_WIDTH[t["highway"]]
            out["roads"].append({"id": e["id"], "type": t["highway"], "width": w, "pts": pts})
    elif t.get("leisure") in ("park", "garden", "playground") or t.get("landuse") == "grass":
        out["parks"].append({"id": e["id"], "pts": pts})

path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                    "rotorpy", "rotorpy", "isaac_envs", "data", f"osm_{name}.json")
os.makedirs(os.path.dirname(path), exist_ok=True)
json.dump(out, open(path, "w"), separators=(",", ":"))
nb = len(out["buildings"])
print(f"saved {path}: {nb} buildings ({sum(b['src'] == 'height' for b in out['buildings'])} with height, "
      f"{sum(b['src'] == 'levels' for b in out['buildings'])} from levels, {sum(b['src'] == 'default' for b in out['buildings'])} "
      f"without), {len(out['roads'])} roads, {len(out['parks'])} parks; {os.path.getsize(path) / 1e3:.0f} kB")
