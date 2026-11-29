"""
ISAAC PORT: a real city area from OpenStreetMap for Isaac Sim. Static scenery only: no effect on the MPC, the
coordination, the controllers or the vehicle models.

Data: rotorpy/rotorpy/isaac_envs/data/osm_<name>.json, made by tools/fetch_osm.py (local metres, x east, y north,
origin = the drones' origin). (c) OpenStreetMap contributors, ODbL 1.0.

What is built:
  * every building footprint, extruded to its mapped height (`height`, else `building:levels` * 3.2 m + 1 m, else a
    deterministic 10-28 m when OSM has no height), with window facades (repeating generated textures: one tile =
    one bay x one floor) and a storefront band on the ground floor; flat roofs,
  * roads as asphalt strips with their mapped width (else a default per road type), parks / grass as green areas,
  * a concrete ground plane.
A building is left out if its footprint comes within `plaza_radius` of the origin or within any `keep_clear` zone
(the run prints how many). Buildings and the ground have static collision shapes.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
TEX = os.path.join(DATA, "textures")
FLOOR_H = 3.2      # m per floor (texture tile height)
BAY_W = 3.0        # m per window bay (texture tile width)
STORE_H = 4.5      # m ground-floor storefront band


# --------------------------------------------------------------------------- textures (generated, deterministic)
def make_textures():
    from PIL import Image, ImageDraw
    os.makedirs(TEX, exist_ok=True)
    N = 256

    def tile(name, wall, frame, glass, win, glass_hi=None, mullions=0, sill=None):
        path = os.path.join(TEX, f"{name}.png")
        if os.path.exists(path):
            return path
        im = Image.new("RGB", (N, N), wall)
        d = ImageDraw.Draw(im)
        x0, y0, x1, y1 = [int(v * N) for v in win]
        d.rectangle([x0 - 4, y0 - 4, x1 + 4, y1 + 4], fill=frame)
        # glass with a vertical gradient (sky reflection at the top)
        for y in range(y0, y1 + 1):
            f = (y - y0) / max(1, (y1 - y0))
            top = glass_hi or glass
            col = tuple(int(top[k] * (1 - f) + glass[k] * f) for k in range(3))
            d.line([x0, y, x1, y], fill=col)
        for m in range(1, mullions + 1):
            xm = x0 + (x1 - x0) * m // (mullions + 1)
            d.rectangle([xm - 2, y0, xm + 2, y1], fill=frame)
        if sill:
            d.rectangle([x0 - 8, y1 + 4, x1 + 8, y1 + 12], fill=sill)
        im.save(path)
        return path

    t = {
        # tall towers: curtain wall, almost all glass
        "glass": tile("facade_glass", (70, 80, 90), (40, 45, 50), (35, 55, 75), (0.02, 0.06, 0.98, 0.94),
                      glass_hi=(120, 150, 175), mullions=2),
        # mid-rise office: concrete / stone with large windows
        "stone": tile("facade_stone", (178, 168, 150), (90, 88, 84), (40, 50, 60), (0.18, 0.22, 0.82, 0.80),
                      glass_hi=(110, 125, 140), mullions=1, sill=(200, 192, 176)),
        # low-rise: NYC brick with punched windows
        "brick": tile("facade_brick", (140, 70, 52), (225, 220, 205), (35, 38, 45), (0.28, 0.25, 0.72, 0.78),
                      glass_hi=(95, 105, 120), mullions=1, sill=(205, 198, 182)),
        # pre-war limestone
        "lime": tile("facade_limestone", (205, 196, 175), (120, 112, 100), (38, 42, 50), (0.25, 0.20, 0.75, 0.78),
                     glass_hi=(100, 112, 125), mullions=1, sill=(225, 218, 200)),
        # ground-floor shops: big dark glass with a sign band on top
        "store": tile("facade_store", (45, 45, 48), (25, 25, 28), (30, 40, 48), (0.06, 0.30, 0.94, 0.97),
                      glass_hi=(90, 105, 115), mullions=1),
    }
    return t


# --------------------------------------------------------------------------- sky
SKY_URL = ("https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/NVIDIA/Assets/Skies/"
           "Cloudy/kloofendal_48d_partly_cloudy_4k.hdr")     # Poly Haven HDRI (CC0), served by NVIDIA


def set_sky(stage, path="/World/sky", intensity=1000.0):
    """Give the dome light a real sky image (downloaded once to ~/.cache). Without network: plain dome light."""
    import urllib.request
    from pxr import Sdf, UsdLux
    cache = os.path.expanduser("~/.cache/isaac_coordination")
    local = os.path.join(cache, os.path.basename(SKY_URL))
    if not os.path.exists(local):
        try:
            os.makedirs(cache, exist_ok=True)
            urllib.request.urlretrieve(SKY_URL, local + ".part")
            os.replace(local + ".part", local)
        except Exception as e:  # noqa: BLE001
            print(f"[osm_city] sky image not available ({e}); using a plain dome light", flush=True)
            return
    dome = UsdLux.DomeLight.Define(stage, path)
    dome.CreateTextureFileAttr().Set(Sdf.AssetPath(local))
    dome.CreateTextureFormatAttr().Set("latlong")
    dome.CreateIntensityAttr().Set(intensity)


# --------------------------------------------------------------------------- geometry helpers
def _area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def _triangulate(poly):
    """Ear clipping for a simple CCW polygon. Returns a list of index triples."""
    n = len(poly)
    idx = list(range(n))
    tris = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def inside(p, a, b, c):
        return cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0

    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        found = False
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if cross(a, b, c) <= 1e-9:
                continue
            if any(inside(poly[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            found = True
            break
        if not found:          # degenerate / self-intersecting: fall back to a fan
            break
    if len(idx) >= 3:
        for k in range(1, len(idx) - 1):
            tris.append((idx[0], idx[k], idx[k + 1]))
    return tris


def _dist_point_poly(p, poly):
    """Distance from point p to a polygon (0 if inside)."""
    x, y = p
    inside = False
    n = len(poly)
    d = np.inf
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if (a[1] > y) != (b[1] > y):
            xi = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < xi:
                inside = not inside
        ab = b - a
        t = np.clip(np.dot(np.array(p) - a, ab) / max(1e-12, np.dot(ab, ab)), 0, 1)
        d = min(d, float(np.linalg.norm(np.array(p) - (a + t * ab))))
    return 0.0 if inside else d


# --------------------------------------------------------------------------- builder
def build_osm_city(stage, name, keep_clear=(), plaza_radius=5.5, root="/World/City"):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

    data = json.load(open(os.path.join(DATA, f"osm_{name}.json")))
    tex = make_textures()
    UsdGeom.Xform.Define(stage, root)

    def mat_plain(key, rgb, rough=0.8):
        path = f"{root}/Looks/{key}"
        m = UsdShade.Material.Define(stage, path)
        s = UsdShade.Shader.Define(stage, path + "/pbr")
        s.CreateIdAttr("UsdPreviewSurface")
        s.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        s.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), "surface")
        return m

    def mat_tex(key, png, rough=0.6, metallic=0.0):
        path = f"{root}/Looks/{key}"
        m = UsdShade.Material.Define(stage, path)
        pbr = UsdShade.Shader.Define(stage, path + "/pbr")
        pbr.CreateIdAttr("UsdPreviewSurface")
        pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        st = UsdShade.Shader.Define(stage, path + "/st")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tx = UsdShade.Shader.Define(stage, path + "/tex")
        tx.CreateIdAttr("UsdUVTexture")
        tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png)
        tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
        pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb")
        m.CreateSurfaceOutput().ConnectToSource(pbr.ConnectableAPI(), "surface")
        return m

    M = {k: mat_tex(k, v, rough=0.25 if k == "glass" else 0.7, metallic=0.3 if k == "glass" else 0.0)
         for k, v in tex.items()}
    roof = mat_plain("roof", (0.09, 0.09, 0.10))
    concrete = mat_plain("concrete", (0.42, 0.42, 0.40))
    asphalt = mat_plain("asphalt", (0.06, 0.06, 0.065), rough=0.9)
    grass = mat_plain("grass", (0.10, 0.30, 0.08))

    def mesh(path, pts, counts, idx, material, uvs=None, collide=False):
        m = UsdGeom.Mesh.Define(stage, path)
        m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in pts]))
        m.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
        m.CreateDoubleSidedAttr(True)
        m.CreateSubdivisionSchemeAttr("none")
        if uvs is not None:
            pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                     UsdGeom.Tokens.faceVarying)
            pv.Set(Vt.Vec2fArray([Gf.Vec2f(float(u), float(v)) for u, v in uvs]))
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(material)
        if collide:
            UsdPhysics.CollisionAPI.Apply(m.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("none")
        return m

    set_sky(stage)
    R = float(data["meta"]["radius_m"]) * 1.15
    gnd = UsdGeom.Cube.Define(stage, f"{root}/ground")
    gnd.CreateSizeAttr(1.0)
    gnd.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05))
    gnd.AddScaleOp().Set(Gf.Vec3f(2 * R, 2 * R, 0.1))
    UsdShade.MaterialBindingAPI.Apply(gnd.GetPrim()).Bind(concrete)
    UsdPhysics.CollisionAPI.Apply(gnd.GetPrim())

    # roads: one strip per segment, extended by half the width at both ends to close the joints
    rp, rc, ri = [], [], []
    for r in data["roads"]:
        P = np.array(r["pts"], dtype=float)
        w = float(r["width"]) / 2
        for a, b in zip(P[:-1], P[1:]):
            d = b - a
            L = np.linalg.norm(d)
            if L < 1e-3:
                continue
            u = d / L
            nrm = np.array([-u[1], u[0]]) * w
            a2, b2 = a - u * w * 0.5, b + u * w * 0.5
            base = len(rp)
            z = 0.02
            rp += [(*(a2 + nrm), z), (*(a2 - nrm), z), (*(b2 - nrm), z), (*(b2 + nrm), z)]
            rc.append(4)
            ri += [base, base + 1, base + 2, base + 3]
    if rp:
        mesh(f"{root}/roads", rp, rc, ri, asphalt)

    # parks / grass
    pp, pc, pi = [], [], []
    for park in data["parks"]:
        P = np.array(park["pts"], dtype=float)
        if len(P) > 1 and np.allclose(P[0], P[-1]):
            P = P[:-1]
        if len(P) < 3 or abs(_area(P)) < 1.0:
            continue
        if _area(P) < 0:
            P = P[::-1]
        base = len(pp)
        pp += [(x, y, 0.04) for x, y in P]
        for t in _triangulate(P):
            pc.append(3)
            pi += [base + t[0], base + t[1], base + t[2]]
    if pp:
        mesh(f"{root}/parks", pp, pc, pi, grass)

    clear = list(keep_clear) + [(0.0, 0.0, plaza_radius)]
    stats = {"built": 0, "removed_clear": 0, "skipped_degenerate": 0, "default_height": 0}
    nearest = np.inf
    for b in data["buildings"]:
        P = np.array(b["pts"], dtype=float)
        if len(P) > 1 and np.allclose(P[0], P[-1]):
            P = P[:-1]
        if len(P) < 3 or abs(_area(P)) < 4.0:
            stats["skipped_degenerate"] += 1
            continue
        if _area(P) < 0:
            P = P[::-1]                                     # CCW: walls face outwards, roof faces up
        dmin = min(_dist_point_poly((cx, cy), P) - r for (cx, cy, r) in clear)
        if dmin < 0:
            stats["removed_clear"] += 1
            continue
        nearest = min(nearest, _dist_point_poly((0.0, 0.0), P))
        h = b["h"]
        if h is None:
            h = 10.0 + (b["id"] % 7) * 3.0                    # deterministic stand-in when OSM has no height
            stats["default_height"] += 1
        z0 = float(b.get("min_h") or 0.0)
        z1 = max(z0 + 3.0, float(h))
        matname = b.get("material", "")
        if "glass" in matname or z1 > 80:
            facade = "glass"
        elif "brick" in matname or (z1 < 25 and b["id"] % 3 != 0):
            facade = "brick"
        elif z1 < 45 and b["id"] % 2 == 0:
            facade = "lime"
        else:
            facade = "stone"
        bid = f"b{b['id']}"
        # walls: optional storefront band + upper facade
        bands = [(z0, z1, facade)]
        if z0 < 0.5 and z1 > STORE_H + 3.0:
            bands = [(z0, STORE_H, "store"), (STORE_H, z1, facade)]
        for k, (za, zb, fk) in enumerate(bands):
            pts, cnt, idx, uvs = [], [], [], []
            s = 0.0
            for i in range(len(P)):
                a, c = P[i], P[(i + 1) % len(P)]
                L = float(np.linalg.norm(c - a))
                base = len(pts)
                pts += [(*a, za), (*c, za), (*c, zb), (*a, zb)]
                cnt.append(4)
                idx += [base, base + 1, base + 2, base + 3]
                u0, u1 = s / BAY_W, (s + L) / BAY_W
                va, vb = (za / STORE_H, zb / STORE_H) if fk == "store" else ((za - STORE_H) / FLOOR_H, (zb - STORE_H) / FLOOR_H)
                uvs += [(u0, va), (u1, va), (u1, vb), (u0, vb)]
                s += L
            mesh(f"{root}/{bid}_walls{k}", pts, cnt, idx, M[fk], uvs=uvs, collide=True)
        tris = _triangulate(P)
        mesh(f"{root}/{bid}_roof", [(x, y, z1) for x, y in P], [3] * len(tris), [i for t in tris for i in t], roof,
             collide=True)
        stats["built"] += 1
    print(f"[osm_city] {name}: {stats['built']} buildings built ({stats['default_height']} without OSM height -> "
          f"10-28 m stand-in), {stats['removed_clear']} removed for the plaza/keep-clear zones, "
          f"{stats['skipped_degenerate']} degenerate skipped; {len(data['roads'])} roads, {len(data['parks'])} parks; "
          f"nearest building to the origin {nearest:.1f} m. {data['meta']['license']}", flush=True)
    return stats["built"]
