"""
ISAAC PORT: a simple procedural city for Isaac Sim. Static scenery only: no effect on the MPC, the coordination,
the controllers or the vehicle models.

Layout (meters, z up, ground top at z = 0):
  * a street grid with centrelines every `pitch` m along x and y (x = 0 and y = 0 are avenues),
  * the city blocks between the streets, each with 1-4 box buildings of random height (fixed seed, so it is
    the same city every run),
  * a clear circular plaza of radius `plaza_radius` around the origin (default 5.5 m: the circles scenario has
    radius <= 3.9 m), with buildings all around it, including in the 4 blocks next to the origin,
  * no building footprint may come within `keep_clear` (list of (x, y, radius)) or the plaza; such buildings are left out.
Buildings and the ground have collision shapes (static). Note: the faithful-port drones (IsaacMultirotorFleet) have
no collision shapes, so they would fly through a building. The Pegasus Iris has collision shapes.
"""
import numpy as np


def build_city(stage, extent=42.0, pitch=14.0, street=4.0, seed=0, keep_clear=(), plaza_radius=5.5, root="/World/City"):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    rng = np.random.default_rng(seed)
    UsdGeom.Xform.Define(stage, root)

    def material(name, rgb, rough=0.8):
        path = f"{root}/Looks/{name}"
        mat = UsdShade.Material.Define(stage, path)
        sh = UsdShade.Shader.Define(stage, path + "/shader")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        return mat

    asphalt = material("asphalt", (0.05, 0.05, 0.055))
    sidewalk = material("sidewalk", (0.35, 0.35, 0.33))
    grass = material("grass", (0.08, 0.30, 0.06))
    marking = material("marking", (0.85, 0.85, 0.80))
    facades = [material(f"facade{k}", c, 0.6) for k, c in enumerate(
        [(0.55, 0.50, 0.44), (0.32, 0.40, 0.50), (0.62, 0.42, 0.30), (0.40, 0.42, 0.45), (0.70, 0.66, 0.58)])]
    roof = material("roof", (0.15, 0.15, 0.17))
    count = {"n": 0}

    def box(name, center, size, mat, collide=True):
        c = UsdGeom.Cube.Define(stage, f"{root}/{name}")
        c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center]))
        c.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in size]))
        UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
        if collide:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        count["n"] += 1
        return c

    L = 2 * extent
    box("ground", (0, 0, -0.05), (L, L, 0.1), asphalt)                       # streets = the ground itself
    lines = np.arange(-extent, extent + 1e-6, pitch)                          # street centrelines
    for k, s in enumerate(lines):                                             # centre markings (visual only)
        box(f"mark_x{k}", (0, s, 0.005), (L, 0.15, 0.01), marking, collide=False)
        box(f"mark_y{k}", (s, 0, 0.005), (0.15, L, 0.01), marking, collide=False)

    clear = list(keep_clear) + [(0.0, 0.0, plaza_radius)]

    def overlaps_clear(x0, x1, y0, y1):
        for (cx, cy, r) in clear:
            px, py = np.clip(cx, x0, x1), np.clip(cy, y0, y1)
            if np.hypot(px - cx, py - cy) < r:
                return True
        return False

    n_buildings = 0
    for i in range(len(lines) - 1):
        for j in range(len(lines) - 1):
            x0, x1 = lines[i] + street / 2, lines[i + 1] - street / 2
            y0, y1 = lines[j] + street / 2, lines[j + 1] - street / 2
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            near_clear = overlaps_clear(x0, x1, y0, y1)
            # block pad slightly raised: paved, with grass where the block touches the plaza / a clear zone
            box(f"block_{i}_{j}", (cx, cy, 0.075), (x1 - x0, y1 - y0, 0.15), grass if near_clear else sidewalk)
            # 1, 2 or 4 buildings per block, set back 1 m from the kerb (always 4 when the block touches a clear zone,
            # so the buildings away from it can stay)
            inner = (x0 + 1.0, x1 - 1.0, y0 + 1.0, y1 - 1.0)
            split = rng.choice([1, 2, 4], p=[0.35, 0.35, 0.30])
            if near_clear:
                split = 4
            cells = []
            if split == 1:
                cells = [inner]
            elif split == 2:
                xm = (inner[0] + inner[1]) / 2
                cells = [(inner[0], xm - 0.5, inner[2], inner[3]), (xm + 0.5, inner[1], inner[2], inner[3])]
            else:
                xm, ym = (inner[0] + inner[1]) / 2, (inner[2] + inner[3]) / 2
                cells = [(inner[0], xm - 0.5, inner[2], ym - 0.5), (xm + 0.5, inner[1], inner[2], ym - 0.5),
                         (inner[0], xm - 0.5, ym + 0.5, inner[3]), (xm + 0.5, inner[1], ym + 0.5, inner[3])]
            for k, (a0, a1, b0, b1) in enumerate(cells):
                if overlaps_clear(a0, a1, b0, b1):
                    continue
                dist = np.hypot(cx, cy)
                h = float(rng.uniform(6, 14) + rng.uniform(0, 16) * np.exp(-dist / 30))   # taller towards the centre
                mat = facades[int(rng.integers(len(facades)))]
                box(f"bld_{i}_{j}_{k}", ((a0 + a1) / 2, (b0 + b1) / 2, 0.15 + h / 2), (a1 - a0, b1 - b0, h), mat)
                box(f"roof_{i}_{j}_{k}", ((a0 + a1) / 2, (b0 + b1) / 2, 0.15 + h + 0.15),
                    (a1 - a0 - 0.6, b1 - b0 - 0.6, 0.3), roof)
                n_buildings += 1
    print(f"[city] {n_buildings} buildings, {count['n']} prims, extent +/-{extent} m, street pitch {pitch} m, "
          f"clear plaza r={plaza_radius} m at the origin, {len(keep_clear)} keep-clear zones, seed {seed}", flush=True)
    return n_buildings


def build_environment(name, stage, **kwargs):
    if name in (None, "", "none"):
        return None
    if name == "city":
        return build_city(stage, **kwargs)
    if name.startswith("osm_"):
        from rotorpy.isaac_envs.osm_city import build_osm_city
        return build_osm_city(stage, name[len("osm_"):], **kwargs)
    raise ValueError(f"unknown environment '{name}' (available: city, osm_<name> for data/osm_<name>.json)")
