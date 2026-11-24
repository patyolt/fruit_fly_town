#!/usr/bin/env python3
"""Generate scenes/town_<N>.json: a small town of plank buildings that balls knock down.

    python3 scripts/make_town_scene.py 50     # ~50 planks  -> scenes/town_50.json
    python3 scripts/make_town_scene.py 100    # ~100 planks -> scenes/town_100.json
    python3 scripts/make_town_scene.py 800    # larger: a grid of 50-plank districts (front row shot at)

Buildings (along y, the balls come from -x):
  jenga   3 blocks per layer, each layer turned 90 degrees
  cabin   log cabin: 2 long logs per layer on opposite sides, layers turned 90 degrees (hollow)
  wall    running bond: bricks along x, every second row shifted by half a brick
  portal  two upright pillars and a lintel, stacked (left standing)
Projectiles are aimed with the ballistic formula v = (dx / T, dy / T, (dz + g T^2 / 2) / T) so
they hit their target point at time T. Layers are placed 0.1 mm into each other (the solver's
resting overlap), so the stacks start at rest.
"""
import json
import math
import pathlib
import sys

G = 9.81
SLOP = 1e-4
ROOT = pathlib.Path(__file__).resolve().parent.parent


def plank(id, centre, size, density, material, yaw=0.0):
    w = math.cos(yaw / 2)
    return {"id": id, "kind": "rigid", "shape": "box", "material": material,
            "position": [round(c, 6) for c in centre], "rotation": [round(w, 6), 0, 0, round(math.sin(yaw / 2), 6)],
            "size": size, "mass": round(density * size[0] * size[1] * size[2], 3)}


def layer_z(k, h, base=0.0):  # centre height of layer k (0 = bottom) of height h
    return base + (k + 0.5) * h - (k + 1) * SLOP


def jenga(x, y, layers, out, name="jenga"):
    L, W, H = 0.75, 0.25, 0.15
    for k in range(layers):
        for i in (-1, 0, 1):
            along_x = k % 2 == 0
            cx, cy = (x, y + i * W) if along_x else (x + i * W, y)
            out.append(plank(f"{name}-{k}-{i + 1}", [cx, cy, layer_z(k, H)], [L, W, H] if along_x else [W, L, H], 700, "wood"))


def cabin(x, y, layers, out):
    L, T = 1.2, 0.15
    off = (L - T) / 2 - 0.075  # logs sit 0.075 m in from the ends of the logs below
    for k in range(layers):
        for s in (-1, 1):
            if k % 2 == 0:
                out.append(plank(f"cabin-{k}-{s}", [x, y + s * off, layer_z(k, T)], [L, T, T], 700, "wood"))
            else:
                out.append(plank(f"cabin-{k}-{s}", [x + s * off, y, layer_z(k, T)], [T, L, T], 700, "wood"))


def wall(x, y, rows, out):
    L, W, H = 0.4, 0.2, 0.2
    for k in range(rows):
        n = 4 if k % 2 == 0 else 3
        for i in range(n):
            cy = y + (i - (n - 1) / 2) * L
            out.append(plank(f"wall-{k}-{i}", [x, cy, layer_z(k, H)], [W, L, H], 700, "wood"))


def portal(x, y, levels, out):
    P, PH, LL, LT = 0.2, 0.8, 1.2, 0.15  # pillar side and height, lintel length and thickness
    base = 0.0
    for k in range(levels):
        for s in (-1, 1):
            out.append(plank(f"portal-{k}-pillar{s}", [x, y + s * 0.45, base + PH / 2 - SLOP], [P, P, PH], 700, "wood"))
        base += PH - SLOP
        out.append(plank(f"portal-{k}-lintel", [x, y, base + LT / 2 - SLOP], [0.3, LL, LT], 700, "wood"))
        base += LT - SLOP


def projectile(id, kind, radius, mass, material, target, speed, t_hit, z0=0.5):
    """Thrown from -x at horizontal `speed` so that it reaches `target` at time t_hit."""
    start = [round(target[0] - speed * t_hit, 3), target[1], z0]
    dx = [t - s for s, t in zip(start, target)]
    v = [dx[0] / t_hit, dx[1] / t_hit, (dx[2] + 0.5 * G * t_hit * t_hit) / t_hit]
    return {"id": id, "kind": kind, "shape": "sphere", "material": material, "position": start,
            "radius": radius, "mass": mass, "velocity": [round(c, 4) for c in v]}


def district(big):
    """The buildings and projectiles of one town (50 or 100 planks); returns (bodies, planks)."""
    bodies = []
    jenga(0, -3.2, 10 if big else 6, bodies)
    cabin(0, -1.0, 12 if big else 8, bodies)
    wall(0, 1.2, 8 if big else 4, bodies)
    portal(0, 3.2, 2 if big else 1, bodies)
    if big: jenga(1.6, 1.2, 4, bodies, "jenga2")  # a second, shorter Jenga tower behind the wall
    planks = len(bodies)
    top = lambda prefix: max(b["position"][2] for b in bodies if b["id"].startswith(prefix))
    bodies.append(projectile("wrecking-ball", "rigid", 0.3, 80, "stone", [-0.5, -3.2, 0.6 * top("jenga")], 10, 0.8))
    bodies.append(projectile("melon", "fruit", 0.15, 6, "fruit", [-0.2, 1.3, 0.8 * top("wall")], 12, 1.1))
    bodies.append(projectile("boulder", "rigid", 0.25, 60, "stone", [-0.7, -1.0, 0.5 * top("cabin")], 9, 1.4))
    return bodies, planks


def main():
    target = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    if target <= 100:
        bodies, planks = district(target >= 100)
        hits = "a wrecking ball (0.8 s), a melon (1.1 s) and a boulder (1.4 s)"
    else:  # grid of 50-plank districts, 6 m apart in x (rows) and 9 m in y; only the front row is shot at
        count = max(2, round(target / 51))
        columns = max(2, math.ceil(math.sqrt(count / 2)))
        bodies, planks = [], 0
        for j in range(count):
            row, column = divmod(j, columns)
            block, n = district(False)
            planks += n
            for b in block[:n] + (block[n:] if row == 0 else []):
                b["id"] = f"d{j}-{b['id']}"
                b["position"] = [round(b["position"][0] + 6 * row, 6), round(b["position"][1] + 9 * column, 6), b["position"][2]]
                bodies.append(b)
        hits = f"balls thrown at the {columns} districts of the front row; the other {count - columns} stay standing"
    scene = {
        "description": f"Fruit Fly Town test: {planks} planks in Jenga towers, log cabins, brick walls and portals, "
                       f"knocked down by {hits}. Generated by scripts/make_town_scene.py {target}.",
        "schema_version": 1,
        "settings": {"frames": 241, "fps": 30, "timestep": 1 / 240, "gravity": [0, 0, -G], "ground_z": 0.0,
                     "solver_iterations": 10, "ground_material": "ground_mat", "sleeping": True, "enable_fly": False,
                     "enable_biting": False, "fly_force": 2.0, "bite_rate": 0.06, "bite_distance": 0.15},
        "physical_materials": {
            "wood": {"type": "RIGID", "density": 700.0, "friction": 0.4, "static_friction": 0.6, "restitution": 0.1},
            "stone": {"type": "RIGID", "density": 2500.0, "friction": 0.5, "static_friction": 0.7, "restitution": 0.3,
                      "rolling_resistance": 0.02},
            "fruit": {"type": "RIGID", "density": 900.0, "friction": 0.3, "static_friction": 0.5, "restitution": 0.5,
                      "rolling_resistance": 0.05},
            "ground_mat": {"type": "RIGID", "density": 2000.0, "friction": 0.5, "static_friction": 0.7, "restitution": 0.1,
                           "rolling_resistance": 0.05},
        },
        "bodies": bodies,
    }
    path = ROOT / "scenes" / f"town_{target}.json"
    path.write_text(json.dumps(scene, indent=2) + "\n")
    print(f"{path.relative_to(ROOT)}: {planks} planks, {len(bodies) - planks} projectiles")


if __name__ == "__main__":
    main()
