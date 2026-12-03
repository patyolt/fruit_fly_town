#!/usr/bin/env python3
"""Generate scenes/town_test.json: one scene that uses every engine at once, and
scenes/town_test_rigid_fruit.json: the same with the squishy fruit (plum, apple) as rigid fruit.

    python3 scripts/make_test_town.py

- Water: the fountain basin of fft_fluid (scenes/fountain.json: basin at the origin, inner area
  1.6 m x 1.6 m, water 0.3 m deep, fountain jet 2.5 m/s, drain open).
- Into the water: a wooden box (floats), a plank (floats, tilted on entry), a stone (sinks), a
  rigid fruit (floats) and a squishy plum (FEM, floats, squashes on impact), dropped from
  different heights so they arrive one after another.
- Beside the fountain (x = 3 m): a two-storey building of posts and floor slabs, and a squishy
  apple (FEM) on the ground in front of it.
- After about 3 s a stone ball thrown from 20 m away hits the building, and a block thrown up
  from above it falls onto its roof.
- Four flies (two drifters, two thrusters) start around the scene and go for the fruit, in the
  water and outside it; biting shrinks the fruit (the soft ones shrink their mesh) until eaten.
Projectiles are aimed with the ballistic formula v = (dx / T, dy / T, (dz + g T^2 / 2) / T) so they
reach their target at time T. Stacked parts sit 0.1 mm into each other (the solver's resting
overlap), so the building starts at rest.
"""
import json
import math
import pathlib

G = 9.81
SLOP = 1e-4
ROOT = pathlib.Path(__file__).resolve().parent.parent


def box(id, centre, size, density, material, rotation=(1, 0, 0, 0), velocity=(0, 0, 0), angular=(0, 0, 0)):
    return {"id": id, "kind": "rigid", "shape": "box", "material": material, "position": [round(c, 6) for c in centre],
            "rotation": [round(q, 6) for q in rotation], "size": size, "mass": round(density * size[0] * size[1] * size[2], 3),
            "velocity": [round(v, 6) for v in velocity], "angular_velocity": list(angular)}


def ball(id, centre, radius, density, material, kind="rigid", velocity=(0, 0, 0)):
    return {"id": id, "kind": kind, "shape": "sphere", "material": material, "position": [round(c, 6) for c in centre],
            "radius": radius, "mass": round(density * 4 / 3 * math.pi * radius ** 3, 3),
            "velocity": [round(v, 6) for v in velocity]}


def aimed(start, target, T):
    return [(target[0] - start[0]) / T, (target[1] - start[1]) / T, (target[2] - start[2] + G * T * T / 2) / T]


def building(x, y, out):
    """Two storeys: four posts per storey carrying a floor slab, a small brick parapet on top."""
    post, height, slab = 0.12, 0.6, [1.2, 1.2, 0.08]
    z = 0.0
    for storey in range(2):
        for i, (sx, sy) in enumerate([(-1, -1), (1, -1), (-1, 1), (1, 1)]):
            px, py = x + sx * (slab[0] / 2 - post / 2), y + sy * (slab[1] / 2 - post / 2)
            out.append(box(f"house-{storey}-post-{i + 1}", [px, py, z + height / 2 - SLOP], [post, post, height], 700, "wood"))
        z += height - 2 * SLOP
        out.append(box(f"house-{storey}-floor", [x, y, z + slab[2] / 2 - SLOP], slab, 700, "wood"))
        z += slab[2] - 2 * SLOP
    brick = [0.3, 0.15, 0.15]
    for i in range(4):
        out.append(box(f"house-parapet-{i + 1}", [x - 0.45 + i * 0.3, y - 0.5, z + brick[2] / 2 - SLOP], brick, 1800, "stone"))
    return z


def scene(soft):
    """soft: the plum and the apple are squishy (FEM); otherwise rigid fruit of the same size and density."""
    bodies = []
    # Into the water (basin inner area |x|, |y| < 0.8, water surface ~0.45 m, nozzle at the centre).
    s, c = math.sin(math.radians(25) / 2), math.cos(math.radians(25) / 2)
    bodies.append(box("crate", [0.45, -0.35, 1.0], [0.3, 0.3, 0.16], 500, "wood"))
    bodies.append(box("plank", [-0.4, 0.35, 2.5], [0.5, 0.12, 0.05], 600, "wood", rotation=(c, s, 0, 0)))
    bodies.append(ball("stone", [0.35, 0.45, 4.0], 0.1, 2500, "stone"))
    bodies.append(ball("pear", [-0.45, -0.4, 1.6], 0.1, 600, "fruit_rigid", kind="fruit"))
    bodies.append(ball("plum", [0.0, -0.45, 1.3], 0.12, 700, "plum_flesh" if soft else "plum_rigid", kind="fruit"))

    # Beside the fountain: a building, a squishy apple on the ground in front of it.
    hx, hy = 3.0, 0.0
    roof = building(hx, hy, bodies)
    bodies.append(ball("apple", [2.0, 1.2, 0.1], 0.1, 800, "apple_flesh" if soft else "apple_rigid", kind="fruit"))

    # After ~3 s: a ball thrown at the building's first storey, a block falling on the roof.
    start, T = [hx + 20.0, hy + 1.0, 1.0], 3.0
    bodies.append(ball("cannonball", start, 0.15, 2500, "stone", velocity=aimed(start, [hx + 0.6, hy, 0.4], T)))
    drop = [hx - 0.2, hy + 0.2, roof + 6.0]
    v_up = 7.0  # thrown up first, so it lands on the roof at about 3.2 s
    bodies.append(box("falling-block", drop, [0.4, 0.4, 0.2], 2000, "stone", velocity=(0, 0, v_up), angular=(0.6, 0.3, 0)))

    # Flies around the scene.
    flies = [("drifter-north", "drifter", [-2.0, 3.0, 0.8]), ("drifter-house", "drifter", [4.5, 2.0, 1.2]),
             ("thruster-south", "thruster", [0.5, -3.5, 0.6]), ("thruster-west", "thruster", [-3.5, -1.0, 1.0])]
    for name, kind, p in flies:
        bodies.append({"id": name, "kind": "fly", "shape": "sphere", "fly_type": kind, "position": p, "radius": 0.05,
                       "mass": 0.05, "friction": 0.3, "static_friction": 0.4, "restitution": 0.2})

    materials = {
        "ground_mat": {"type": "RIGID", "density": 2000.0, "friction": 0.5, "static_friction": 0.7, "restitution": 0.1,
                       "rolling_resistance": 0.05},
        "wood": {"type": "RIGID", "density": 600.0, "friction": 0.4, "static_friction": 0.6, "restitution": 0.1},
        "stone": {"type": "RIGID", "density": 2500.0, "friction": 0.5, "static_friction": 0.7, "restitution": 0.2,
                  "rolling_resistance": 0.02},
        "fruit_rigid": {"type": "RIGID", "density": 600.0, "friction": 0.3, "static_friction": 0.5, "restitution": 0.3,
                        "rolling_resistance": 0.05},
    }
    if soft:
        materials["plum_flesh"] = {"type": "DEFORMABLE", "density": 700.0, "youngs_modulus": 1.0e5, "poisson_ratio": 0.3,
                                   "damping": 0.005, "friction": 0.5}
        materials["apple_flesh"] = {"type": "DEFORMABLE", "density": 800.0, "youngs_modulus": 3.0e5, "poisson_ratio": 0.3,
                                    "damping": 0.005, "friction": 0.5}
    else:
        materials["plum_rigid"] = {"type": "RIGID", "density": 700.0, "friction": 0.3, "static_friction": 0.5,
                                   "restitution": 0.3, "rolling_resistance": 0.05}
        materials["apple_rigid"] = {"type": "RIGID", "density": 800.0, "friction": 0.3, "static_friction": 0.5,
                                    "restitution": 0.3, "rolling_resistance": 0.05}
    return {
        "schema_version": 1,
        "description": "Test of everything at once (scripts/make_test_town.py): fountain water with rigid bodies, " +
                       ("squishy (FEM) fruit" if soft else "rigid fruit only (no FEM)") +
                       ", a building hit by a thrown ball and a falling block, flies after the fruit.",
        "settings": {"frames": 361, "fps": 30, "timestep": 1 / 240, "gravity": [0, 0, -G], "ground_z": 0.0,
                     "solver_iterations": 10, "ground_material": "ground_mat", "sleeping": True, "enable_fly": True,
                     "enable_biting": True, "bite_rate": 0.02, "bite_distance": 0.15, "fruit_mesh_refinement": 1,
                     "fruit_mesh_layers": 3, "water_on_gpu": True},
        "physical_materials": materials,
        "water": "fountain.json",
        "bodies": bodies,
    }


def main():
    for name, soft in (("town_test.json", True), ("town_test_rigid_fruit.json", False)):
        out = ROOT / "scenes" / name
        data = scene(soft)
        out.write_text(json.dumps(data, indent=1) + "\n")
        print(f"{out.relative_to(ROOT)}: {len(data['bodies'])} bodies")


if __name__ == "__main__":
    main()
