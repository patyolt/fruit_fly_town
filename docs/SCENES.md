# Scene list

Every scene file in `scenes/`, the program that opens it and what to look for.
Run the commands from the project root. The [README](../README.md#what-to-run)
explains the programs and buttons, and the [user guide](USER_GUIDE.md) has the details.

There are two kinds of scene file, and each program reads only one kind.
**Editor scenes** describe bodies (bricks, fruit, flies), sometimes with water.
**Fluid scenes** describe a water basin, sometimes with spheres, a jet or spray.

Scenes in **bold** are the ones we recommend trying first.
"Length" is the simulated time. Water can take longer than that to compute.

## Editor scenes

Open one in the editor window and press **Play**:

```bash
build/dev/fft_app scenes/box_tower.json
```

Or compute it without a window and replay the folder it prints:

```bash
build/dev/fft_sim scenes/box_tower.json all
```

### Rigid bodies

| Scene | What it shows | Length |
|---|---|---|
| **`box_tower.json`** | A tower of six bricks stands still until a thrown ball hits it after about a second. | 4 s |
| `box_drop.json` | Boxes dropped flat, tilted and on an edge, a box that slides until friction stops it and a ball landing on a box. | 5 s |
| `contact_lab.json` | A fruit, a plank and a fly. This is what `fft_app` opens with no scene. | 3 s |
| `friction_ramp.json` | Bricks on a 20° ramp: one holds, one breaks loose, one keeps sliding. Compared with theory in [validation](validation/friction_ramp/). | 1.5 s |
| `impulse_lab.json` | Six collisions without gravity that have exact answers. Compared with theory in [validation](validation/impulse_lab/). | 1.5 s |
| `plank_drops.json` | 25 tilted, spinning planks bounce on the ground. Compared with theory in [validation](validation/plank_drops/). | 3 s |
| `tumble_lab.json` | Four planks spin without gravity. The one spinning about its middle axis flips over again and again. Compared with theory in [validation](validation/tumble_lab/). | 12 s |

### Towns made of planks

Towers, cabins, walls and portals knocked down by thrown balls. The four scenes
differ only in size and show how the rigid body solver copes with more bodies.

| Scene | What it shows | Length |
|---|---|---|
| `town_50.json` | 51 planks hit by a wrecking ball, a melon and a boulder. | 8 s |
| `town_100.json` | 100 planks, same three projectiles. | 8 s |
| `town_400.json` | 408 planks. Two districts are hit, six stay standing. | 8 s |
| `town_1600.json` | 1,581 planks. Four districts are hit, 27 stay standing. | 8 s |

### Flies

| Scene | What it shows | Length |
|---|---|---|
| **`fly_lab_open.json`** | Two flies with different steering eat an apple and a pear, then search in spirals for a plum they cannot see at first. | 30 s |
| `fly_lab_moving.json` | The same two flies chase fruit that bounces and rolls. | 12 s |
| `fly_lab_obstacles.json` | Six flies meet a brick wall, a plank tower and a fixed wall on the way to their fruit. They push, get stuck or climb over. | 15 s |

### Everything together

| Scene | What it shows | Length |
|---|---|---|
| **`town_test.json`** | One house, a fountain basin, soft fruit and four flies. A crate floats, a stone sinks, a soft plum squashes, the house falls and the flies bite. | 12 s |
| `town_test_rigid_fruit.json` | The same scene with rigid fruit instead of soft fruit, for comparison. | 12 s |

### Four rivers and the village

These scenes use the large terrain with four rivers and a lake. They have about
two million water particles or more, so compute them with `fft_sim` on an
NVIDIA GPU. Opening one in `fft_app` to look around is fine. **Leave it paused.**

| Scene | What it shows | Length | Cost on our laptop |
|---|---|---|---|
| **`four_rivers_village.json`** | **The main simulation.** Rivers, lake fountain, houses, market, brick towers, 21 flies and the super fruit. See [the full village](../README.md#the-full-village). | 63 s | about 6 h, 65 GB |
| **`four_rivers_spray_coarse.json`** | Water only, with spray: rivers, waterfall and lake fountain. The quickest way to see the [white spray cloud](../README.md#the-white-cloud-over-the-lake). Use `fluid` instead of `all`. | 8 s | 2 min 19 s, 6.9 GB |
| `four_rivers_spray_fine.json` | The same with finer water, as used in the village. Use `fluid` instead of `all`. | 8 s | about 19 min, 16 GB |
| `four_rivers.json` | An earlier stage: terrain, water, towers, fruit and 20 flies, without houses, roads or spray. | 10 s | not measured |
| `video/four_rivers_village_intro_run.json` | First part of the film: the flies wait while the water settles, then set off. See the [film guide](../scenes/video/README.md). | 22 s | about 40 min, 19 GB |
| `video/four_rivers_village_main_run.json` | Main part of the film: starts with the flies already moving. | 45 s | about 5 h, 46 GB |

The other JSON files in `scenes/video/` are camera and shot lists for the film, not scenes.

## Fluid scenes

Open one in the live water lab and press **Play**:

```bash
build/dev/fft_fluid scenes/float.json
```

These scenes have no fixed length. The water keeps running until you press **Pause**.
To save a run for replay and Blender instead, start `build/dev/fft_fluid_render`,
pick the scene in the **Scene** menu and click **Simulate**.

| Scene | What it shows |
|---|---|
| **`float.json`** | Three spheres dropped into a full basin. Two float at different heights, the densest sinks. |
| `fountain.json` | A basin with a fountain. Drained water is pumped back up, so the amount of water stays the same. This is what `fft_fluid` opens with no scene. |
| `splash.json` | A sphere is driven into the pool. The wave rocks a second, floating sphere. |
| `fountain_ball_h10.json`, `fountain_ball_h07.json`, `fountain_ball_h05.json` | A floating ball beside a large jet, at three particle sizes (0.10, 0.07 and 0.05 m). Smaller particles look better and cost more. |
| `fountain_ball_top.json` | A light ball dropped straight onto a strong jet. The jet catches it and pushes it back up before it slides off. |
| **`fountain_spray.json`** | A 4 m/s jet that breaks into droplets, drawn as small white points. A coarse test with few droplets. |
| `waterfall_spray.json` | A small waterfall (1.4 m) into a pool, with spray. |
| `waterfall_tall_spray.json` | A taller waterfall (2.8 m) that hits the pool faster and makes more spray. |
| `deform_basin.json` | A basin of still water for the soft fruit lab. Open it with `build/dev/fft_deform_fluid`, which adds a soft fruit above the pool. |

## Programs that take no scene file

| Program | What it does |
|---|---|
| `build/dev/fft_deform` | Soft ball lab. A ball drops, flattens and bounces. Click **Drop weight on the ball** to squash it. |
| `build/dev/fft_spray_study` | Runs the [spray experiments](validation/spray_drag/README.md) without a window and prints tables. Built by `bash scripts/build.sh`. |
| `build/dev/fft_app --replay RUN` | Replays a saved run folder without computing the physics. |
| `build/dev/fft_surface RUN` | Builds the water surface of a saved run for Blender. |

## The wrong program for a scene

A fluid lab given an editor scene stops with a missing `basin` error.
The editor or `fft_sim` given a fluid scene usually stops with a missing `bodies` error.
The fluid scenes that contain spheres (`float.json`, `splash.json` and the
`fountain_ball` scenes) are the exception. They load, but only the spheres appear,
without the basin or the water.
