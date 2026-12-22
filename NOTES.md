# Simulation notes

The project is complete, and the submitted film comes from full runs of the village.
These notes collect the limits we know of, the problems we solved along the way
and how we checked the results.

## Limits visible in the village

- **Fountain jets can launch light objects.** In the [main film run](docs/USER_GUIDE.md#the-village),
  a bridge plank at 40.0 s and a nearly eaten apple at 44.6 s reached 90–200 m/s
  as they crossed the jets. We did not find the cause.

- **Stray water flies over the valley.** At 43.2 s, particles shot out of the
  waterfall at about 50 m/s, just after spray drops merged into a parcel as heavy
  as 43 liquid particles. The cause remains uncertain. The
  [closing shot](scenes/video/README.md#stray-water-in-the-last-frames) hides
  the outliers in Blender, leaving them visible in replay.

- **Water can miss a body in a crowd.** At each step the [water solver](docs/USER_GUIDE.md#everything-together-water-soft-fruit-rigid-bodies-and-flies)
  takes up to 64 eligible rigid bodies, nearest the centre of the water region first.
  It [skips flies](src/model/SceneWater.cpp) entirely, so a fly can pass through
  water without making a splash.

- **Soft fruits can overlap.** Each fruit pushes back against rigid bodies and
  responds to water, but its [contact checks](src/model/SoftFruits.cpp) skip other
  soft fruit. Coupled scenes use the [implicit solver](docs/USER_GUIDE.md#how-the-deformable-solver-works)
  for these fruits, while the labs also offer an alternative called TLED.

## What to watch for in smaller scenes

- **An empty basin in Blender.** The scene importer draws water only on the
  four-rivers terrain. Use Polyscope to see the water in a [small town replay](docs/USER_GUIDE.md#everything-together-water-soft-fruit-rigid-bodies-and-flies)
  or `fft_fluid_render` for a standalone fluid run.

- **A thin film under a sunken fruit.** In the [sinking test](tests/test_deformable_fluid.cpp),
  the dense fruit came to rest with a 22 mm gap above the floor on the CPU.
  That gap is smaller than half the 50 mm particle spacing, so the test cannot
  tell us how the last film of water drains.

- **Drops can weigh a fruit down.** Water lodged between the points representing
  the skin of a fruit, leaving 79% submerged where buoyancy predicts 70%.
  With a water smoothing radius of 5 cm, raising [fruit particle density](docs/USER_GUIDE.md#fruit-particle-density)
  from 1 to 1.5 removed all 29 trapped drops and restored the expected depth.

- **Water depends on the timestep.** The [fluid labs](docs/USER_GUIDE.md#timestep-in-the-labs)
  default to 240 steps per second and four density corrections per step. At 120
  steps per second, try eight corrections. We tested [particle attraction](docs/USER_GUIDE.md#sticky-water-and-cohesion)
  at 240–600 steps per second. At 960 with four corrections and a 10 cm smoothing
  radius, mean water density fell 6% below target.

- **Very thin jets break up inconsistently.** In the [jet experiment](docs/validation/spray_drag/README.md#stretched-jet-the-timestep-dependence-comes-from-pbf-cohesion),
  a jet just three particles across turned entirely to spray at 240 steps per
  second on the CPU, but only 39% did at 480. With five or seven particles
  across, at most 6.5% became spray in the same tests.

## Problems we solved

- **Sticky water.** Taking smaller steps applied the pull between particles more
  often, until a fountain jet sagged into a blob. Above 240 steps per second we
  [weaken that pull](docs/USER_GUIDE.md#sticky-water-and-cohesion) while keeping
  the correction for compression intact. At 480 the pull is one eighth as strong.

- **The basin seemed to shrink.** One escaping drop could make Polyscope rescale
  the whole checkerboard and zoom range. The [fluid viewers](docs/USER_GUIDE.md#water-that-leaves-the-basin)
  now set the view bounds from the initial scene.

- **A tumbling plank never flipped.** The old solver held angular velocity constant,
  so it missed the flips of a plank spinning close to its middle axis.
  The [rotation solver](docs/RIGID_BODY.md#21-free-rotation-torque-free-tumbling)
  now conserves angular momentum and lets angular velocity change as the plank turns.

- **A plank landing evenly on an edge drifted sideways.** Handling one corner
  first gave friction a preferred direction. We now [solve contacts on the same pair together](docs/RIGID_BODY.md#47-contact-points-of-one-body-pair-solved-together).
  In the thick plank test, sideways drift over three seconds fell from 51 mm to 0.23 mm.

- **A hovering fly climbed.** The old thrust calculation counted a whole interval
  of free fall and missed the rise during the flap. Accounting for [both parts of
  the hop](docs/FLIES.md#6-the-thruster-flaps) reduced the default hovering thrust
  from 3.5 to 2.78 times the fly's weight.

- **Surface tension gave particles a sudden kick.** As two particles moved
  closer together, the estimated surface curvature could grow without limit.
  We cap it at the curvature of a sphere containing one particle's volume.
  In the [CPU pair test](docs/validation/spray_drag/curvature_cpu.md#sparse-clusters-025-s-maxima-over-sides-00005-1-spacing),
  the largest kick fell from 4.78 to 0.00073 m/s.

- **Spray bounced when it rejoined the water.** A tiny drop became a larger liquid
  particle partly inside the floor, and pushing it out on the next step launched it
  at 5.5 m/s. We now [place it clear of the surface](docs/validation/spray_drag/README.md#spray-rejoining-on-the-ground-bouncing-particles-fixed)
  immediately, keeping its velocity. This covers the ground, terrain and basin
  walls, but a drop on a moving body can still have the same problem.

## How we checked it

After a [development build](docs/SETUP.md#run-the-tests), run
`ctest --preset dev -V -R '^(town|deformable_fluid)$'` to see the town and
buoyancy measurements. The [rigid body comparisons](docs/RIGID_BODY.md#7-validation)
use separate scenes with known mathematical solutions.

- **All four systems together.** The [test suite](docs/SETUP.md#run-the-tests)
  runs the [first four seconds of the small town](tests/test_town.cpp). It checks
  that a crate floats, a stone sinks, a plum squashes, a house collapses and flies
  bite an apple.

- **Buoyancy.** The [CPU test](tests/test_deformable_fluid.cpp) measured 122.5 N
  of lift on a submerged soft sphere against 121.1 N for the weight of the displaced
  water. A freely floating fruit was less accurate, with 43% submerged in the
  default solver against the predicted 50%.

- **Free rotation.** We compared [five plank flips](docs/validation/tumble_lab/differences.md#middle-axis-plank-flip-times-m2-changes-sign)
  with the exact solution over 12 seconds. At 240 simulation steps per second,
  the largest timing error was 0.121 ms.

- **Impacts.** The [median error in rebound velocity](docs/validation/plank_drops/differences.md#statistics-by-impact-number)
  on the first bounce was 1.72% at 240 steps per second and 0.39% at 960.
  We excluded nearly simultaneous corner hits because the two models handle them
  differently, leaving 15 and 24 first impacts respectively.

## Possible extensions

None of these is needed to run the project. They are ways the limits above could be lifted.

- [Predicting contacts between steps](docs/RIGID_BODY.md#8-limitations-and-next-steps)
  would stop a small, fast body from crossing a thin obstacle unnoticed.
- Contacts between soft fruits, and between flies and water, would complete the coupling.
- Repeating the [jet experiment](docs/validation/spray_drag/README.md#stretched-jet-the-timestep-dependence-comes-from-pbf-cohesion)
  at a fixed jet width would show whether the amount of spray settles to one value.
