# Why RoboGL exists: the research gap

*Written December 2026. This is a targeted search, not a systematic review. The section on limits at the end says what that means.*

## The question

Can one language let a person with basic robotics knowledge describe a robot, program it, and find out **whether it would really work**, before buying parts?

## What the literature says is broken

**Describing a robot is error-prone and unchecked.** URDF is the common format for robot bodies. In a survey of its users, 65% of the people who answered the question on improvements asked for better validation tools, and tooling and debugging was the most painful category [1]. A follow-up reports that about a quarter of respondents had met robot files with wrong forward kinematics [2].

**Units go wrong in robot code.** A study of 5.9 million lines of ROS C++ found dimensional inconsistencies in about 6% of 3,484 repositories, and its authors consider that an underestimate [3]. Mixing up linear and angular speed is one of the patterns later work describes [4].

**Simulators are hard to trust as tests.** In a survey of 82 robotics developers, 85% had used simulation for testing. Among the ten challenges the authors identify are results that differ from run to run, the gap to reality, setup effort, and hand-written robot descriptions [5].

**Behaviour, body and proof live in different languages.** A widely cited survey classified 137 domain-specific languages for robotics [6]. According to a later review, most of them capture architecture or serve mature subfields [7].

## The closest existing work

| Work | What it brings together | What it leaves open, as far as its paper says |
|---|---|---|
| **MobileDSL** (Nov 2026) [8] | Structure, world, task and evaluation of mobile robots in one compiled language. The nearest neighbour to RoboGL | No checking of units, motor torque or electrical limits is described. Requirements are minimum and maximum bounds. It uses an existing simulator. Its benchmark tests authoring by AI agents |
| **RoboSim / RoboStar** [9] | Robot platform and software models with a mathematical semantics that allows proof | A diagram notation in an Eclipse-based tool. Verification uses process algebra and model checking, a high entry bar for beginners |
| **RDUA DSL** (Dec 2026) [10] | Modules, connections and mount of modular arms, compiled to MuJoCo | Written for coding agents that search for designs |
| **Robodimm** (2026) [11] | Actuator sizing from inverse dynamics, in a web interface | A separate sizing tool and not a language. We could read only its abstract |
| **Specola** (Oct 2026) [12] | Signal temporal logic claims about simulated robots | Works on a robot and simulator that are described elsewhere |

Each idea in RoboGL has a precedent. We did not find one language that joins them.

## The gap

> We found no robot language in which **buildability is part of the type system**: where the compiler rejects a robot because its shoulder servo is too weak or its regulator is missing, just as it rejects a missing bracket, and where the same file goes on to state and test what the robot should do.

RoboGL is an attempt to fill it. It makes five design claims, each of which can be tested:

1. **Buildability is checked at compile time.** Holding torque in the worst pose, wiring, supply current, tipping, traction and tube strength are compiler errors. See `src/model/preflight.ts`.
2. **Truth and measurement have different types.** A simulator knows where everything is, and a robot does not. The compiler tracks which values a real sensor could provide and warns when a behavior depends on one that no sensor gives. We have not seen this distinction in the languages above.
3. **Angle is a dimension, with one exception.** Radians per second cannot be used as metres per second, but arc length still works. This catches the wheel-speed mistake without asking beginners to write conversions.
4. **The robot's belief is separate from the world.** A stress test changes the world, while the behavior keeps calculating with the numbers in the program, as a real controller would.
5. **A run is reproducible to the last bit.** The engine uses only operations that IEEE 754 defines exactly, and its own sine and cosine. A receipt lets somebody else confirm that they got the same run.

## What has been measured

Everything here can be repeated with the scripts in `research/`.

### The engine solves the right equations

Compared with MuJoCo 4.2.0 (`research/mujoco/`):

| Test | Result |
|---|---|
| Mass matrix, six robots, 100 random states each | largest relative difference below 1e-12 |
| Gravity and Coriolis forces, same states | largest relative difference below 1e-11 |
| Unpowered arm falling, until a joint hits its end stop at 0.64 s | difference below 0.0001 degrees |
| The same after the end stop, where the two contact models differ | up to 2.3 degrees |
| Box sliding to rest | 40.69 cm here, 40.72 cm in MuJoCo, 40.79 cm in theory |

So free motion agrees almost exactly, while contacts agree to millimetres or centimetres because the two engines model them differently. The test suite also checks pendulum period, friction angle, rolling, bouncing and stacking against theory.

### Planted mistakes

We planted 18 beginner mistakes, one at a time, in two working robots (`research/mistakes/`). Where the mistake can be expressed in URDF, the same wrong robot was loaded by MuJoCo.

| # | Planted mistake | RoboGL | Same robot as URDF, loaded by MuJoCo |
|---|---|---|---|
| 1 | Mass typed in grams without a unit | error T102 | accepted |
| 2 | Joint limits typed in degrees without a unit | error T102 | accepted |
| 3 | Length typed in millimetres without a unit | error T102 | accepted |
| 4 | Driving speed given to a motor that wants turning speed | error T101 | no place for it |
| 5 | Shoulder servo far too weak | error B301 | accepted |
| 6 | No battery | error B303 | no place for it |
| 7 | 6 V servo wired to 12 V | error B304 | no place for it |
| 8 | Battery cannot deliver the current | error B305 | no place for it |
| 9 | Arm on a base so light and narrow that it falls over | error B306 | accepted |
| 10 | Link too thin for the load | error B308 | accepted |
| 11 | Two wheels and no caster | error B311 | accepted |
| 12 | Casters as low as the wheels | warning B312 | accepted |
| 13 | Target farther away than the arm can reach | error B309 when run | no place for it |
| 14 | Behaviour reads a position no sensor measures | warning S201 | no place for it |
| 15 | Driving a distance with motors that cannot measure it | error S203 | no place for it |
| 16 | Joint limits written backwards | error T106 | accepted |
| 17 | Two parts with the same name | error T107 | **rejected** |
| 18 | Negative mass | error T106 | **rejected** |

RoboGL reported 17 of 18 before anything ran and the last one when it ran. URDF can express 11 of them, and the loader rejected 2. This shows **coverage, not a benchmark result**: the author of RoboGL chose the mistakes, and a URDF loader was never meant to judge motors. The point is that a beginner who uses these formats gets no warning.

### The time step decides nothing

`robogl verify --converge` runs a check with physics 1, 2 and 4 times as fine while the robot keeps thinking at the same rate. The first time it ran, it found two errors in our own engine that no comparison with theory had shown:

- **Fingers sank 3 mm into a can** that is taller than their pads, because contacts at the edge of a pad were dropped once the surfaces overlapped. The fetch example passed at the normal step and failed at a quarter of it. The contact between a cylinder and a box is now computed from the axis of the cylinder, and fingers stop at the surface to within 0.02 mm.
- **Motors in motion looked twice as loaded as they were.** Their target stood still between two ticks of the controller, so the motor pulled in small jerks. In the pick-and-place example the highest shoulder load fell from 53% to 26%, and no longer depends on the step.

After both repairs, all nine examples keep their verdict, and no claim comes close to being decided by the step.

### Finding the cause of a failure

See [From engine to paper](PAPER.md#done-finding-the-cause-robogl-why).

### Reproducibility

Receipts for the nine example programs are stored in `examples/receipts/`. The [continuous integration run](../.github/workflows/ci.yml) replays them on Linux and Windows (x64) and macOS (ARM), with three versions of Node.js, and fails if a single bit differs.

## Limits

- **No user study yet.** That RoboGL helps beginners is a hypothesis. This is the most important missing piece.
- **No real robot yet.** The engine agrees with another engine and with theory. Nobody has yet compared a RoboGL prediction with hardware.
- **The search was targeted.** It covered robot languages, description formats, units, simulation testing and co-design with about a dozen queries. A systematic review could find work we missed.
- **A cause is one number or one part.** `robogl why` cannot repair a missing or misplaced statement, or two mistakes at once.
- **The checks are simplified.** Joint checks are static. Motors follow a straight torque-speed line and do not heat up. Tubes are treated as simple beams. Part numbers come from datasheets, and entries marked "typical" were not checked against a manufacturer's page.
- **What the engine cannot do:** closed chains, soft bodies, fluids, contact between two parts of the same robot, and camera images. A `Camera` reports positions, not pixels.

## Next steps towards a paper

[From engine to paper](PAPER.md) has the full list. The studies it needs:

1. A study with 20 to 30 beginners: build and repair a robot in RoboGL and with URDF plus Python, and compare time, errors found and success.
2. Build Arm-1, then compare predicted and measured sag, current and success rate.
3. Collect mistakes from public repositories and forums, so that somebody other than the author picks them.
4. Measure how often published robot behaviors depend on simulator-only values.

## Sources

1. Tola and Corke, *Understanding URDF: A Survey Based on User Experience*, 2023. <https://arxiv.org/abs/2302.13442>
2. Tola, *Enabling Digitalization in Modular Robotic Systems Integration*, 2024. <https://arxiv.org/abs/2401.02227>
3. Ore, Detweiler and Elbaum, *Dimensional Inconsistencies in Code and ROS Messages: a Study of 5.9M Lines of Code*, 2017. <https://par.nsf.gov/servlets/purl/10059720>
4. Canelas and others, *Is it a Bug? Understanding Physical Unit Mismatches in Robot Software*, ICRA 2024. <https://doi.org/10.1109/icra57147.2024.10611413>
5. Afzal, Katz, Le Goues and Timperley, *A Study on the Challenges of Using Robotics Simulators for Testing*, 2020. <https://arxiv.org/abs/2004.07368>
6. Nordmann, Hochgeschwender, Wigand and Wrede, *A Survey on Domain-Specific Modeling and Languages in Robotics*, 2016. <https://www.researchgate.net/publication/305695464>
7. Luckcuck and others, *Formal Specification and Verification of Autonomous Robotic Systems: A Survey*, 2018. <https://arxiv.org/abs/1807.00048>
8. *MobileCopilot: A Domain-Specific Language Framework for Agentic Mobile Robot Design*, 2026. <https://arxiv.org/abs/2611.38523>
9. *Diagrammatic physical robot models*, Software and Systems Modeling, 2025. <https://link.springer.com/article/10.1007/s10270-025-01270-9>
10. *Robot Design-and-Use Agent*, 2026. <https://rdu-agent.github.io/>
11. *Robodimm: A Physics-Grounded Framework for Automated Actuator Sizing in Scalable Modular Robots*, 2026. <https://arxiv.org/abs/2603.06864>
12. *Specola: A Tool for Specification Driven Robot Evaluation*, 2026. <https://arxiv.org/abs/2610.35730>
