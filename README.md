# RoboGL

**One language for a robot's body, its behavior, its control panel, and the proof that it works.**

![RoboGL Studio: the program on the left, Arm-1 on a cutting mat in the middle, and live controls on the right](docs/img/studio.png)

You describe a robot from real parts. The compiler tells you if a servo is too weak, a regulator is missing or the thing will fall over. Then the built-in physics engine runs it, and your own claims decide whether it passed.

```robogl
robot Lifter {
  payload: 50g
  Block base {
    size: 10cm; mass: 1kg; anchored: yes
    ST3215 shoulder {
      axis: side; range: -90deg..90deg
      Tube arm { length: 20cm
        RobotHand hand
      }
    }
  }
  Bench12V supply
}

scene Desk { Lifter bot }

behavior nod {
  turn bot.shoulder to 70deg over 1s
  turn bot.shoulder to 0deg over 1s
}

verify "it nods without straining" {
  run nod
  eventually bot.shoulder.angle > 65deg
  always bot.shoulder.load < 40%
}
```

Change `ST3215` to `MG90S`, and it no longer compiles:

```
error B304 "shoulder" (MG90S) accepts 4.8V to 6V, and no supply here gives that. There is supply (12V).
     = Add a regulator: Regulator power6 { output: 6V; max_current: 8A }
```

Put that regulator on the base, and you find the next problem, still without running anything:

```
error B301 "shoulder" needs 0.392Nm to hold its worst pose with the 50g payload, but MG90S stalls at 0.216Nm.
     = Use a stronger part, shorten what hangs on it, or lower the payload. It should have about 1.19Nm of stall torque.
```

## Start

You need [Node.js](https://nodejs.org) 20 or later.

```sh
git clone https://github.com/suptoo/robogl
cd robogl
npm install
npm run studio          # the visual editor, at http://localhost:5173
```

Or use the command line:

```sh
npm link                                   # makes the `robogl` command available
robogl new mybot                           # start from an example
robogl check mybot.rgl                     # units, wiring, strength, balance
robogl verify mybot.rgl                    # run every claim and stress test
robogl explain B301                        # what a message means and why it matters
```

## Six robots to start from

![Arm-1, AMR-2, Rover-4, Balance-2, Quad-8 and Mate-6 at work](docs/img/robots.png)

| | |
|---|---|
| `Arm1` | desk-top arm with five joints, a hand and a camera |
| `Amr2` | two-wheeled mobile robot with lidar, encoders and gyro |
| `Rover4` | four-wheel car from kit parts, with a distance sensor |
| `Balance2` | falls over unless its program catches it 200 times a second |
| `Quad8` | four-legged walker |
| `Mate6` | a mobile base that carries an arm |

Make one your own in a few lines:

```
robot MyArm: Arm1 {
  upper.length: 19cm
  swap elbow for XM430
  LaserRange feeler on hand
}
```

In the Studio you can also tap a part and drag its length. The change is written into the program.

## What makes it different

- **Buildability is checked by the compiler.** Worst-case joint torque, voltage, supply current, tipping, traction and tube strength, from the numbers on the datasheet.
- **It knows what a real robot cannot know.** Reading an object's true position in a behavior gives a warning, because no sensor provides it. `arm.eye.find(cube)` does.
- **Numbers have units, and angles are not speeds.** `left.speed = 0.3m/s` is an error, because a motor turns in rad/s.
- **Claims come with margins.** `always arm.shoulder.load < 70%` answers with "17% to spare".
- **Stress tests name the cause.** *"Failures go together with weight.mass above 1.39kg."*
- **Runs are identical to the last bit** on Linux, macOS and Windows. `robogl verify --receipt` writes a receipt that anyone can `robogl replay`.
- **You can leave.** `robogl export` writes URDF for ROS and MJCF for MuJoCo.

## Can you trust the physics?

The engine is written from scratch for RoboGL, so it was compared with MuJoCo 4.2:

| | |
|---|---|
| Equations of motion, six robots in 100 random states each | differ by less than 1 part in 100 billion |
| Arm falling freely | differs by less than 0.0001 degrees, until a joint hits its end stop |
| Box sliding to rest | 40.69 cm, against 40.72 cm in MuJoCo and 40.79 cm in theory |

It runs 10 to 80 times faster than real time on a two-core cloud machine without a GPU.

**It has not been compared with a real robot yet.** Treat a pass as a good reason to build, not as a guarantee. Motors do not heat up, two parts of one robot do not collide with each other, and there are no closed chains, soft bodies or camera images. All limits are listed in [the research notes](docs/RESEARCH.md#limits).

## Read more

- [Learn RoboGL](docs/LANGUAGE.md): the whole language in ten minutes
- [Reference](docs/REFERENCE.md): every part, setting, signal and message
- [The research gap](docs/RESEARCH.md): what exists, what was missing, what was measured
- [Examples](examples): nine programs, from one servo to a robot that fetches a can

## Work on RoboGL

```sh
npm test                 # language, physics, examples, Studio edits
npm run typecheck
npm run docs             # rebuild docs/REFERENCE.md
node research/mujoco/dump.mjs && python3 research/mujoco/compare.py     # needs: pip install mujoco numpy
node research/mistakes/run.mjs && python3 research/mistakes/load.py
```

| Folder | |
|---|---|
| `src/lang` | tokens, parser, types and units |
| `src/model` | parts, robot builder, buildability checks |
| `src/engine` | physics and deterministic math |
| `src/runtime` | behaviors, sensors, motors, inverse kinematics |
| `src/verify` | claims, stress tests, receipts |
| `src/studio` | the visual editor |
| `lib` | the parts shelf and the robots, written in RoboGL |

New parts are the easiest contribution: add a few lines with a datasheet link to [`lib/parts.rgl`](lib/parts.rgl).

## License

MIT
