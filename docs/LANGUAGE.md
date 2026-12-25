# Learn RoboGL

A RoboGL program has up to six kinds of block. Most programs need only the first three.

| Block | Says |
|---|---|
| `robot` | what the machine is made of |
| `scene` | where it stands and what is around it |
| `behavior` | what it does |
| `verify` | what has to be true for you to believe it works |
| `stress` | how unkind the world may be |
| `panel` | the buttons, sliders and gauges you want on screen |

## 1. A robot is a tree of parts

Parts nest the way they are screwed together. A part inside another one is attached to it, and everything inside a `Servo` moves with that servo.

```
robot Waver {
  Block base {
    size: 8cm; mass: 800g; anchored: yes

    MG996R shoulder {
      axis: side; range: -90deg..90deg
      Tube stick { length: 20cm; diameter: 12mm }
    }
  }
  Bench6V supply
}
```

- **Every number has a unit.** `length: 20` is an error, because 20 mm and 20 cm are different robots.
- **Parts stack upwards.** Leave out `at` and a part sits on top of its parent. Otherwise give a face (`at: front`) or a position measured from the middle of the parent to the middle of the part (`at: (5cm, 0, 2cm)`). x is forward, y is left, z is up.
- **`aim`** says which way a part points: `up`, `down`, `forward`, `back`, `left`, `right`, or any direction such as `(0.5, 0, -1)`.
- **Deep nesting is optional.** `Tube stick on shoulder { ... }` attaches a part from further down the file.
- **Power is part of the robot.** A motor without a supply is an error. RoboGL picks a supply that fits; `power: name` overrides that.

`robogl parts` lists the shelf, and `robogl parts ST3215` shows every setting of one part. Describe a part that is not there like this:

```
part MyServo: Servo {
  stall: 2.4Nm; speed: 55rpm; voltage: 6V..8.4V; at_voltage: 7.4V
  stall_current: 3A; mass: 68g; size: (40mm, 20mm, 40mm); feedback: yes
}
```

## 2. Start from a robot that exists

```
robot LongArm: Arm1 {
  payload: 150g
  upper.length: 19cm            // change a setting
  swap elbow for XM430          // change a part, keep what hangs on it
  remove eye                    // take a part away
  LaserRange feeler on hand     // add a part
}
```

The buildability checks run again on the result, so you hear at once if the longer arm needs a stronger shoulder.

## 3. A scene

```
scene Table {
  gravity: 1gee                 // 0.165gee on the Moon
  LongArm arm { at: (0, 0, 0); heading: 90deg }
  Box cube { size: 3cm; mass: 60g; at: (24cm, 8cm, 0) }   // has a mass: can be moved
  Box shelf { size: (40cm, 10cm, 20cm); at: (0, 40cm, 0) } // no mass: part of the scenery
  Marker tray { at: (16cm, -18cm, 0) }                     // only a painted spot
}
```

## 4. Behaviors

```
behavior pick(height = 9cm) {
  open arm.hand
  let spot = arm.eye.find(cube)
  move arm.hand to spot + (0, 0, height) facing down
  move arm.hand to spot facing down over 1s
  close arm.hand
  if not arm.hand.holding { fail "Nothing there." }
}
```

| Action | |
|---|---|
| `move arm.hand to P [facing D] [over T \| at V]` | moves a gripper to a position in a straight line if it can |
| `turn arm.elbow to A` / `by A` `[over T \| at W]` | turns a joint, or a wheeled robot on the spot |
| `arm.elbow.angle = A`, `rover.left.speed = W` | sets a target and carries on at once |
| `drive R forward D`, `back D`, `to P` `[at V]` | drives a measured distance; needs encoders |
| `steer R at V [turning W]`, `stop R` | sets a speed and carries on at once |
| `open G`, `close G` | works a gripper |
| `wait T`, `wait until C [for up to T]` | |
| `if`, `else`, `while`, `repeat N times`, `for i in 1..5` | |
| `every 10ms { ... }` | a control loop with a fixed rate |
| `together { ... }` | runs each line inside at the same time |
| `do other(5cm)` | runs another behavior |
| `say "text", value`, `fail "why"` | |

Outside behaviors, `let name = value` is a constant and `fn name(x) = formula` is a function.

### What a robot may know

The simulator knows where everything is. A real robot does not. RoboGL keeps the two apart:

- `cube.at` is the place **you wrote down**. The robot may know it, because you may tell it.
- `arm.eye.find(cube)` is **measured**, with noise, and only if the cube is in view.
- `cube.position` is **the truth**. Reading it in a behavior gives warning S201: this would only work in simulation.

Joint angles follow the same rule. An `ST3215` reports its angle, an `MG996R` does not.

## 5. Verify

```
verify "the cube ends up in the tray" {
  run pick
  limit: 25s
  always     arm.shoulder.load < 70%
  never      arm.overloaded
  eventually cube.height > 7cm by 10s
  eventually arm.hand.holding for 2s
  finally    distance(flat(cube), flat(tray)) < 2cm
  finishes   by 20s
}
```

A verify block is the referee, so it may read the truth. `always` and `never` can be limited with `after 2s` or `from 1s to 4s`. Each claim reports how much was to spare, or by how much it was missed.

`robogl verify FILE --converge` runs the check again with 2 and 4 times finer physics and tells you whether the time step had a say in the verdict.

### When a check fails

`robogl why FILE`, or the button **কেন হলো?** under a failed check in the Studio, looks for the cause by experiment. It changes one number, or swaps one motor for another, and runs the robot again, about a hundred times. You get what happened, the line that caused it, and a repair that was run before it was shown. The answer is in Bangla; add `--en` for English.

It can only repair numbers and parts. If a statement is missing or in the wrong place, it says that it found nothing. The claims themselves are never suspects.

## 6. Stress

```
stress "it still works when the world is not perfect" {
  of "the cube ends up in the tray"
  runs: 24
  vary cube.at by 1.5cm
  vary cube.mass from 20g to 150g
  vary floor.grip from 0.4 to 1.0
  vary arm.upper.length by 2mm
  require: 90%
}
```

Any number in the scene or in the robot can vary. **The world changes, but what the robot believes does not**: if the upper arm comes out 2 mm longer than drawn, the behavior still calculates with the drawing, as it would on your desk. If runs fail, RoboGL looks for the number that separates them from the ones that passed.

## 7. Panel

```
panel {
  title "Arm-1"
  button   "Pick"     runs pick(height: 12cm)
  slider   "Elbow"    sets arm.elbow.angle
  joystick "Drive"    steers rover
  gauge    "Battery"  shows rover.battery from 0% to 100%
  chart    "Effort"   shows arm.shoulder.load, arm.elbow.load
  lamp     "Holding"  shows arm.hand.holding
  number   "Ahead"    shows rover.sonar.distance
}
```

Everything else is in the [reference](REFERENCE.md).
