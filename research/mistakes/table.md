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
