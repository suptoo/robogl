# From engine to paper

What the RoboGL engine needs before it can carry a top-tier paper. Every number below was measured with version 0.2.0 on a two-core cloud machine.

## The claim worth defending

> Because the language and the engine are one system and every run is identical to the last bit, RoboGL can find the line that caused a robot to fail **by experiment**, and hand back a repair it has already run.

"Robots explain their failures" is not new by itself, so the difference has to be stated exactly:

| Earlier work | How it finds a cause | Difference |
|---|---|---|
| [Why Did I Fail?](https://arxiv.org/abs/2204.04483) (2022) | learns a causal Bayesian network from many simulations of one task | RoboGL needs no training data and points at a line of the program |
| [CaRE](https://arxiv.org/abs/2301.07690) (2023), [CURE](https://arxiv.org/abs/2402.05399) (2024) | learns a causal model over configuration options | covers options of a finished robot, not its body, its behavior and its surroundings in one program |
| [DeCaF](https://arxiv.org/abs/2604.07679) (2026) | counterfactual inputs for Simulink models | explains which inputs fail, not which design decision |

A full literature review is still needed. Do not write "first".

## Done: finding the cause (`robogl why`)

1. Every number and every motor, servo and gripper in the program is a suspect.
2. Change one, run again. If no change of a number alters a single bit of the failure, the number had no influence and is cleared.
3. A repair counts only if it also holds in slightly different worlds. Without this rule, the first version blamed a line whose change let the robot survive by luck.
4. The suspect with the **widest** range of working values comes first.

**How often is it right?** One number in a working example was made 2 to 6 times too small or too large at random, or one motor was swapped for a weaker one. Faults that the compiler already catches, or that do no harm, were left out. That gave 67 faults in nine programs (`research/why/`). The ranking rule was chosen on four programs. The other five were scored only after the rule was fixed.

| 30 faults in the five held-out programs | The faulty line comes first | It is among the first three |
|---|---|---|
| **RoboGL** | **77%** (23 of 30) | **93%** (28 of 30) |
| The smallest change that repairs the run | 77% | 90% |
| A line picked at random | 16% | 48% |
| The line that was running when it failed | 7% | 7% |

On the four programs used for development it was 65% and 92% of 37 faults. A search took 119 runs and 26 seconds in the middle case. About 30% of all suspects were cleared, and the faulty line was never among them. For two of the 30 no repair was found, and RoboGL says so.

Read these numbers with care:

- 30 faults is a small sample. The true first-place rate could plausibly be anywhere from 59% to 88%.
- On the held-out programs our ranking was no better than simply taking the smallest change. It helped only on the development programs.
- The author of RoboGL wrote the programs and planted the faults, one at a time and only in numbers and motors. Real beginners' mistakes will differ.
- A failure can have several honest repairs. When a can stands too high, moving the table is also a solution. We counted that as wrong.
- An easier version of the test, with errors of exactly 2.5 or 5 times, gave 76% and 100% on the held-out programs. The search tries those very factors, so it meets the original number by construction. Do not quote it alone.

## Done: an engine that checks itself

**A solver that knows when it is wrong.** A box 1000 times heavier than the one below it used to sink straight through it, and nothing was reported. The solver now keeps working on hard steps and reports the error it leaves. The box rests within 0.03 mm.

**A verdict that does not depend on the time step.** `robogl verify --converge` repeats a check with 2 and 4 times finer physics. It found two errors in our own engine that the comparison with MuJoCo had missed: fingers sank 3 mm into round objects, and moving motors looked twice as loaded as they were. Both are repaired and covered by tests. All nine examples now keep their verdict. [Details](RESEARCH.md#the-time-step-decides-nothing)

**Less work far from contact.** The example that drives between walls runs twice as fast as before, with the same bits.

## Still to do, in this order

| | Now | Needed | Why a reviewer will ask |
|---|---|---|---|
| **1. A real robot** | none | build Arm-1; compare sag, current, grasp limit and success rate | without it, all accuracy is relative to another simulator |
| **2. Speed: port the engine to Rust and WebAssembly** | 11 to 36 µs per step; MuJoCo 4 to 9 µs on the same robots, so 2 to 4 times slower (`research/speed/`) | about the same as MuJoCo | finding one cause takes over a hundred runs, so engine speed is waiting time. The abstract promises Rust |
| **3. Integration** | first order: half the step, half the error (0.94 mrad at 1 ms on a double pendulum after 1 s). `--converge` shows whether it matters | second order | standard question for any engine paper |
| **4. Contact benchmark** | sliding, rolling, bouncing, stacking | the criteria of [Le Lidec and others](https://arxiv.org/abs/2304.06372): complementarity and friction-cone error, against MuJoCo, Bullet and Drake | our numbers must be comparable with published ones |
| **5. Missing physics** | no contact between parts of one robot, no gear play, no motor heating, no twisting friction in the grip | at least self-contact and gear play | they change whether cheap servos succeed |
| **6. Two faults at once** | one number or one part at a time | pairs, for the failures that no single change repairs | real beginners make more than one mistake |
| **7. Deleted or swapped lines** | not repaired | edits to statements, not only to numbers | many real mistakes are a missing `close` |
| **8. People** | none | 20 to 30 beginners, half with and half without the explanation, in Bangla | the claim is about people |

## Against the submitted abstract (ICMRIA2027-111)

| Promise | State |
|---|---|
| Own lightweight 3D engine | done, in TypeScript |
| … written in Rust | **not done** |
| Bangla syntax | **not done**: keywords are English |
| Failures traced to part and line, explained in Bangla | done for numbers and parts |
| Checks of design and code | done |
| Search for difficult conditions | heavier loads and slippery floors done; **a person stepping too close is not modelled** |
| Unsafe commands | **not done** |
| Neural controllers trained in a playground | **not done** |
| Comparison with analytical solutions and MuJoCo | done, with speed and memory. One simulation takes 43 to 71 KB here and 33 to 76 KB in MuJoCo |
| Planted faults | done: 18 beginner mistakes and 67 faults that only show in a run. The plan says 100 |
