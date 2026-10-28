# Solver quality

Day 3 of the build made the contact solver stricter in six ways: fast bodies
are swept so they cannot tunnel, face contacts are solved as a block, impacts
use the speed at the moment of contact, contacts are matched by feature, steps
can be split into substeps, and a relaxation pass can take the push-out velocity
back out. This page describes each, lists every setting, and gives the numbers
that justify them. Every table is produced by `make measure`
(`tools/measure.cpp`) on the code in this repository, and `make claims` re-checks the headline ones as pass/fail assertions (CI runs it); the "before" columns were
measured at commit `09a91d4`, the last commit before this work started.

## The step

```
integrate forces
detect collisions (broadphase, narrowphase, speculative margin)
solve velocities     warm start -> [sequential impacts] -> passes of friction + normal rows
find times of impact for fast bodies
integrate positions  (a swept body stops at its time of impact)
relax                (optional) extra passes with the push-out velocity removed
store contact cache  (skipping everything touched by an impact)
correct joint positions
update sleeping
```

With `substeps n` the whole sequence runs `n` times with `dt / n`.

## Continuous collision detection

A body is **swept** when one step moves it further than its core radius (the
largest circle about its centre that fits inside it, `Shape::coreRadius`), or
always for a body marked `bullet`. Ordinary fast bodies are swept against static
bodies only. Bullets are swept against everything that could collide with them,
including light dynamic bodies such as a plate.

The sweep is conservative advancement (`src/toi.cpp`). It repeatedly measures a
lower bound on the gap between the two shapes, then advances time by the largest
amount that cannot close that gap, given the relative speed along the measuring
axis plus a bound for spin. It stops when the gap shrinks to half the contact
margin. The body is then moved only that far, so next step it is inside the
contact margin and the ordinary speculative contact decides what happens: stop,
slide or bounce. Velocities are never altered by the sweep.

Two details matter:

* A pair that already touches is not ignored. A box spinning fast about a corner
  that rests on a wall would otherwise swing through it, because the contact
  solver only zeroes the speed at the touching point. For such pairs the sweep
  samples the step and finds the first moment the shapes would sink deeper than a
  small allowance (between 1 cm and 5 cm, half the thinnest shape's core radius).
* Skimming along a surface is not a hit. The advance uses only the part of the
  relative velocity along the separating axis, so a ball rolling at 200 m/s just
  above a floor is not slowed.

The cost is one pair test per candidate for each swept body, found by brute
force over the world; in the 200 ball benchmark below no body is swept and the
overhead is not measurable.

```
circle (r 0.1) shot at a 0.05 m wall at 60 steps/s: does it pass through?
                 before     after
speed m/s    tunnels      tunnels
10           no           no
30           YES          no
60           YES          no
120          YES          no
300          YES          no
1000         YES          no
```

## Block solver

A box lying on a surface touches it at two points. The one-point solver visits
the two rows alternately, so each correction disturbs the other, and in a tall
stack the error from every level adds up. `blockSolver` (on by default) solves
the two normal rows of a face contact together as a 2x2 linear complementarity
problem: it tries "both active", then each row alone, then neither, and keeps
the first case with non-negative impulses and consistent velocities. If the
matrix is nearly singular the pair falls back to the one-point rows. Friction is
still solved per point, before the normal rows.

Unit boxes stacked on the ground, 600 steps, friction 0.5. "standing" means no
box drifted more than 25 cm, tilted more than 5 degrees or sank more than 30 cm.

```
before (one-point rows only)                  after (block solver, defaults)
boxes  standing  drift   tilt    sink         boxes  standing  drift   tilt   sink
3      yes       0.000   0.00    0.000        3      yes       0.000   0.00   0.000
5      yes       0.000   0.01    0.001        5      yes       0.000   0.00   0.001
8      yes       0.010   0.14    0.005        8      yes       0.000   0.00   0.003
12     yes       0.051   0.40    0.012        12     yes       0.000   0.00   0.009
16     yes       0.157   0.81    0.023        16     yes       0.000   0.00   0.017
20     NO        1.402   5.40    0.067        20     yes       0.000   0.00   0.027
24     NO        17.908  260.42  18.947       24     yes       0.000   0.00   0.039
32     NO        28.589  841.60  30.815       32     yes       0.000   0.00   0.064
40     NO        27.441  1170.00 39.001       40     yes       0.000   0.00   0.164
```

(The README used to say stacks taller than about five boxes topple. That was out
of date by the end of day 2, when ordering contacts top-down was added; the
measured limit was 16 boxes.) With four substeps the 40 box stack sinks only
0.009 m, and four relaxation passes halve the sag of the 40 box stack:

```
40 boxes, sag of the top box after 600 steps
defaults                0.164 m
4 relax passes          0.076 m
4 substeps              0.009 m
```

## Impacts

**Restitution from the speed at contact.** Gravity is added to the velocities
before the solver runs, but a ball that reaches the floor part way through the
step has only fallen for part of it. The old code judged the bounce by the speed
after the whole step, so a restitution 1 ball rebounded faster than it arrived.
The solver now removes the gravity increment that falls after the moment of
contact (estimated from the gap and the closing speed) before computing the
rebound.

```
elastic ball (restitution 1) dropped on an elastic floor: rebound height / drop height
drop (m)     impact m/s   before    after
1.0          4.4          1.076     1.000
4.0          8.9          1.037     1.000
10.0         14.0         1.024     1.000
30.0         24.3         1.014     1.000
100.0        44.3         1.007     1.005
```

At 100 m the ball moves 0.73 m per step and is swept, which leaves a 0.5% gain.

**Impulses from an impact are not warm started.** Warm starting replays last
step's accumulated impulses. For a resting contact that is correct, but an
impact impulse is a one-off kick, and replaying it makes a row of touching balls
gain energy every step. Every contact touching a body that took part in an
impact, directly or through a chain of contacts, now starts the next step from
zero.

```
tight row of balls, striker at 5 m/s, restitution 1, no gravity
                           before             after
balls  last ball m/s  KE ratio       last ball m/s  KE ratio
3      5.833          1.667          2.500          1.000
5      9.974          8.291          1.665          0.996
8      13.999         33.331         1.092          0.928
```

**Sequential impacts (`impacts sequential`).** The default resolves all impacts
of a step together, which conserves momentum and energy but makes a tight row
behave as one clump: the striker bounces back and the rest move together at
equal speed. With `impacts sequential`, single-point impacts are resolved one at
a time, strongest first, so each impact can start the next one down the row, as
in a real Newton's cradle. The striker stops and the last ball leaves at the
striker's speed, for any length of row:

```
balls  last ball m/s  others |v| sum  KE ratio
3      5.000          0.000           1.0000
5      5.000          0.000           1.0000
8      5.000          0.000           1.0000
```

Two-point manifolds always use the simultaneous rule, so a flat box landing
still bounces straight up without picking up spin. Sequential impacts are off by
default because they change how piles of bouncing bodies behave.

## Contact ids

Each polygon contact point now has an id naming the feature that made it: the
reference face, and either the incident vertex or the side plane that clipped
it. Warm starting matches cached impulses by id first and only falls back to
nearest point (within `warmStartDistance`) for points without a match. A box
sliding faster than the distance threshold per step keeps its impulses.

## Substeps

`substeps n` runs `n` complete steps of `dt / n` for each `step()`. Stiffness
improves because penetration and joint error are corrected `n` times as often,
at a proportional cost in time. `settings.dt`, `stepCount()` and `time()` are
unaffected and sensor events carry the outer step number.

```
chain pinned at one end, released from horizontal: worst joint error over 5 s (metres)
links   8 passes, 1 step    30 passes, 1 step    8 passes, 4 substeps
12      0.0077              0.0034               0.0012
30      0.0152              0.0077               0.0014
60      0.0330              0.0263               0.0028
```

Four substeps cut the error of a sixty link chain 12 times, where nearly four
times as many position passes cut it by a fifth. `scenes/whip.txt` (generated by
`scripts/gen_chain.py`) is the same test as a scene: thirty alternating-weight
links and a heavy weight, released from horizontal.

```
scenes/whip.txt, worst joint error over 5 s (metres)
settings                     error
1 step, 8 passes             0.0306
1 step, 30 passes            0.0235
2 substeps, 8 passes         0.0081
4 substeps, 8 passes         0.0024
```

A staggered brick wall (`scenes/wall.txt`) is the harshest stability test here.
At one step per frame it creeps sideways, rows shearing against each other:

```
running-bond brick wall, 20 s: how far the worst brick has crept
settings                   creep (m)    asleep
1 step, 20 iterations      0.6398       0 / 75
1 step, 40 iterations      0.4845       0 / 75
1 step, no block solver    0.9251       0 / 75
2 substeps                 0.1097       0 / 75
4 substeps                 0.0004       75 / 75
```

More iterations barely help. Of the other settings tried, only a larger `slop`
(0.01) helped, cutting the creep to 0.24 m without stopping it; `baumgarte` 0.1
and 0.05 made it worse (0.83 and 1.07 m), and the push limit, warm starting and
relaxation changed little. Substeps are the fix, so the wall scenes set
`substeps 4`.

## Mass ratios

A heavy body resting on light ones is the classic weakness of iterative contact
solvers. A crate 100 times denser than the two crates under it is thrown 2.3 m
into the air at the default settings; relaxation or substeps fix 100:1, and 500:1
needs `warmscale 0.7` at 500:1.

```
heavy crate on two light ones, sag of the top crate after 10 s (metres, negative: thrown upwards)
density ratio  defaults   warm x0.9   warm x0.7   8 relax passes   4 substeps
1              0.000      0.001       0.003       0.000            0.000
5              0.001      0.010       0.011       0.001            0.000
20             0.005      0.012       0.017       0.004            0.000
50             0.006      0.016       0.029       0.008            0.001
100            -2.313     0.023       0.050       0.010            0.002
500            -11.880    -1.779      0.213       -3.999           -7.996
```

Replaying less of the previous step's impulse (`warmscale`) is the only setting
that also copes with 500:1, because the pops come from replaying a large impulse
into a configuration that has changed. It costs sag in tall stacks:

```
unit boxes, sag of the top box after 600 steps (metres)
boxes     16      24      32      40
warmscale 1.0     0.017   0.039   0.064   0.164
warmscale 0.9     0.076   0.136   0.234   0.142
```

Keep mass ratios under about 50:1 at the defaults; use `warmscale 0.9` (or four substeps) up to 100:1 and `warmscale 0.7` beyond.

## Relaxation

`relax n` (default 0) runs `n` extra contact passes after positions have moved.
Their targets drop the push-out velocity: a contact that is still overlapping is
asked only not to approach, and the accumulated impulses can shrink, taking the
extra speed back out. Contacts that are impacts keep their rebound. It halves the
sag of tall stacks (above). On piles of loose bodies the effect on resting
kinetic energy was within the run-to-run variation of the simulation, so it
stays off by default.

## Soft contacts

`softcontacts hertz [damping]` replaces the Baumgarte push with a damped spring
of the given frequency for overlapping contacts (impacts stay rigid). It uses
the one-point rows. A stack of five boxes stands at 20, 30 and 60 Hz and sags
more the softer the spring. Twelve boxes do not settle with it: at 10 Hz the
stack collapses and at 30 and 60 Hz it keeps creeping (0.4 m and 0.06 m in 10 s).
Use the block solver for tall stacks and soft contacts for small piles where a
gentler response is wanted.

## Settings

| scene directive | setting | default | meaning |
| --- | --- | --- | --- |
| `iterations n` | `iterations` | 20 | contact passes per (sub)step |
| `substeps n` | `substeps` | 1 | split each step into `n` smaller steps |
| `blocksolver on\|off` | `blockSolver` | on | solve two-point contacts as a block |
| `continuous on\|off` | `continuous` | on | sweep fast bodies and bullets |
| `impacts sequential\|simultaneous` | `sequentialImpacts` | simultaneous | how impacts share momentum |
| `relax n` | `relaxIterations` | 0 | relaxation passes after positions move |
| `softcontacts hertz [damping]` | `contactHertz`, `contactDamping` | 0 (rigid), 1 | soft contact spring |
| `baumgarte f` | `baumgarte` | 0.2 | fraction of overlap removed per step by the push-out velocity |
| `slop m` | `slop` | 0.005 | overlap tolerated before pushing out |
| `pushlimit v` | `maxPushVelocity` | 3 | cap on the push-out velocity, m/s |
| `tolerance x` | `solverTolerance` | 0 | stop passes early when no impulse changes by more than this (ignored when joints exist) |
| `warmstart on\|off` | `warmStarting` | on | replay last step's impulses |
| `warmscale f` | `warmStartScale` | 1 | fraction of last step's impulse that is replayed |
| `joint_iterations n` | `jointPositionIterations` | 8 | joint position passes per step |

`bullet` is a body option. On the command line `--substeps N` and `--no-sweep`
override the scene, which makes before/after comparisons one-liners:

```
orbit scenes/whip.txt --steps 300 --stats --substeps 1
orbit scenes/bullet.txt --steps 30 --stats --no-sweep
```

`--stats` prints the average passes per step, the
worst residual (largest impulse change in a final pass), how many body-steps were
swept and how many were stopped short.

## Cost

200 balls dropped into a box, 600 steps, median of three runs on a shared
machine (run-to-run spread about 15%):

```
settings                     ms / step
defaults                     0.464
4 relax passes               0.523
no sweeping                  0.486
no block solver              0.484
4 substeps                   0.597
tolerance 1e-4               0.451
```

The block solver and the sweep cost nothing measurable. Relaxation adds about
one pass per pass requested. Substeps cost less than four times because settled
bodies fall asleep sooner.

## Known limits

* Soft contacts do not use the block solver, and tall stacks do not stand with
  them.
* Sequential impacts apply to single-point contacts only.
* Staggered stacks (brick walls) need substeps to be perfectly still.
* Mass ratios above about 50:1 in a stack need `warmscale`, substeps or relaxation; 500:1 needs `warmscale 0.7`.
* Rounded polygons are handled by treating the radius as skin on the core polygon. Near a rounded
  corner the time of impact uses a lower bound on the gap, so a swept body can stop slightly early there.
* A bullet is swept against everything, which costs a pass over the world per
  bullet per step.
* A swept body loses the remainder of its step after the time of impact, so a
  fast ball clamped at a wall rebounds a fraction of a step late.
* The conservative advancement bound uses the bounding radius for spin, so very
  fast spinners near obstacles take more iterations.
