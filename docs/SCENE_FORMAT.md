# Scene format

A scene is a plain text file. Each line is one directive; `#` starts a comment
that runs to the end of the line. Blank lines are ignored. Errors carry the line
number (`line 7: circle needs radius=`).

## World directives

| directive | arguments | default | meaning |
| --- | --- | --- | --- |
| `title` | free text | none | label drawn on frames |
| `gravity` | `gx gy` | `0 -9.81` | uniform acceleration, y points up |
| `timestep` | seconds | `1/60` | fixed step; must be in (0, 0.1] |
| `iterations` | n | `20` | solver passes per step, at least 1 |
| `warmstart` | `on` or `off` | `on` | reuse last step's contact impulses |
| `warmscale` | fraction (0 to 1) | `1` | share of last step's impulse that is replayed; below 1 calms stacks with large mass ratios |
| `view` | `x0 y0 x1 y1` | fit to bodies | world rectangle shown in frames |
| `sleeping` | `on` or `off` | `on` | let resting islands of bodies fall asleep |
| `joint_iterations` | n (0 to 100) | `8` | position-correction passes over the joints each step; `0` falls back to a velocity bias |
| `substeps` | n (1 to 64) | `1` | split each step into n smaller steps; stiffer stacks and joints, proportionally slower |
| `continuous` | `on` or `off` | `on` | sweep fast bodies and bullets so they cannot tunnel |
| `blocksolver` | `on` or `off` | `on` | solve the two points of a face contact together |
| `impacts` | `sequential` or `simultaneous` | `simultaneous` | resolve single-point impacts one at a time so a blow can travel down a row of touching bodies |
| `relax` | n (0 to 100) | `0` | extra contact passes after positions move, without the push-out velocity |
| `softcontacts` | `hertz [damping]` | off | soft (spring-like) overlap response; `hertz` 0 turns it off |
| `baumgarte` | fraction (0 to 1) | `0.2` | share of overlap removed per step by the push-out velocity |
| `slop` | metres (0 to 0.1) | `0.005` | overlap tolerated before pushing out |
| `pushlimit` | m/s | `3` | cap on the push-out velocity |
| `tolerance` | impulse | `0` | stop solver passes early once no contact impulse changes by more than this; ignored when the scene has joints |

See [SOLVER.md](SOLVER.md) for what each does and the measurements behind the defaults.

## Bodies

```
circle  radius=R                  [options]
box     size=W,H [radius=r|round=r] [options]
polygon points=x,y;x,y;… [radius=r] [options]
capsule length=L radius=r         [options]
```

Polygon points are taken as a convex hull, so order and winding do not matter
(at least three non-collinear points, at most 64 after hulling). Positions
refer to the origin of the coordinates you wrote the points in: a polygon drawn
from (0,0) to (2,2) with `pos=10,0` spans (10,0) to (12,2).

**Rounded shapes.** `radius=r` on a box or polygon grows the shape outward by `r`,
rounding every corner with a circular arc (the straight sides stay where they were
drawn, so the outer size grows by `2r`). `round=r` on a box keeps its outer
`size` and rounds the corners instead (`r` at most half the shorter side).
A `capsule` is a stadium: a segment `length` long along its local x axis, grown by
`radius`, so it measures `length + 2 radius` by `2 radius`; turn it with `angle=`.
Mass, centre of mass and inertia include the rounded band exactly.

### Options

| option | value | default | meaning |
| --- | --- | --- | --- |
| `pos` | `x,y` | `0,0` | position of the body origin |
| `angle` | degrees | `0` | initial rotation, counter-clockwise |
| `vel` | `x,y` | `0,0` | initial velocity |
| `omega` | rad/s | `0` | initial angular velocity |
| `density` | number | `1` | mass per unit area; `0` makes the body static |
| `friction` | number | `0.4` | Coulomb coefficient; a contact uses the geometric mean of both bodies |
| `restitution` | number | `0.2` | bounciness; a contact uses the larger of the two values |
| `static` | flag | off | immovable body |
| `name` | text | empty | label used in CSV traces |
| `repeat` | `N,dx,dy` | none | create N copies, each offset by (dx,dy); names get an index suffix |
| `sensor` | flag | off | detects overlaps but never collides; see [Sensors](#sensors) |
| `category` | number | `1` | bit mask of the groups this body belongs to (decimal or `0x` hex) |
| `mask` | number | `0xFFFFFFFF` | bit mask of the categories it collides with |
| `group` | integer | `0` | shared non-zero group overrides masks: positive always collides, negative never |
| `nosleep` | flag | off | keep this body (and so its whole island) awake |
| `bullet` | flag | off | sweep this body against every other body, static or dynamic, so it cannot tunnel through a thin one; not allowed on static bodies |
| `kinematic` | flag | off | a body moved by its `vel` / `omega` (or a `swing`) that nothing can push; see [Kinematic bodies](#kinematic-bodies) |
| `swing` | `dx,dy` | none | kinematic only: sine-wave amplitude of a scripted back-and-forth path |
| `period` | seconds | none | kinematic only: time of one swing; required with `swing` |
| `phase` | degrees | `0` | kinematic only: where in the swing the body starts; the body still starts where it was drawn |
| `fixedrotation` | flag | off | the body never turns (infinite rotational inertia) |
| `gravityscale` | number | `1` | multiplies gravity for this body; `0` floats, negative rises |
| `walk` | m/s | none | make the body a walker steering its horizontal speed toward this value |
| `walkaccel` | m/s² | `30` | how fast a walker may change speed; needs `walk` |

Body names must be unique: joints refer to bodies by name, and a body can also
be addressed by its index (the order of the lines, starting at 0). A `repeat`
creates `name0`, `name1`, ... so each copy has its own name.

## Kinematic bodies

A `kinematic` body has infinite mass and ignores gravity and collisions with
anything that could push it, yet it moves: with `vel` and `omega` at a constant rate,
or along a `swing`, a sine wave `start + A (sin(2πt/period + phase) − sin phase)`
that begins exactly where the body was drawn. Contacts see its real velocity, so a
box on a moving platform is carried by friction, and a platform shoves whatever is in its way.
Kinematic bodies never collide with static or other kinematic bodies, sleeping
bodies wake when one touches them, and a body jointed to a moving kinematic body
never sleeps. A kinematic body can be a `sensor` (a moving trigger).

```
box pos=-5,2 size=3,0.3 kinematic swing=-2.5,0 period=6 phase=90 friction=0.8   # ferry
box pos=0,6 size=4,0.25 kinematic omega=0.35                                     # slow turntable
```

## Walkers

`walk=SPEED` makes a dynamic body steer its horizontal velocity toward `SPEED`
(world x, m/s), changing it by at most `walkaccel` per second, before the solver runs.
Friction, walls and slopes still apply, so a walker is stopped by a wall, slows on a steep
slope and is carried by a moving platform only if its target speed matches. Combine with
`fixedrotation` and a vertical `capsule` for a character that steps over low ledges
with its round bottom. Change `Body::walkSpeed` from code to steer it at run time.
Walkers never fall asleep.

```
capsule length=0.8 radius=0.3 angle=90 pos=0,0.7 fixedrotation walk=2.2 friction=0.2
```

## Compound bodies

A `compound` line starts a body made of several shapes; the `part` lines that follow
(until any other line) are its shapes. Parts are placed in the compound's own frame:
`offset=x,y` and `angle=deg` position the part's drawing origin, and each part may
set its own `density`, `friction` and `restitution` (defaults come from the compound line).
The compound line takes the usual body options (`pos`, `angle`, `vel`, `kinematic`, `repeat`, `name`, ...)
but no shape options. The body's centre of mass, mass and inertia follow from the parts,
and a pair of compounds collides part against part with each part's own material.

```
compound pos=-2.5,5 angle=15 friction=0.5 name=tee
  part box size=2.4,0.5
  part box size=0.5,1.6 offset=0,-1.05
```

Limits: a compound is not swept for continuous collision (it can be hit by bullets, and
fast bodies are swept against it while it is at rest, but it is never itself swept), and
`bullet` has no effect on it.

## Soft bodies

Soft bodies are made of ordinary circle bodies (particles) joined by spring joints, so
they collide, rest, sleep and draw like anything else. Particles of one soft body never
collide with each other. Put `gravity` before these lines: a blob's pressure is sized
from the weight of its particles.

```
blob  center=x,y [radius=1] [segments=16] [particle=r] [density] [friction] [restitution]
      [frequency=5] [damping=0.3] [inflation=2] [nobraces] [name=…]
rope  from=x,y to=x,y [segments=10] [radius=0.08] [density] [friction]
      [frequency=0] [damping=0.5] [pin=from|to|both|none] [name=…]
cloth origin=x,y size=W,H grid=COLUMNS,ROWS [radius] [density] [friction]
      [frequency=12] [damping=0.4] [pin=top|corners|none] [noshear] [nobend] [name=…]
```

Particles are named `name0`, `name1`, ... so joints can refer to them. `frequency=0`
makes a rope's links rigid. See [BODIES.md](BODIES.md) for how pressure and
the springs work and how to tune them.

## Rays

`ray x0 y0 x1 y1` adds a ray that is drawn on every SVG frame, running from its start to the
first body it meets (a dashed line when it hits nothing), with a dot and a short normal at the hit.
The command line tool also prints what each ray hits at the end of the run; `--ray x0,y0,x1,y1`
adds more from the command line.

## Collision filtering

Two bodies collide only when each one's `mask` includes the other's `category`
(`a.mask & b.category` and `b.mask & a.category` are both non-zero). If both
bodies carry the same non-zero `group`, that wins instead: a positive group
forces a collision, a negative group forbids it. Filters also decide which
bodies a sensor can see. Bodies joined by a joint never collide with each
other unless the joint has `collide`.

```
box pos=0,4 size=8,0.3 static name=gate category=8 mask=2   # only category 2 touches the gate
circle pos=0,8 radius=0.4 category=2                         # stopped by the gate
circle pos=1,8 radius=0.4 category=1 mask=4                  # falls through it
```

## Sensors

A body with the `sensor` flag takes part in overlap tests but produces no
contacts, so nothing is pushed by it and it pushes nothing. Each time another
body starts or stops overlapping it, the world records an event (and calls
`World::onSensorEvent`). The CLI prints them with `--events`. A sensor can be
static (a trigger zone) or dynamic (a moving detector). Two sensors never
detect each other. Overlap means true penetration, not the thin margin used for
contacts, and a sleeping body inside a sensor stays overlapped.

## Joints

```
joint distance  a=BODY b=BODY anchor_a=x,y anchor_b=x,y [length=L] [frequency=F damping=Z] [rope] [options]
joint revolute  a=BODY b=BODY anchor=x,y [limit=lo,hi] [motor=speed,maxTorque] [options]
joint prismatic a=BODY b=BODY anchor=x,y axis=x,y [limit=lo,hi] [motor=speed,maxForce] [options]
joint weld      a=BODY b=BODY anchor=x,y [options]
```

`a` and `b` are body names or indices. Anchors and the axis are written in
**world coordinates** at the pose the scene starts in; the pose at load time is
the joint's rest pose, so a joint always starts with zero error. Common
options: `collide` (let the two bodies collide) and `name=`.

| joint | holds | notes |
| --- | --- | --- |
| `distance` | two anchor points a fixed distance apart | `length` defaults to the starting gap. `frequency` (Hz) turns it into a spring with `damping` (ratio, 1 is critical, default 0.7). `rope` makes it one-sided: it pulls when stretched and goes slack otherwise |
| `revolute` | two anchor points together | the bodies rotate freely about the pin |
| `prismatic` | the bodies on one slide axis | no relative rotation; the axis is fixed in body A |
| `weld` | two bodies rigidly together | position and relative angle |

`limit=lo,hi` bounds the relative angle of a revolute joint (in **degrees**,
measured from the starting pose) or the translation of a prismatic joint (in
metres along the axis, measured from the starting pose). `motor=speed,max`
drives a revolute joint at `speed` rad/s or a prismatic joint at `speed` m/s,
never applying more than `max` torque or force; a negative speed is clockwise
(or toward negative axis). Limits and motors work together, and gravity still
wins against a weak motor. `rope` and `frequency` apply to distance joints
only, `axis` to prismatic only, `limit` and `motor` to revolute and prismatic.

```
box pos=0,5 size=0.3,0.3 static name=hook
circle pos=2,5 radius=0.25 name=bob
joint revolute a=hook b=bob anchor=0,5          # a pendulum
```

## Example

```
title Crates
gravity 0 -9.81
view -4 -1 4 7

box pos=0,-0.5 size=30,1 static friction=0.7 name=ground
box pos=0,0.5 size=1,1 repeat=5,0,1 name=crate
circle pos=-3,6 radius=0.5 vel=2,0 restitution=0.6
```

## Joint example: a motorised car

```
box pos=0,1.1 size=2.2,0.5 density=2 name=chassis
circle pos=-0.8,0.6 radius=0.4 friction=1.2 name=wheel_rear
circle pos=0.8,0.6 radius=0.4 friction=1.2 name=wheel_front

joint revolute a=chassis b=wheel_rear  anchor=-0.8,0.6 motor=-14,60
joint revolute a=chassis b=wheel_front anchor=0.8,0.6  motor=-14,30
```

The wheels spin clockwise at up to 14 rad/s, limited to 60 and 30 N m of
torque. See `scenes/car.txt`, `scenes/ragdoll.txt` (limited joints),
`scenes/rope.txt` (a chain pinned between two posts), `scenes/slider.txt`
(prismatic joints and a spring) and `scenes/pendulums.txt`.

## Errors

Every error names the line: `line 12: unknown body 'wheel' for b= (use a body
name or its index)`. Joint errors cover unknown bodies, a body joined to itself,
missing or misplaced options (`limit` on a weld, `rope` on a revolute joint), a
zero axis, `lower > upper`, and a rope that is also a spring.

## Continuous collision

Bodies that would move further than their core radius in one step (the largest
circle about the centre that fits inside the body) are swept against static
bodies automatically. Mark a body `bullet` to sweep it against dynamic bodies
too, for example a fast shot at a light plate:

```
box    pos=10,-3 size=0.05,4 density=0.2 restitution=0 name=plate
circle pos=0,-3 radius=0.1 vel=900,0 restitution=0 bullet name=shot
```

`scenes/bullet.txt` shows both cases; `orbit scenes/bullet.txt --stats --motion`
prints how many body-steps were swept and draws each body's path.
