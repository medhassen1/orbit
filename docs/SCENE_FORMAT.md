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
circle  radius=R         [options]
box     size=W,H         [options]
polygon points=x,y;x,y;… [options]
```

Polygon points are taken as a convex hull, so order and winding do not matter
(at least three non-collinear points, at most 64 after hulling). Positions
refer to the origin of the coordinates you wrote the points in: a polygon drawn
from (0,0) to (2,2) with `pos=10,0` spans (10,0) to (12,2).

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

Body names must be unique: joints refer to bodies by name, and a body can also
be addressed by its index (the order of the lines, starting at 0). A `repeat`
creates `name0`, `name1`, ... so each copy has its own name.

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
