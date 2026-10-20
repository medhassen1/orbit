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
| `view` | `x0 y0 x1 y1` | fit to bodies | world rectangle shown in frames |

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

## Example

```
title Crates
gravity 0 -9.81
view -4 -1 4 7

box pos=0,-0.5 size=30,1 static friction=0.7 name=ground
box pos=0,0.5 size=1,1 repeat=5,0,1 name=crate
circle pos=-3,6 radius=0.5 vel=2,0 restitution=0.6
```
