# Queries

The world answers questions about where things are without changing anything. All
queries use the bodies' current poses and treat sensors as invisible unless asked.

## Ray casts

```cpp
RayHit hit;
if (world.rayCastClosest({0, 5}, {10, 5}, hit)) {
  // hit.body, hit.point, hit.normal, hit.fraction in [0, 1] along the ray
}
std::vector<RayHit> all = world.rayCast(a, b, RayMode::All);  // nearest first
```

| mode | returns |
| --- | --- |
| `Closest` | at most one hit, the nearest |
| `Any` | at most one hit, whichever is found first (cheapest, for line of sight) |
| `All` | one hit per body the ray meets, nearest first |

A ray that starts inside a body hits it at fraction 0 with `startedInside` set and a normal
pointing back along the ray. A ray that only grazes along a face counts as a miss of that
face. A hit on a rounded polygon lands on the rounded surface, on a compound on its nearest part.

From the command line: `orbit scene.txt --ray 0,5,10,5` prints what each ray hits at the end of the run,
and rays in the scene file (`ray x0 y0 x1 y1`) are also drawn on every SVG frame.

## Overlap queries

| call | returns |
| --- | --- |
| `queryPoint(p)` | bodies whose shape contains the point |
| `queryAABB(box)` | bodies whose bounding box overlaps `box` (cheap, may include near misses) |
| `queryCircle(c, r)` | bodies whose shape truly overlaps the circle (penetration, not the contact margin) |

Results are in body id order.

## Filters

`QueryFilter` restricts what a query sees:

| field | default | meaning |
| --- | --- | --- |
| `mask` | all bits | only bodies whose `category` overlaps these bits |
| `includeSensors` | `false` | sensors are not solid, so rays pass through them |
| `includeStatic` | `true` | set `false` to ignore static and kinematic bodies |
| `ignoreBody` | `-1` | skip one body, e.g. the shooter |

## Accuracy

Ray casts against circles and polygons are exact. The test suite compares them with a brute-force
march along the ray (1 mm steps) on random circles, boxes, rounded triangles and capsules: hits agree to
within the step size, and the only disagreements allowed are grazing hits. Queries are linear in the
number of bodies.
