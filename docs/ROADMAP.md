# Roadmap

## Day 1 - Core engine
- [x] Vec2, rotation, 2x2 matrix, transform, AABB
- [x] Shapes: circle, convex polygon, box; mass and inertia
- [x] Rigid bodies with semi-implicit Euler integration
- [x] Broadphase (sweep and prune) with a brute-force reference
- [x] Narrowphase: circle-circle, polygon-circle, SAT polygon-polygon with clipping
- [x] Sequential-impulse solver with friction, restitution, warm starting, speculative contacts
- [x] World stepping, energy and momentum helpers, state checksum
- [x] Scene text format and parser
- [x] SVG frames, ASCII preview, CSV traces, `orbit` CLI
- [x] Example scenes and a unit test suite

- [x] Damping, HTML player, gallery, CI workflow

## Day 2 - Joints and sleeping
- [x] Distance, revolute and weld joints
- [x] Prismatic joints, springs (soft distance joints) and one-sided ropes
- [x] Island building and body sleeping, with wake on contact, force and `World::wake`
- [x] Joint limits and motors
- [x] Collision filtering (categories, masks, groups) and sensors with begin/end events
- [x] Scene format: `joint`, `sleeping`, `sensor`, `category`, `mask`, `group`, `nosleep`
- [x] SVG joints, grey sleepers and dashed sensors; `--events`, `--no-joints`, an `awake` CSV column
- [x] Scenes: pendulums, rope bridge, car, ragdoll, gate, pile, slider

## Day 3 - Solver quality
- [x] Continuous collision detection for fast bodies (conservative advancement), `bullet` bodies, touching-pair sweeps
- [x] Block solver for two-point manifolds: stacks of forty boxes stand (the old limit was sixteen)
- [x] Restitution measured at the moment of contact: an elastic ball returns to its drop height (was up to 7.6% too high)
- [x] Impact impulses no longer replayed as warm starts; tight rows of balls conserve energy
- [x] Sequential impacts for a real Newton's cradle (`impacts sequential`)
- [x] Feature ids on polygon contacts, warm starting by id
- [x] `substeps`, `relax`, soft contacts, `baumgarte` / `slop` / `pushlimit` / `tolerance` directives
- [x] Solver statistics in `--stats`; bullet outlines and `--motion` streaks in SVG
- [x] Stress scenes (tower, wall, cannonball, ball box, bullets, tight cradle) and `orbit_measure`
- [x] docs/SOLVER.md with measured tables
- [x] Rounded polygon corners (a polygon radius), done on day 4

## Day 4 - Extra features
- [x] Rounded polygons, rounded boxes and capsules with exact mass properties and corner-aware contacts
- [x] Soft bodies: pressurised blobs, ropes and cloth out of particles and springs (`softbody.h`, `blob` / `rope` / `cloth`)
- [x] Ray casts (closest, any, all) and point, box and circle overlap queries, with filters
- [x] Sensor overlap queries; solid contact events (begin, stay, end), impact speeds and per-pair impulse reports
- [x] Compound bodies: several shapes per body, each with its own density, friction and restitution
- [x] Kinematic bodies (velocity or sine-path drives) that carry riders, and static bodies unchanged
- [x] A character-style walker, fixed rotation, per-body gravity scale, and a force / impulse API that wakes sleepers
- [x] Scene format, SVG (rounded outlines, kinematic colour, rays, spring lattices) and CLI (`--contact-events`, `--ray`) support
- [x] Scenes: capsules, jelly, curtain, hammock, elevator, compound, character, laser

## Day 5 - Release
- [x] Benchmarks and profiling with measured before and after tables
- [x] Documentation pass, API reference, examples and gallery
- [x] CI matrix and tag-triggered 0.1.0 release
