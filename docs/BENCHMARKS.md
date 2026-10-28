# Benchmarks

All numbers come from `orbit_bench` (`make bench`), run single-threaded on one machine:
an Intel Core i5-13420H, GCC 15, `-O3` Release build. Engine step time is the median over 60 steps after a warm-up,
and for the scaling tables the best of three fresh runs. **The machine was shared with other jobs while these were
taken**, so expect run-to-run noise of 10-20% on any single timing; ratios between rows of one table are more
trustworthy than absolute values, and the before/after comparison below alternates the two builds to cancel drift.
Quantities that do not depend on timing (contact counts, drift, pair counts) are exact and reproducible.

Orbit does not use threads. Everything runs on the calling thread, so there is no thread scaling to report: a world is
single-threaded and deterministic, and independent worlds can run on separate threads.

`orbit_bench --quick` runs shorter versions of everything; CI runs it as a test, so every benchmark is known to work.

## Step time against number of bodies

Sleeping is turned off so the numbers measure the work of stepping, not the savings from resting bodies.
A *pyramid* is a settled stack of unit boxes (many contacts per body); a *crowd* drops boxes and balls into an open bin.

| scene | bodies | contacts | ms per step | steps per second | us per body |
| --- | ---: | ---: | ---: | ---: | ---: |
| pyramid, 8 rows | 37 | 178 | 0.112 | 8900 | 3.04 |
| pyramid, 16 rows | 137 | 735 | 0.523 | 1914 | 3.81 |
| pyramid, 24 rows | 301 | 1652 | 1.233 | 811 | 4.09 |
| pyramid, 32 rows | 529 | 2934 | 2.239 | 447 | 4.23 |
| pyramid, 40 rows | 821 | 4518 | 3.665 | 273 | 4.46 |
| pyramid, 50 rows | 1276 | 6878 | 5.657 | 177 | 4.43 |
| crowd of 100 | 103 | 210 | 0.191 | 5240 | 1.85 |
| crowd of 400 | 403 | 874 | 0.792 | 1263 | 1.97 |
| crowd of 1000 | 1003 | 2216 | 2.205 | 454 | 2.20 |
| crowd of 2000 | 2003 | 4598 | 5.312 | 188 | 2.65 |
| crowd of 4000 | 4003 | 9457 | 13.205 | 76 | 3.30 |

Cost per body grows slowly with size (3.0 to 4.4 microseconds for pyramids from 37 to 1276 bodies), close to linear.
A 60 Hz game has 16.7 ms per step, so on this machine a 1000-body pyramid takes about a quarter of a frame.

## Where a step spends its time

`settings.profile = true` makes `World::timings()` report the milliseconds spent in each phase. *collide* is broadphase plus
narrowphase, *prepare* builds the contact rows (relative velocities, effective masses, warm starting, solve ordering) and *solve* is the
sequential-impulse passes.

| scene | bodies | ms/step | collide | prepare | solve | sweep | integrate | cache | sleeping | other |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pyramid, 32 rows | 529 | 3.031 | 17% | 14% | 64% | 0% | 0% | 4% | 1% | 0% |
| crowd of 1000 | 1003 | 2.836 | 19% | 19% | 50% | 0% | 1% | 8% | 2% | 0% |

The solver passes are half to two thirds of the cost; collision detection about a fifth. Sleeping, integration and sweeping
are negligible and storing the contact cache costs 4-8%.

## Broadphase

| bodies | pairs | sweep and prune (ms) | brute force (ms) | speedup |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 49 | 0.004 | 0.020 | 4.9x |
| 400 | 183 | 0.054 | 0.460 | 8.5x |
| 1600 | 737 | 0.407 | 7.596 | 18.7x |
| 6400 | 2943 | 2.107 | 119.756 | 56.8x |

Sweep and prune sorts the boxes by left edge and only compares neighbours along x. The sort is repaired from the previous
step's order (see *What was optimised*), so it costs close to nothing for bodies that barely move. At 6400 bodies it finds the same
2943 pairs 57 times faster than comparing every pair. The brute-force version is kept as a reference; tests compare the two on random worlds.

## Solver iterations

| iterations | ms per step | worst drift after 3 s (m) |
| ---: | ---: | ---: |
| 4 | 0.487 | 0.1080 |
| 8 | 0.728 | 0.0495 |
| 12 | 0.914 | 0.0358 |
| 20 | 1.192 | 0.0187 |
| 40 | 2.053 | 0.0085 |

More iterations cost time linearly and buy accuracy slowly: going from 20 to 40 passes cuts the drift by more than half for 1.7x the time.
With 8 passes the pyramid drifts 5 cm in three seconds and with 4 passes 11 cm. The default is 20.

## Substeps

| substeps | ms per step | worst drift after 3 s (m) |
| ---: | ---: | ---: |
| 1 | 0.867 | 0.0187 |
| 2 | 1.734 | 0.0046 |
| 4 | 3.544 | 0.0012 |
| 8 | 8.619 | 0.0003 |

Substeps are the stiffest tool and the most expensive: each one repeats collision detection and the solver on a smaller
time step. Four substeps give a 15x smaller drift for 4x the cost; for stacks and long joint chains they beat raising the iteration count.

## Block solver and warm starting

| setting | ms per step | worst drift after 3 s (m) |
| --- | ---: | ---: |
| defaults | 1.166 | 0.0187 |
| block solver off | 0.949 | 0.0198 |
| warm starting off | 0.796 | 0.2877 |

Warm starting is the big one for quality: without it the pyramid drifts 29 cm in three seconds instead of 1.9 cm. It costs a
little time (the table shows 0.8 ms against 1.2 ms, within the noise of this run), which is far less than the accuracy is worth.
Turning the block solver off made no measurable difference to this pyramid (0.95 ms against 1.17 ms, drift 2.0 cm against 1.9 cm);
it matters for tall narrow stacks, where it lets forty boxes stand ([SOLVER.md](SOLVER.md)).

## Cost of features

| scene | bodies | joints | ms per step |
| --- | ---: | ---: | ---: |
| chain of 60 links | 62 | 60 | 0.048 |
| chain of 200 links | 202 | 200 | 0.186 |
| cloth 12x12 and a blob | 169 | 785 | 0.199 |
| cloth 24x24 and a blob | 601 | 3233 | 0.972 |
| 150 plain boxes | 151 | 0 | 0.280 |
| 50 compounds of 3 parts (150 shapes) | 51 | 0 | 0.258 |

* Joint chains are cheap: 200 revolute links take 0.19 ms.
* Soft bodies are made of many small springs: a 24x24 cloth and a blob (601 bodies, 3233 springs) takes about 1 ms.
* A compound of three parts costs about the same as three separate bodies would (50 compounds vs 150 boxes: 0.26 vs 0.28 ms);
  the collision code builds a stand-in for each part, which is the extra work.

| substeps | ms per step |
| ---: | ---: |
| 1 | 0.056 |
| 2 | 0.082 |
| 4 | 0.174 |

## Queries

| bodies | ray cast (us) | point query (us) | circle query (us) |
| ---: | ---: | ---: | ---: |
| 100 | 5.49 | 0.98 | 1.56 |
| 400 | 16.37 | 4.75 | 6.00 |
| 1600 | 69.53 | 22.97 | 22.86 |
| 6400 | 254.13 | 87.24 | 103.32 |

Queries scan every body (there is no spatial index for them), so they grow linearly: a ray cast through 6400 bodies takes
a quarter of a millisecond, which is fine for a handful per frame and too slow for thousands of rays.

## What was optimised

Profiling a pyramid and a crowd (gprof, plus the per-phase timings above) showed time going to places that had nothing to do with
the physics. Three changes, each checked to be **bit-identical**: every shipped scene's state checksum after 300 steps is the same
before and after (`orbit scene.txt --checksum`), and the full test suite passes unchanged.

1. **Swept path boxes were recomputed for every pair.** Continuous collision detection compared each fast body with every body, and
   rebuilt that body's swept bounding box each time (55 million calls in one profile). They are now built once per step, on demand.
   This matters when many bodies move fast at once, such as a crowd that has just been dropped.
2. **The broadphase sorted from scratch every step.** Bodies barely move between steps, so the previous order is nearly sorted: an insertion
   sort repairs it in a handful of moves (falling back to a full sort when the order is badly scrambled), and the cheap box-overlap test now runs
   before the filter check. The sort key is a strict total order (left edge, then index), so any correct sort gives the same sequence.
3. **The contact cache was a `std::map`**, allocating a node per contact per step. It is now a vector sorted by key and searched with a binary
   search, and the vector used to reorder the contact rows is kept between steps instead of being reallocated (the rows are large).

Median step time over three alternating runs of the old and new builds on the same machine:

| scene | bodies | before (ms) | after (ms) | speedup |
| --- | ---: | ---: | ---: | ---: |
| pyramid, 8 rows | 37 | 0.084 | 0.082 | 1.02x |
| pyramid, 16 rows | 137 | 0.406 | 0.369 | 1.10x |
| pyramid, 24 rows | 301 | 1.059 | 0.878 | 1.21x |
| pyramid, 32 rows | 529 | 1.961 | 1.606 | 1.22x |
| pyramid, 40 rows | 821 | 2.936 | 2.572 | 1.14x |
| pyramid, 50 rows | 1276 | 4.690 | 4.106 | 1.14x |
| crowd of 100 | 103 | 0.130 | 0.113 | 1.15x |
| crowd of 400 | 403 | 0.621 | 0.551 | 1.13x |
| crowd of 1000 | 1003 | 1.752 | 1.553 | 1.13x |
| crowd of 2000 | 2003 | 4.742 | 3.736 | 1.27x |
| crowd of 4000 | 4003 | 11.191 | 9.914 | 1.13x |

The gain is real but modest: 1.0x to 1.27x, about 15% on typical scenes. An early comparison that appeared to show 2x was an artefact of
measuring the old build while the machine was busy; the table above alternates the two builds precisely to avoid that.

Two tempting changes were tried and rejected. Building the contact rows directly in solve order (instead of building and reordering them)
changed the results: warm starting applies impulses to body velocities while the rows are built, so the order of construction is part of the
numerics. Tall-stack tests failed immediately. The solver passes themselves, now over half the step, are bound by the arithmetic of the rows;
speeding them up would mean restructuring the data layout, which was left alone.

## Reproducing

```bash
make bench                       # all tables above (about a minute)
./build/orbit_bench scaling      # one section: scaling, phases, broadphase, solver, features, queries
./build/orbit_bench all --quick  # a fast smoke run
```
