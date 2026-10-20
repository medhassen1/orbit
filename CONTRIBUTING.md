# Contributing

## Build and test

```bash
make test      # configure with -Werror, build, run the unit tests
make asan      # same under AddressSanitizer and UBSan
```

Both must pass before a push. The test suite is a single executable
(`orbit_tests`); pass a substring to run a subset: `./build/orbit_tests world_`.

## Conventions

* C++17, no external dependencies, no exceptions in the simulation hot path
  (the shape and scene layers throw on bad input only).
* Everything lives in `namespace orbit`; headers in `src/` are the API.
* Physics changes need a test that would fail without them. If a change moves
  a numeric threshold, say why in the commit message.
* Keep the simulation deterministic: no `std::unordered_*` iteration, no
  uninitialised memory, no time or random sources.
* One logical change per commit, imperative subject line.

## Adding a scene

Drop a `.txt` file in `scenes/`. `tests/test_scenes.cpp` loads every scene and
checks it stays finite after 300 steps; add a dedicated test if the scene has
behaviour worth pinning down.
