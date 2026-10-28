// Throughput benchmarks for the engine: how step time grows with the number of bodies, what
// the broadphase costs, what solver iterations and substeps buy, and what the extra features
// (joints, soft bodies, compounds, ray casts) cost. docs/BENCHMARKS.md holds the numbers.
//
//   orbit_bench [scaling|phases|broadphase|solver|features|queries|all] [--quick] [--markdown]
//
// Everything runs on one thread. Timings are the median over several steps (and the best of a
// few repetitions), so a busy machine shows up as noise rather than a trend; run on a quiet one.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "broadphase.h"
#include "softbody.h"
#include "world.h"

using namespace orbit;

namespace {

struct Options {
  std::string what = "all";
  bool quick = false;
};

using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v.empty() ? 0.0 : v[v.size() / 2];
}

// Small deterministic generator so scenes are identical from run to run.
struct Lcg {
  unsigned long long s = 0x9E3779B97F4A7C15ull;
  double next() {
    s = s * 6364136223846793005ull + 1442695040888963407ull;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double range(double lo, double hi) { return lo + (hi - lo) * next(); }
};

World ground(double halfWidth = 60.0) {
  World w;
  w.settings.allowSleeping = false;  // measure the work, not the savings from sleeping
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.friction = 0.7;
  g.restitution = 0.0;
  w.addBody(Shape::box(halfWidth * 2, 1), g);
  return w;
}

// A pyramid of unit boxes, `rows` high (rows * (rows + 1) / 2 bodies).
World pyramid(int rows) {
  World w = ground(std::max(30.0, rows * 1.2));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < rows - r; ++c) {
      BodyDef d;
      d.position = {(c - (rows - r - 1) * 0.5) * 1.02, 0.5 + r * 1.0};
      d.friction = 0.6;
      d.restitution = 0.0;
      w.addBody(Shape::box(1, 1), d);
    }
  }
  return w;
}

// `n` balls and boxes dropped into an open box, so there are always lots of contacts.
World crowd(int n) {
  const double side = std::sqrt(static_cast<double>(n)) * 0.55 + 4.0;
  World w = ground(side + 2.0);
  for (double sign : {-1.0, 1.0}) {
    BodyDef wall;
    wall.isStatic = true;
    wall.position = {sign * (side + 0.25), side};
    w.addBody(Shape::box(0.5, side * 2 + 4), wall);
  }
  Lcg rng;
  for (int i = 0; i < n; ++i) {
    BodyDef d;
    d.position = {rng.range(-side, side), 1.0 + 0.55 * (i / std::max(1, static_cast<int>(side * 1.8))) + rng.range(0, 0.2)};
    d.restitution = 0.1;
    d.friction = 0.5;
    if (i % 3 == 0) w.addBody(Shape::box(0.7, 0.7), d);
    else w.addBody(Shape::circle(0.35), d);
  }
  return w;
}

struct StepStatsRow {
  double medianMs = 0.0;
  StepTimings phases;  // averaged over the measured steps
  int contacts = 0;
  int bodies = 0;
};

// Warms the world up, then times `measure` steps.
StepStatsRow timeSteps(World& w, int warmup, int measure, bool wantPhases = false) {
  for (int i = 0; i < warmup; ++i) w.step();
  w.settings.profile = wantPhases;
  std::vector<double> times;
  StepTimings sum;
  int contacts = 0;
  for (int i = 0; i < measure; ++i) {
    const auto t0 = Clock::now();
    w.step();
    times.push_back(msSince(t0));
    contacts = std::max(contacts, w.stats().contacts);
    if (wantPhases) {
      const StepTimings& t = w.timings();
      sum.pressure += t.pressure; sum.forces += t.forces; sum.collide += t.collide; sum.prepare += t.prepare; sum.solve += t.solve;
      sum.sweep += t.sweep; sum.integrate += t.integrate; sum.relax += t.relax; sum.events += t.events;
      sum.cache += t.cache; sum.joints += t.joints; sum.sleeping += t.sleeping;
    }
  }
  StepStatsRow row;
  row.medianMs = median(times);
  const double k = 1.0 / std::max(1, measure);
  row.phases = {sum.pressure * k, sum.forces * k, sum.collide * k, sum.prepare * k, sum.solve * k, sum.sweep * k,
                sum.integrate * k, sum.relax * k, sum.events * k, sum.cache * k, sum.joints * k, sum.sleeping * k};
  row.contacts = contacts;
  row.bodies = static_cast<int>(w.bodies().size());
  return row;
}

// Best of `reps` fresh runs (a world is rebuilt each time so they are independent).
template <typename Make>
StepStatsRow best(int reps, Make make, int warmup, int measure, bool phases = false) {
  StepStatsRow bestRow;
  bestRow.medianMs = 1e300;
  for (int r = 0; r < reps; ++r) {
    World w = make();
    StepStatsRow row = timeSteps(w, warmup, measure, phases);
    if (row.medianMs < bestRow.medianMs) bestRow = row;
  }
  return bestRow;
}

void header(const char* title, const char* columns, const char* rule) {
  std::printf("\n### %s\n\n%s\n%s\n", title, columns, rule);
}

// ---- scaling -----------------------------------------------------------------

void runScaling(const Options& o) {
  header("Step time against number of bodies", "| scene | bodies | contacts | ms per step | steps per second | us per body |",
         "| --- | ---: | ---: | ---: | ---: | ---: |");
  const std::vector<int> rows = o.quick ? std::vector<int>{6, 12} : std::vector<int>{8, 16, 24, 32, 40, 50};
  for (int r : rows) {
    const StepStatsRow s = best(o.quick ? 1 : 3, [&] { return pyramid(r); }, 30, o.quick ? 20 : 60);
    std::printf("| pyramid, %d rows | %d | %d | %.3f | %.0f | %.2f |\n", r, s.bodies, s.contacts, s.medianMs, 1000.0 / s.medianMs,
                1000.0 * s.medianMs / s.bodies);
  }
  const std::vector<int> crowds = o.quick ? std::vector<int>{50, 200} : std::vector<int>{100, 400, 1000, 2000, 4000};
  for (int n : crowds) {
    const StepStatsRow s = best(o.quick ? 1 : 3, [&] { return crowd(n); }, 150, o.quick ? 20 : 60);
    std::printf("| crowd of %d | %d | %d | %.3f | %.0f | %.2f |\n", n, s.bodies, s.contacts, s.medianMs, 1000.0 / s.medianMs,
                1000.0 * s.medianMs / s.bodies);
  }
}

// ---- phases ----------------------------------------------------------------

void runPhases(const Options& o) {
  header("Where a step spends its time", "| scene | bodies | ms/step | collide | prepare | solve | sweep | integrate | cache | sleeping | other |",
         "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
  struct Case {
    std::string name;
    World (*make)(int);
    int size;
  };
  const int rows = o.quick ? 10 : 32, crowdSize = o.quick ? 200 : 1000;
  const Case cases[] = {{"pyramid, " + std::to_string(rows) + " rows", [](int n) { return pyramid(n); }, rows},
                        {"crowd of " + std::to_string(crowdSize), [](int n) { return crowd(n); }, crowdSize}};
  for (const Case& c : cases) {
    World w = c.make(c.size);
    const StepStatsRow s = timeSteps(w, c.size > 100 ? 150 : 30, o.quick ? 20 : 60, true);
    const StepTimings& t = s.phases;
    const double total = std::max(1e-9, t.total());
    auto pct = [&](double v) { return 100.0 * v / total; };
    const double other = t.pressure + t.forces + t.relax + t.events + t.joints;
    std::printf("| %s | %d | %.3f | %.0f%% | %.0f%% | %.0f%% | %.0f%% | %.0f%% | %.0f%% | %.0f%% | %.0f%% |\n", c.name.c_str(), s.bodies,
                t.total(), pct(t.collide), pct(t.prepare), pct(t.solve), pct(t.sweep), pct(t.integrate), pct(t.cache), pct(t.sleeping),
                pct(other));
  }
}

// ---- broadphase ---------------------------------------------------------------

void runBroadphase(const Options& o) {
  header("Broadphase: sweep and prune against brute force", "| bodies | pairs | sweep and prune (ms) | brute force (ms) | speedup |",
         "| ---: | ---: | ---: | ---: | ---: |");
  const std::vector<int> counts = o.quick ? std::vector<int>{100, 400} : std::vector<int>{100, 400, 1600, 6400};
  for (int n : counts) {
    World w = ground(100.0);
    Lcg rng;
    const double side = std::sqrt(static_cast<double>(n)) * 1.5;
    for (int i = 0; i < n; ++i) {
      BodyDef d;
      d.position = {rng.range(-side, side), rng.range(0, side)};
      w.addBody(Shape::circle(0.5), d);
    }
    const int reps = n >= 1600 ? 3 : 20;
    std::vector<double> fast, slow;
    std::size_t pairs = 0;
    for (int r = 0; r < reps; ++r) {
      auto t0 = Clock::now();
      pairs = findPairs(w.bodies()).size();
      fast.push_back(msSince(t0));
      t0 = Clock::now();
      const std::size_t check = findPairsBruteForce(w.bodies()).size();
      slow.push_back(msSince(t0));
      if (check != pairs) std::printf("MISMATCH %zu vs %zu\n", check, pairs);
    }
    std::printf("| %d | %zu | %.3f | %.3f | %.1fx |\n", n, pairs, median(fast), median(slow), median(slow) / std::max(1e-9, median(fast)));
  }
}

// ---- solver settings ---------------------------------------------------------

double drift(const World& w, const std::vector<Vec2>& start) {
  double worst = 0.0;
  for (std::size_t i = 1; i < start.size(); ++i) worst = std::max(worst, length(w.bodies()[i].position - start[i]));
  return worst;
}

void runSolver(const Options& o) {
  const int rows = o.quick ? 8 : 20;
  header(("Solver iterations (pyramid of " + std::to_string(rows) + " rows)").c_str(), "| iterations | ms per step | worst drift after 3 s (m) |", "| ---: | ---: | ---: |");
  for (int iterations : {4, 8, 12, 20, 40}) {
    World w = pyramid(rows);
    w.settings.iterations = iterations;
    std::vector<Vec2> start;
    for (const Body& b : w.bodies()) start.push_back(b.position);
    const StepStatsRow s = timeSteps(w, 10, o.quick ? 20 : 60);
    for (int i = 0; i < 100; ++i) w.step();
    std::printf("| %d | %.3f | %.4f |\n", iterations, s.medianMs, drift(w, start));
  }
  header("Substeps (same pyramid)", "| substeps | ms per step | worst drift after 3 s (m) |", "| ---: | ---: | ---: |");
  for (int substeps : {1, 2, 4, 8}) {
    World w = pyramid(rows);
    w.settings.substeps = substeps;
    std::vector<Vec2> start;
    for (const Body& b : w.bodies()) start.push_back(b.position);
    const StepStatsRow s = timeSteps(w, 10, o.quick ? 20 : 60);
    for (int i = 0; i < 100; ++i) w.step();
    std::printf("| %d | %.3f | %.4f |\n", substeps, s.medianMs, drift(w, start));
  }
  header("Block solver and warm starting (same pyramid)", "| setting | ms per step | worst drift after 3 s (m) |", "| --- | ---: | ---: |");
  for (int mode = 0; mode < 3; ++mode) {
    World w = pyramid(rows);
    w.settings.blockSolver = mode != 1;
    w.settings.warmStarting = mode != 2;
    std::vector<Vec2> start;
    for (const Body& b : w.bodies()) start.push_back(b.position);
    const StepStatsRow s = timeSteps(w, 10, o.quick ? 20 : 60);
    for (int i = 0; i < 100; ++i) w.step();
    const char* names[] = {"defaults", "block solver off", "warm starting off"};
    std::printf("| %s | %.3f | %.4f |\n", names[mode], s.medianMs, drift(w, start));
  }
}

// ---- features ---------------------------------------------------------------------

World chain(int links) {
  World w = ground();
  BodyDef hook;
  hook.isStatic = true;
  hook.position = {0, 40};
  int prev = w.addBody(Shape::box(0.2, 0.2), hook);
  for (int i = 0; i < links; ++i) {
    BodyDef d;
    d.position = {0.3 * (i + 1), 40};
    d.restitution = 0.0;
    const int id = w.addBody(Shape::box(0.3, 0.1), d);
    JointDef j;
    j.type = JointType::Revolute;
    j.a = prev;
    j.b = id;
    j.localAnchorA = w.body(prev).toLocal({0.3 * i + (i == 0 ? 0.0 : 0.15), 40});
    j.localAnchorB = w.body(id).toLocal({0.3 * i + (i == 0 ? 0.0 : 0.15), 40});
    w.addJoint(j);
    prev = id;
  }
  return w;
}

World compounds(int n) {
  World w = ground();
  Lcg rng;
  for (int i = 0; i < n; ++i) {
    BodyDef d;
    d.position = {rng.range(-10, 10), 1.0 + 1.2 * i / 8.0};
    d.angle = rng.range(0, 6.28);
    FixtureDef a, b, c;
    a.shape = Shape::box(0.8, 0.2);
    b.shape = Shape::box(0.2, 0.8);
    b.offset = {0, -0.5};
    c.shape = Shape::circle(0.15);
    c.offset = {0.5, 0.0};
    w.addBody(Body::createCompound({a, b, c}, d));
  }
  return w;
}

World plainBoxes(int n) {
  World w = ground();
  Lcg rng;
  for (int i = 0; i < n; ++i) {
    BodyDef d;
    d.position = {rng.range(-10, 10), 1.0 + 1.2 * i / 8.0};
    d.angle = rng.range(0, 6.28);
    w.addBody(Shape::box(0.8, 0.5), d);
  }
  return w;
}

World softScene(int cloth) {
  World w = ground();
  ClothDef c;
  c.origin = {-3, 12};
  c.width = 6;
  c.height = 6;
  c.columns = cloth;
  c.rows = cloth;
  makeCloth(w, c);
  BlobDef b;
  b.center = {0, 4};
  b.segments = 24;
  makeBlob(w, b);
  return w;
}

void runFeatures(const Options& o) {
  header("Cost of features", "| scene | bodies | joints | ms per step |", "| --- | ---: | ---: | ---: |");
  struct Row {
    std::string name;
    World world;
  };
  std::vector<Row> rows;
  rows.push_back({"chain of 60 links", chain(60)});
  rows.push_back({"chain of 200 links", chain(200)});
  rows.push_back({"cloth 12x12 and a blob", softScene(12)});
  rows.push_back({"cloth 24x24 and a blob", softScene(24)});
  rows.push_back({"150 plain boxes", plainBoxes(150)});
  rows.push_back({"50 compounds of 3 parts (150 shapes)", compounds(50)});
  for (Row& r : rows) {
    r.world.settings.allowSleeping = false;
    const StepStatsRow s = timeSteps(r.world, o.quick ? 10 : 60, o.quick ? 20 : 60);
    std::printf("| %s | %d | %zu | %.3f |\n", r.name.c_str(), s.bodies, r.world.joints().size(), s.medianMs);
  }
  header("Substeps cost on a chain (60 links)", "| substeps | ms per step |", "| ---: | ---: |");
  for (int substeps : {1, 2, 4}) {
    World w = chain(60);
    w.settings.substeps = substeps;
    std::printf("| %d | %.3f |\n", substeps, timeSteps(w, 10, o.quick ? 20 : 60).medianMs);
  }
}

// ---- queries ----------------------------------------------------------------------

void runQueries(const Options& o) {
  header("Queries (linear scan over all bodies)", "| bodies | ray cast (us) | point query (us) | circle query (us) |", "| ---: | ---: | ---: | ---: |");
  const std::vector<int> counts = o.quick ? std::vector<int>{100, 400} : std::vector<int>{100, 400, 1600, 6400};
  for (int n : counts) {
    World w = ground(100.0);
    Lcg rng;
    const double side = std::sqrt(static_cast<double>(n)) * 1.5;
    for (int i = 0; i < n; ++i) {
      BodyDef d;
      d.position = {rng.range(-side, side), rng.range(0, side)};
      d.angle = rng.range(0, 6.28);
      w.addBody(i % 2 ? Shape::box(0.8, 0.5) : Shape::circle(0.4), d);
    }
    const int iterations = o.quick ? 200 : 2000;
    double sink = 0.0;
    auto t0 = Clock::now();
    for (int i = 0; i < iterations; ++i) {
      RayHit h;
      const double y = rng.range(0, side);
      if (w.rayCastClosest({-side, y}, {side, y}, h)) sink += h.fraction;
    }
    const double rayUs = 1000.0 * msSince(t0) / iterations;
    t0 = Clock::now();
    for (int i = 0; i < iterations; ++i) sink += static_cast<double>(w.queryPoint({rng.range(-side, side), rng.range(0, side)}).size());
    const double pointUs = 1000.0 * msSince(t0) / iterations;
    t0 = Clock::now();
    for (int i = 0; i < iterations; ++i) sink += static_cast<double>(w.queryCircle({rng.range(-side, side), rng.range(0, side)}, 1.0).size());
    const double circleUs = 1000.0 * msSince(t0) / iterations;
    std::printf("| %d | %.2f | %.2f | %.2f |\n", n, rayUs, pointUs, circleUs);
    if (sink < 0) std::printf("(never printed)\n");
  }
}

std::string cpuName() {
  std::ifstream f("/proc/cpuinfo");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("model name", 0) == 0) {
      const std::size_t colon = line.find(':');
      if (colon != std::string::npos) return line.substr(colon + 2);
    }
  }
  return "unknown CPU";
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--quick")) o.quick = true;
    else if (!std::strcmp(argv[i], "--markdown")) continue;  // output is always markdown
    else if (!std::strcmp(argv[i], "--help")) {
      std::printf("usage: orbit_bench [scaling|phases|broadphase|solver|features|queries|all] [--quick]\n");
      return 0;
    } else o.what = argv[i];
  }
  std::printf("## Benchmarks\n\nCPU: %s, single thread%s\n", cpuName().c_str(), o.quick ? " (quick mode: short runs, noisy)" : "");
  const bool all = o.what == "all";
  if (all || o.what == "scaling") runScaling(o);
  if (all || o.what == "phases") runPhases(o);
  if (all || o.what == "broadphase") runBroadphase(o);
  if (all || o.what == "solver") runSolver(o);
  if (all || o.what == "features") runFeatures(o);
  if (all || o.what == "queries") runQueries(o);
  return 0;
}
