// Measures solver quality: how tall a stack stands, how much energy a bounce
// gains, whether fast bodies tunnel, and how long a step takes. The numbers in
// docs/SOLVER.md come from this program.
//
//   orbit_measure [stack|bounce|tunnel|newton|cradle|chain|wall|mass|perf|all|check] [--scenes DIR]
//
// `check` runs the headline claims of docs/SOLVER.md as pass/fail assertions and
// exits non-zero if one fails; CI runs it.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "scene.h"
#include "world.h"

using namespace orbit;

namespace {

struct Args {
  std::string what = "all";
  std::string scenes = "scenes";
};

World groundWorld() {
  World w;
  BodyDef g;
  g.isStatic = true;
  g.position = {0, -0.5};
  g.friction = 0.7;
  g.restitution = 0.0;
  w.addBody(Shape::box(60, 1), g);
  return w;
}

// ---- stacks ---------------------------------------------------------------

struct StackResult {
  int boxes = 0;
  bool standing = false;
  double drift = 0.0;   // worst horizontal offset of any box from the centre line
  double tilt = 0.0;    // worst rotation in degrees
  double sink = 0.0;    // how far the top box sits below where it started
};

StackResult measureStack(int n, const WorldSettings& base, int steps) {
  World w = groundWorld();
  w.settings = base;
  for (int i = 0; i < n; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    d.friction = 0.5;
    d.restitution = 0.0;
    w.addBody(Shape::box(1, 1), d);
  }
  for (int s = 0; s < steps; ++s) w.step();
  StackResult r;
  r.boxes = n;
  for (int i = 1; i <= n; ++i) {
    const Body& b = w.body(i);
    r.drift = std::max(r.drift, std::fabs(b.position.x));
    r.tilt = std::max(r.tilt, std::fabs(b.angle) * 180.0 / 3.14159265358979);
  }
  r.sink = (n - 0.5) - w.body(n).position.y;
  r.standing = r.drift < 0.25 && r.tilt < 5.0 && std::fabs(r.sink) < 0.3;
  return r;
}

void printStacks(const char* label, const WorldSettings& settings) {
  std::printf("stack of unit boxes, 600 steps, friction 0.5 -- %s\n", label);
  std::printf("%-6s %-9s %-8s %-8s %-8s\n", "boxes", "standing", "drift", "tilt", "sink");
  for (int n : {3, 5, 8, 12, 16, 20, 24, 32, 40}) {
    const StackResult r = measureStack(n, settings, 600);
    std::printf("%-6d %-9s %-8.3f %-8.2f %-8.3f\n", r.boxes, r.standing ? "yes" : "NO", r.drift, r.tilt, r.sink);
  }
}

void runStack() {
  WorldSettings s;
  printStacks("defaults", s);
  s.substeps = 4;
  printStacks("4 substeps", s);
  s = WorldSettings{};
  s.relaxIterations = 4;
  printStacks("4 relax passes", s);
  s = WorldSettings{};
  s.warmStartScale = 0.9;
  printStacks("warm start scale 0.9", s);
}

// ---- bounces ----------------------------------------------------------------

// Drops a perfectly elastic ball and returns the height it reaches after the
// first bounce, divided by the drop height. Below 1 energy was lost, above 1
// the solver created energy.
double bounceRatio(double dropHeight, double dt) {
  World w = groundWorld();
  w.settings.dt = dt;
  BodyDef d;
  d.position = {0, 0.5 + dropHeight};
  d.restitution = 1.0;
  d.friction = 0.0;
  const int id = w.addBody(Shape::circle(0.5), d);
  w.body(0).restitution = 1.0;
  bool bounced = false;
  double peak = 0.0;
  double prevVy = 0.0;
  for (int s = 0; s < 6000; ++s) {
    w.step();
    const double vy = w.body(id).velocity.y;
    if (!bounced && prevVy < -1.0 && vy > 0.0) bounced = true;
    if (bounced) {
      peak = std::max(peak, w.body(id).position.y - 0.5);
      if (vy < 0.0 && peak > 0.0) break;
    }
    prevVy = vy;
  }
  return bounced ? peak / dropHeight : 0.0;
}

void runBounce() {
  std::printf("elastic ball (restitution 1) dropped on an elastic floor: rebound height / drop height\n");
  std::printf("%-12s %-12s %-10s\n", "drop (m)", "impact m/s", "ratio");
  for (double h : {1.0, 4.0, 10.0, 30.0, 100.0}) {
    std::printf("%-12.1f %-12.1f %-10.3f\n", h, std::sqrt(2.0 * 9.81 * h), bounceRatio(h, 1.0 / 60.0));
  }
}

// ---- tunnelling ------------------------------------------------------------------

bool tunnels(double speed, double wallThickness, bool bullet, int substeps) {
  (void)bullet;
  (void)substeps;
  World w;
  w.settings.gravity = {0, 0};
  BodyDef wall;
  wall.isStatic = true;
  wall.position = {10, 0};
  w.addBody(Shape::box(wallThickness, 20), wall);
  BodyDef ball;
  ball.position = {0, 0};
  ball.velocity = {speed, 0};
  ball.restitution = 0.0;
  const int id = w.addBody(Shape::circle(0.1), ball);
  for (int s = 0; s < 120; ++s) w.step();
  return w.body(id).position.x > 10.0 + wallThickness / 2.0;
}

void runTunnel() {
  std::printf("circle (r 0.1) shot at a 0.05 m wall at 60 steps/s: does it pass through?\n");
  std::printf("%-12s %-10s\n", "speed m/s", "tunnels");
  for (double v : {10.0, 30.0, 60.0, 120.0, 300.0, 1000.0}) {
    std::printf("%-12.0f %-10s\n", v, tunnels(v, 0.05, false, 1) ? "YES" : "no");
  }
}

// ---- scene based ----------------------------------------------------------------------

void runCradle(const std::string& dir) {
  Scene s = loadSceneFile(dir + "/cradle.txt");
  const double e0 = s.world.kineticEnergy();
  double worst = 0.0;
  for (int i = 0; i < 600; ++i) {
    s.world.step();
    worst = std::max(worst, s.world.kineticEnergy() / e0);
  }
  std::printf("cradle: kinetic energy final %.4f of initial, peak %.4f of initial\n", s.world.kineticEnergy() / e0, worst);
}

void runChain(const std::string& dir) {
  Scene s = loadSceneFile(dir + "/rope.txt");
  double worst = 0.0;
  for (int i = 0; i < 600; ++i) {
    s.world.step();
    for (const Joint& j : s.world.joints()) worst = std::max(worst, j.positionError(s.world.bodies()));
  }
  std::printf("rope scene: worst joint error over 600 steps %.4f m\n", worst);
}

// A striker hits a row of balls with no gaps at all. In an elastic collision of
// equal masses the striker stops and the far ball leaves with its speed.
void printNewton(bool sequential) {
  std::printf("tight Newton's cradle (balls touching), striker 5 m/s, restitution 1, no gravity, impacts %s\n",
              sequential ? "sequential" : "simultaneous");
  std::printf("%-7s %-14s %-14s %-12s\n", "balls", "last ball m/s", "others |v| sum", "KE ratio");
  for (int n : {3, 5, 8}) {
    World w;
    w.settings.gravity = {0, 0};
    w.settings.sequentialImpacts = sequential;
    for (int i = 0; i < n + 1; ++i) {
      BodyDef d;
      d.position = {i * 1.0, 0};
      d.restitution = 1.0;
      d.friction = 0.0;
      if (i == 0) d.velocity = {5, 0};
      w.addBody(Shape::circle(0.5), d);
    }
    const double e0 = w.kineticEnergy();
    for (int s = 0; s < 240; ++s) w.step();
    double others = 0.0;
    for (int i = 0; i < n; ++i) others += std::fabs(w.body(i).velocity.x);
    std::printf("%-7d %-14.3f %-14.3f %-12.4f\n", n, w.body(n).velocity.x, others, w.kineticEnergy() / e0);
  }
}

void runNewton() {
  printNewton(false);
  printNewton(true);
}

// A heavy chain pinned at one end and released from horizontal.
double chainError(int links, int jointIterations, int substeps) {
  World w;
  w.settings.jointPositionIterations = jointIterations;
  w.settings.substeps = substeps;
  BodyDef anchor;
  anchor.isStatic = true;
  const int a0 = w.addBody(Shape::box(0.2, 0.2), anchor);
  const double len = 0.5;
  int prev = a0;
  for (int i = 0; i < links; ++i) {
    BodyDef d;
    d.position = {(i + 0.5) * len, 0};
    d.filter.mask = 0;
    d.density = 1.0 + 0.5 * (i % 2);
    const int id = w.addBody(Shape::box(len, 0.1), d);
    JointDef j;
    j.type = JointType::Revolute;
    j.a = prev;
    j.b = id;
    j.localAnchorA = w.body(prev).toLocal({i * len, 0});
    j.localAnchorB = w.body(id).toLocal({i * len, 0});
    w.addJoint(j);
    prev = id;
  }
  double worst = 0.0;
  for (int s = 0; s < 300; ++s) {
    w.step();
    for (const Joint& j : w.joints()) worst = std::max(worst, j.positionError(w.bodies()));
  }
  return worst;
}

double sceneJointError(const std::string& path, int substeps, int jointIterations, int steps) {
  Scene s = loadSceneFile(path);
  s.world.settings.substeps = substeps;
  s.world.settings.jointPositionIterations = jointIterations;
  double worst = 0.0;
  for (int i = 0; i < steps; ++i) {
    s.world.step();
    for (const Joint& j : s.world.joints()) worst = std::max(worst, j.positionError(s.world.bodies()));
  }
  return worst;
}

void runWhipScene(const std::string& dir) {
  std::printf("scenes/whip.txt (30 links and a weight), worst joint error over 5 s (metres)\n");
  std::printf("%-28s %-10s\n", "settings", "error");
  const std::string path = dir + "/whip.txt";
  std::printf("%-28s %-10.4f\n", "1 step, 8 passes", sceneJointError(path, 1, 8, 300));
  std::printf("%-28s %-10.4f\n", "1 step, 30 passes", sceneJointError(path, 1, 30, 300));
  std::printf("%-28s %-10.4f\n", "2 substeps, 8 passes", sceneJointError(path, 2, 8, 300));
  std::printf("%-28s %-10.4f\n", "4 substeps, 8 passes", sceneJointError(path, 4, 8, 300));
}

void runWhip() {
  std::printf("chain pinned at one end, released from horizontal: worst joint error over 5 s\n");
  std::printf("%-7s %-22s %-22s %-22s\n", "links", "8 passes, 1 step", "30 passes, 1 step", "8 passes, 4 substeps");
  for (int n : {12, 30, 60}) {
    std::printf("%-7d %-22.4f %-22.4f %-22.4f\n", n, chainError(n, 8, 1), chainError(n, 30, 1), chainError(n, 8, 4));
  }
}

// ---- mass ratios -----------------------------------------------------------------------

// A crate whose density is `ratio` times that of the two crates under it. The top
// crate's height after 10 s is compared with where it should sit: a negative sag
// means the stack threw it upwards.
double massRatioSag(double ratio, const WorldSettings& settings) {
  World w = groundWorld();
  w.settings = settings;
  w.settings.allowSleeping = false;
  for (int i = 0; i < 3; ++i) {
    BodyDef d;
    d.position = {0, 0.5 + i};
    d.restitution = 0.0;
    d.density = i == 2 ? ratio : 1.0;
    w.addBody(Shape::box(1, 1), d);
  }
  for (int s = 0; s < 600; ++s) w.step();
  return 2.5 - w.body(3).position.y;
}

void runMass() {
  std::printf("heavy crate on two light ones, sag of the top crate after 10 s in metres (negative: thrown upwards)\n");
  std::printf("%-14s %-10s %-12s %-12s %-14s %-12s\n", "density ratio", "defaults", "warm x0.9", "warm x0.7", "8 relax passes", "4 substeps");
  WorldSettings relax;
  relax.relaxIterations = 8;
  WorldSettings sub;
  sub.substeps = 4;
  WorldSettings w9, w7;
  w9.warmStartScale = 0.9;
  w7.warmStartScale = 0.7;
  for (double ratio : {1.0, 5.0, 20.0, 50.0, 100.0, 500.0}) {
    std::printf("%-14g %-10.3f %-12.3f %-12.3f %-14.3f %-12.3f\n", ratio, massRatioSag(ratio, WorldSettings{}), massRatioSag(ratio, w9),
                massRatioSag(ratio, w7), massRatioSag(ratio, relax), massRatioSag(ratio, sub));
  }
}

// ---- brick wall ------------------------------------------------------------------------

void runWall(const std::string& dir) {
  std::printf("running-bond brick wall (scenes/wall.txt), 20 s: how far the worst brick has crept\n");
  std::printf("%-26s %-12s %-10s\n", "settings", "creep (m)", "asleep");
  struct Row {
    const char* name;
    int substeps;
    int iterations;
    bool block;
  };
  for (const Row& r : {Row{"1 step, 20 iterations", 1, 20, true}, Row{"1 step, 40 iterations", 1, 40, true},
                       Row{"1 step, no block solver", 1, 20, false}, Row{"2 substeps", 2, 20, true}, Row{"4 substeps", 4, 20, true}}) {
    Scene sc = loadSceneFile(dir + "/wall.txt");
    World& w = sc.world;
    w.settings.substeps = r.substeps;
    w.settings.iterations = r.iterations;
    w.settings.blockSolver = r.block;
    const std::vector<Body> start = w.bodies();
    for (int i = 0; i < 1200; ++i) w.step();
    double creep = 0.0;
    int total = 0;
    for (std::size_t k = 0; k < start.size(); ++k) {
      if (!start[k].isDynamic()) continue;
      ++total;
      creep = std::max(creep, length(w.body(static_cast<int>(k)).position - start[k].position));
    }
    std::printf("%-26s %-12.4f %d / %d\n", r.name, creep, w.sleepingCount(), total);
  }
}

// ---- performance -----------------------------------------------------------------------

double perfBalls(const WorldSettings& settings, int& contacts) {
  World w = groundWorld();
  w.settings = settings;
  BodyDef wl;
  wl.isStatic = true;
  wl.position = {-10.5, 10};
  w.addBody(Shape::box(1, 22), wl);
  wl.position = {10.5, 10};
  w.addBody(Shape::box(1, 22), wl);
  for (int row = 0; row < 10; ++row) {
    for (int col = 0; col < 20; ++col) {
      BodyDef d;
      d.position = {-9.5 + col * 1.0 + (row % 2) * 0.05, 1.0 + row * 1.05};
      d.restitution = 0.1;
      w.addBody(Shape::circle(0.45), d);
    }
  }
  const auto t0 = std::chrono::steady_clock::now();
  const int steps = 600;
  for (int s = 0; s < steps; ++s) w.step();
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  contacts = w.stats().contacts;
  return ms / steps;
}

void runPerf() {
  std::printf("200 balls dropped into a box, 600 steps\n");
  std::printf("%-28s %-12s %-10s\n", "settings", "ms / step", "contacts");
  struct Row {
    const char* name;
    WorldSettings s;
  };
  std::vector<Row> rows;
  rows.push_back({"defaults", WorldSettings{}});
  WorldSettings s = WorldSettings{};
  s.relaxIterations = 4;
  rows.push_back({"4 relax passes", s});
  s = WorldSettings{};
  s.continuous = false;
  rows.push_back({"no sweeping", s});
  s = WorldSettings{};
  s.blockSolver = false;
  rows.push_back({"no block solver", s});
  s = WorldSettings{};
  s.substeps = 4;
  rows.push_back({"4 substeps", s});
  s = WorldSettings{};
  s.solverTolerance = 1e-4;
  rows.push_back({"tolerance 1e-4", s});
  for (const Row& r : rows) {
    int contacts = 0;
    const double ms = perfBalls(r.s, contacts);
    std::printf("%-28s %-12.3f %-10d\n", r.name, ms, contacts);
  }
}

// ---- check mode ----------------------------------------------------------------------------

struct Checker {
  int failures = 0;
  void expect(bool ok, const char* what, double value) {
    std::printf("%s %-62s %g\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++failures;
  }
};

// The headline claims of docs/SOLVER.md as pass/fail assertions, so CI notices if one stops being true.
int runCheck(const std::string& dir) {
  Checker c;
  const StackResult tall = measureStack(40, WorldSettings{}, 600);
  c.expect(tall.standing && tall.tilt < 0.5, "a stack of 40 boxes stands (tilt in degrees)", tall.tilt);
  c.expect(tall.sink < 0.3, "...and sags less than 30 cm (metres)", tall.sink);
  for (double h : {1.0, 10.0, 30.0}) {
    const double r = bounceRatio(h, 1.0 / 60.0);
    char label[96];
    std::snprintf(label, sizeof label, "an elastic ball dropped from %g m rebounds to its height (ratio)", h);
    c.expect(r > 0.99 && r < 1.01, label, r);
  }
  for (double v : {30.0, 300.0, 1000.0}) {
    char label[96];
    std::snprintf(label, sizeof label, "a %g m/s shot does not tunnel through a 5 cm wall", v);
    c.expect(!tunnels(v, 0.05, false, 1), label, v);
  }
  for (bool sequential : {false, true}) {
    World w;
    w.settings.gravity = {0, 0};
    w.settings.sequentialImpacts = sequential;
    for (int i = 0; i < 5; ++i) {
      BodyDef d;
      d.position = {i * 1.0, 0};
      d.restitution = 1.0;
      d.friction = 0.0;
      if (i == 0) d.velocity = {5, 0};
      w.addBody(Shape::circle(0.5), d);
    }
    const double e0 = w.kineticEnergy();
    for (int i = 0; i < 240; ++i) w.step();
    c.expect(w.kineticEnergy() / e0 > 0.98 && w.kineticEnergy() / e0 < 1.02,
             sequential ? "sequential impacts conserve energy in a tight row (ratio)" : "simultaneous impacts conserve energy in a tight row (ratio)",
             w.kineticEnergy() / e0);
    if (sequential) c.expect(std::fabs(w.body(4).velocity.x - 5.0) < 1e-6, "...and the last ball leaves at the striker's speed (m/s)", w.body(4).velocity.x);
  }
  WorldSettings four;
  four.substeps = 4;
  c.expect(chainError(60, 8, 4) < 0.01, "a 60 link chain stays within 1 cm with 4 substeps (metres)", chainError(60, 8, 4));
  c.expect(sceneJointError(dir + "/whip.txt", 1, 8, 300) > 3.0 * sceneJointError(dir + "/whip.txt", 4, 8, 300),
           "substeps cut the whip's joint error by more than 3x (ratio of errors)",
           sceneJointError(dir + "/whip.txt", 1, 8, 300) / sceneJointError(dir + "/whip.txt", 4, 8, 300));
  c.expect(massRatioSag(100.0, four) > -0.01 && massRatioSag(100.0, four) < 0.05, "a 100:1 stack stands with 4 substeps (sag in metres)",
           massRatioSag(100.0, four));
  std::printf("%d failure%s\n", c.failures, c.failures == 1 ? "" : "s");
  return c.failures == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--scenes") && i + 1 < argc) a.scenes = argv[++i];
    else a.what = argv[i];
  }
  if (a.what == "check") return runCheck(a.scenes);
  const bool all = a.what == "all";
  if (all || a.what == "stack") runStack();
  if (all || a.what == "bounce") runBounce();
  if (all || a.what == "tunnel") runTunnel();
  if (all || a.what == "cradle") runCradle(a.scenes);
  if (all || a.what == "chain") {
    runChain(a.scenes);
    runWhip();
    runWhipScene(a.scenes);
  }
  if (all || a.what == "newton") runNewton();
  if (all || a.what == "wall") runWall(a.scenes);
  if (all || a.what == "mass") runMass();
  if (all || a.what == "perf") runPerf();
  return 0;
}
