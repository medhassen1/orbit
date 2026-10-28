#include "cli.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>
#include <algorithm>

#include "html.h"
#include "render.h"
#include "scene.h"
#include "trace.h"
#include "version.h"

namespace orbit {

const char* usageText() {
  return "usage: orbit <scene.txt> [options]\n"
         "\n"
         "options:\n"
         "  --steps N       number of simulation steps (default 300)\n"
         "  --dt SECONDS    override the scene timestep\n"
         "  --substeps N    split every step into N smaller ones (overrides the scene)\n"
         "  --no-sweep      turn continuous collision detection off\n"
         "  --out DIR       write SVG frames to DIR (frame_00000.svg, ...)\n"
         "  --every N       write a frame every N steps (default 1)\n"
         "  --width PX      SVG width in pixels (default 800)\n"
         "  --html FILE     write a self-contained HTML player containing every frame\n"
         "  --fps N         HTML playback speed (default 30)\n"
         "  --cols N        ASCII preview width (default 72)\n"
         "  --rows N        ASCII preview height (default 24)\n"
         "  --aabbs         draw bounding boxes in SVG frames\n"
         "  --motion        draw the path each body covers in the next step (bullets have orange outlines)\n"
         "  --csv FILE      write a CSV trace of every body at every frame step\n"
         "  --contacts      draw contact points in SVG frames\n"
         "  --ascii         print the final state as text art\n"
         "  --checksum      print a hash of the final state\n"
         "  --stats         print energy, momentum, contact, sleeping and joint statistics\n"
         "  --events        print sensor begin/end events\n"
         "  --contact-events  print when solid bodies start and stop touching, with impact speeds\n"
         "  --ray X0,Y0,X1,Y1 cast a ray through the final state and print what it hits (repeatable)\n"
         "  --no-joints     do not draw joints in SVG frames\n"
         "  --version       print the version\n"
         "  --help          show this message\n";
}

namespace {

bool parseInt(const std::string& s, int lo, int hi, int& out) {
  if (s.empty()) return false;
  char* end = nullptr;
  errno = 0;
  long v = std::strtol(s.c_str(), &end, 10);
  if (end != s.c_str() + s.size() || errno != 0 || v < lo || v > hi) return false;
  out = static_cast<int>(v);
  return true;
}

}  // namespace

bool parseArgs(int argc, const char* const* argv, CliOptions& out, std::string& error) {
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto value = [&](const char* name) -> const char* {
      if (i + 1 >= argc) {
        error = std::string(name) + " needs a value";
        return nullptr;
      }
      return argv[++i];
    };
    if (a == "--help" || a == "-h") {
      out.help = true;
    } else if (a == "--version") {
      out.version = true;
    } else if (a == "--ascii") {
      out.ascii = true;
    } else if (a == "--contacts") {
      out.contacts = true;
    } else if (a == "--checksum") {
      out.checksum = true;
    } else if (a == "--stats") {
      out.stats = true;
    } else if (a == "--events") {
      out.events = true;
    } else if (a == "--contact-events") {
      out.contactEvents = true;
    } else if (a == "--ray") {
      const char* v = value("--ray");
      if (!v) return false;
      double n[4];
      const char* p = v;
      bool ok = true;
      for (int k = 0; k < 4 && ok; ++k) {
        char* end = nullptr;
        n[k] = std::strtod(p, &end);
        ok = end != p && std::isfinite(n[k]) && (k == 3 ? *end == '\0' : *end == ',');
        if (ok && k < 3) p = end + 1;
      }
      if (!ok) {
        error = "--ray expects four comma-separated numbers: x0,y0,x1,y1";
        return false;
      }
      out.rays.push_back({{n[0], n[1]}, {n[2], n[3]}});
    } else if (a == "--no-joints") {
      out.hideJoints = true;
    } else if (a == "--aabbs") {
      out.aabbs = true;
    } else if (a == "--motion") {
      out.motion = true;
    } else if (a == "--no-sweep") {
      out.noSweep = true;
    } else if (a == "--substeps") {
      const char* v = value("--substeps");
      if (!v) return false;
      if (!parseInt(v, 1, 64, out.substeps)) {
        error = "--substeps expects an integer between 1 and 64";
        return false;
      }
    } else if (a == "--steps" || a == "--every" || a == "--width" || a == "--cols" || a == "--rows" || a == "--fps") {
      const char* v = value(a.c_str());
      if (!v) return false;
      int& target = a == "--steps" ? out.steps
                    : a == "--every" ? out.every
                    : a == "--width" ? out.width
                    : a == "--cols"  ? out.cols
                    : a == "--rows"  ? out.rows
                                     : out.fps;
      int lo = a == "--steps" ? 0 : (a == "--width" ? 64 : 1);
      int hi = a == "--width" ? 8192 : (a == "--cols" || a == "--rows" ? 400 : (a == "--fps" ? 240 : 10000000));
      if (!parseInt(v, lo, hi, target)) {
        error = a + " expects an integer between " + std::to_string(lo) + " and " + std::to_string(hi);
        return false;
      }
    } else if (a == "--dt") {
      const char* v = value("--dt");
      if (!v) return false;
      char* end = nullptr;
      out.dt = std::strtod(v, &end);
      if (*end != '\0' || !(out.dt > 0.0 && out.dt <= 0.1)) {
        error = "--dt expects a number in (0, 0.1]";
        return false;
      }
    } else if (a == "--html") {
      const char* v = value("--html");
      if (!v) return false;
      out.htmlPath = v;
    } else if (a == "--out") {
      const char* v = value("--out");
      if (!v) return false;
      out.outDir = v;
    } else if (a == "--csv") {
      const char* v = value("--csv");
      if (!v) return false;
      out.csvPath = v;
    } else if (!a.empty() && a[0] == '-') {
      error = "unknown option " + a;
      return false;
    } else if (out.scenePath.empty()) {
      out.scenePath = a;
    } else {
      error = "unexpected argument " + a;
      return false;
    }
  }
  if (!out.help && !out.version && out.scenePath.empty()) {
    error = "missing scene file";
    return false;
  }
  return true;
}

namespace {

std::string framePath(const std::string& dir, int index) {
  char name[32];
  std::snprintf(name, sizeof name, "frame_%05d.svg", index);
  return (std::filesystem::path(dir) / name).string();
}

}  // namespace

int runCli(const CliOptions& o, std::ostream& out, std::ostream& err) {
  if (o.help) {
    out << usageText();
    return 0;
  }
  if (o.version) {
    out << "orbit " << version() << "\n";
    return 0;
  }

  Scene scene;
  try {
    scene = loadSceneFile(o.scenePath);
  } catch (const std::exception& e) {
    err << "orbit: " << e.what() << "\n";
    return 1;
  }
  World& world = scene.world;
  if (o.dt > 0.0) world.settings.dt = o.dt;
  if (o.substeps > 0) world.settings.substeps = o.substeps;
  if (o.noSweep) world.settings.continuous = false;
  if (o.contactEvents) world.settings.recordContactEvents = true;
  const AABB view = scene.hasView ? scene.view : fitView(world);

  std::ofstream csvFile;
  std::unique_ptr<CsvTrace> trace;
  if (!o.csvPath.empty()) {
    csvFile.open(o.csvPath);
    if (!csvFile) {
      err << "orbit: cannot write " << o.csvPath << "\n";
      return 1;
    }
    trace = std::make_unique<CsvTrace>(csvFile);
  }
  if (!o.outDir.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(o.outDir, ec);
    if (ec) {
      err << "orbit: cannot create " << o.outDir << ": " << ec.message() << "\n";
      return 1;
    }
  }

  RenderOptions ro;
  ro.width = o.width;
  ro.showContacts = o.contacts;
  ro.showAabbs = o.aabbs;
  ro.showJoints = !o.hideJoints;
  ro.showMotion = o.motion;
  // Rays from the scene file come first, then those given on the command line.
  std::vector<RayArg> rays;
  for (const auto& r : scene.rays) rays.push_back({r.first, r.second});
  rays.insert(rays.end(), o.rays.begin(), o.rays.end());
  for (const RayArg& r : rays) ro.rays.emplace_back(r.from, r.to);
  std::vector<std::string> htmlFrames;
  const bool wantFrames = !o.outDir.empty() || !o.htmlPath.empty();
  const double e0 = world.totalEnergy();
  int frames = 0;
  long maxContacts = 0;
  double worstJoint = 0.0;
  long passes = 0, ccdBodies = 0, ccdHits = 0;
  double worstResidual = 0.0;

  auto emit = [&](int step) {
    if (trace) trace->sample(world);
    if (!wantFrames) return;
    ro.label = scene.title.empty() ? "step " + std::to_string(step) : scene.title + "  step " + std::to_string(step);
    const std::string svg = renderSvg(world, view, ro);
    if (!o.outDir.empty()) {
      std::ofstream f(framePath(o.outDir, frames));
      f << svg;
    }
    if (!o.htmlPath.empty()) htmlFrames.push_back(svg);
    ++frames;
  };

  emit(0);
  for (int step = 1; step <= o.steps; ++step) {
    world.step();
    maxContacts = std::max<long>(maxContacts, world.stats().contacts);
    passes += world.stats().solverIterations;
    ccdBodies += world.stats().ccdBodies;
    ccdHits += world.stats().ccdHits;
    worstResidual = std::max(worstResidual, world.stats().solverResidual);
    for (const Joint& j : world.joints()) worstJoint = std::max(worstJoint, j.positionError(world.bodies()));
    if (step % o.every == 0 || step == o.steps) emit(step);
  }

  out << "simulated " << world.bodies().size() << " bodies for " << o.steps << " steps (" << world.time() << " s)\n";
  if (!o.outDir.empty()) out << "wrote " << frames << " frames to " << o.outDir << "\n";
  if (!o.htmlPath.empty()) {
    std::ofstream h(o.htmlPath);
    if (!h) {
      err << "orbit: cannot write " << o.htmlPath << "\n";
      return 1;
    }
    h << renderHtmlPlayer(htmlFrames, o.fps, scene.title);
    out << "wrote HTML player with " << frames << " frames to " << o.htmlPath << "\n";
  }
  if (o.stats) {
    char buf[200];
    std::snprintf(buf, sizeof buf, "energy %.4f -> %.4f, kinetic %.4f, momentum (%.4f, %.4f), peak contacts %ld\n", e0,
                  world.totalEnergy(), world.kineticEnergy(), world.momentum().x, world.momentum().y, maxContacts);
    out << buf;
    std::size_t movable = 0;
    for (const Body& b : world.bodies()) movable += b.isDynamic() ? 1 : 0;
    std::snprintf(buf, sizeof buf, "sleeping %d of %zu dynamic bodies, %zu joints (worst error %.4f m), %zu sensor events\n",
                  world.sleepingCount(), movable, world.joints().size(), worstJoint, world.eventLog().size());
    out << buf;
    const double avgPasses = o.steps > 0 ? static_cast<double>(passes) / o.steps : 0.0;
    std::snprintf(buf, sizeof buf, "solver %.1f passes per step (worst residual %.2g), %ld swept body-steps, %ld stopped short\n", avgPasses,
                  worstResidual, ccdBodies, ccdHits);
    out << buf;
  }
  if (o.events) {
    auto label = [&](int id) {
      const std::string& n = world.body(id).name;
      return n.empty() ? "#" + std::to_string(id) : n;
    };
    for (const SensorEvent& e : world.eventLog()) {
      out << "step " << e.step << ": " << label(e.other) << (e.kind == SensorEvent::Kind::Begin ? " entered " : " left ")
          << label(e.sensor) << "\n";
    }
  }
  if (o.contactEvents) {
    auto label = [&](int id) {
      const std::string& n = world.body(id).name;
      return n.empty() ? "#" + std::to_string(id) : n;
    };
    for (const ContactEvent& e : world.contactEventLog()) {
      out << "step " << e.step << ": " << label(e.a) << " and " << label(e.b);
      if (e.kind == ContactEvent::Kind::Begin) {
        char buf[48];
        std::snprintf(buf, sizeof buf, " touched at %.2f m/s", e.impactSpeed);
        out << buf;
      } else if (e.kind == ContactEvent::Kind::End) {
        out << " separated";
      } else {
        out << " stay";
      }
      out << "\n";
    }
  }
  for (const RayArg& r : rays) {
    char buf[200];
    std::snprintf(buf, sizeof buf, "ray (%g, %g) -> (%g, %g): ", r.from.x, r.from.y, r.to.x, r.to.y);
    out << buf;
    RayHit hit;
    if (!world.rayCastClosest(r.from, r.to, hit)) {
      out << "no hit\n";
      continue;
    }
    const std::string& n = world.body(hit.body).name;
    std::snprintf(buf, sizeof buf, " at (%.3f, %.3f), fraction %.3f, normal (%.3f, %.3f)%s\n", hit.point.x, hit.point.y, hit.fraction,
                  hit.normal.x, hit.normal.y, hit.startedInside ? ", started inside" : "");
    out << "hit " << (n.empty() ? "#" + std::to_string(hit.body) : n) << buf;
  }
  if (o.checksum) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "checksum %016llx\n", static_cast<unsigned long long>(world.checksum()));
    out << buf;
  }
  if (o.ascii) out << renderAscii(world, view, o.cols, o.rows);
  return 0;
}

}  // namespace orbit
