#include "cli.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>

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
         "  --out DIR       write SVG frames to DIR (frame_00000.svg, ...)\n"
         "  --every N       write a frame every N steps (default 1)\n"
         "  --width PX      SVG width in pixels (default 800)\n"
         "  --csv FILE      write a CSV trace of every body at every frame step\n"
         "  --contacts      draw contact points in SVG frames\n"
         "  --ascii         print the final state as text art\n"
         "  --checksum      print a hash of the final state\n"
         "  --stats         print energy, momentum and contact statistics\n"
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
    } else if (a == "--steps" || a == "--every" || a == "--width") {
      const char* v = value(a.c_str());
      if (!v) return false;
      int& target = a == "--steps" ? out.steps : (a == "--every" ? out.every : out.width);
      int lo = a == "--steps" ? 0 : (a == "--width" ? 64 : 1);
      int hi = a == "--width" ? 8192 : 10000000;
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
