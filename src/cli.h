#pragma once

#include <iosfwd>
#include <string>
#include <vector>

#include "vec2.h"

namespace orbit {

// A ray to cast through the final state of the simulation.
struct RayArg {
  Vec2 from;
  Vec2 to;
};

struct CliOptions {
  std::string scenePath;
  int steps = 300;
  int every = 1;              // write a frame every N steps
  std::string outDir;         // directory for SVG frames; empty = no frames
  std::string csvPath;        // CSV trace file; empty = none
  double dt = 0.0;            // override timestep when > 0
  int substeps = 0;           // override the scene's substeps when > 0
  bool noSweep = false;       // turn continuous collision detection off
  int width = 800;
  int cols = 72;              // ASCII preview size
  int rows = 24;
  std::string htmlPath;       // self-contained HTML player; empty = none
  int fps = 30;               // playback speed for the HTML player
  bool aabbs = false;
  bool ascii = false;
  bool contacts = false;
  bool checksum = false;
  bool stats = false;
  bool events = false;       // print the sensor event log
  bool contactEvents = false;  // record and print when solid bodies start and stop touching
  std::vector<RayArg> rays;    // rays to cast at the end, printing what they hit
  bool hideJoints = false;   // leave joints out of SVG frames
  bool motion = false;       // draw each body's path over the next step in SVG frames
  bool help = false;
  bool version = false;
};

// Parses argv. On failure returns false and fills `error`.
bool parseArgs(int argc, const char* const* argv, CliOptions& out, std::string& error);

const char* usageText();

// Runs the command described by `options`; returns the process exit code
// (0 success, 1 runtime failure). Normal output goes to `out`, problems to `err`.
int runCli(const CliOptions& options, std::ostream& out, std::ostream& err);

}  // namespace orbit
