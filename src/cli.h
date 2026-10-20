#pragma once

#include <iosfwd>
#include <string>

namespace orbit {

struct CliOptions {
  std::string scenePath;
  int steps = 300;
  int every = 1;              // write a frame every N steps
  std::string outDir;         // directory for SVG frames; empty = no frames
  std::string csvPath;        // CSV trace file; empty = none
  double dt = 0.0;            // override timestep when > 0
  int width = 800;
  bool ascii = false;
  bool contacts = false;
  bool checksum = false;
  bool stats = false;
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
