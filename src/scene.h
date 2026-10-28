#pragma once

#include <istream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "aabb.h"
#include "world.h"

namespace orbit {

// Thrown for any problem in a scene file; the message includes the line number.
class SceneError : public std::runtime_error {
 public:
  SceneError(int line, const std::string& message)
      : std::runtime_error("line " + std::to_string(line) + ": " + message), line_(line) {}
  int line() const { return line_; }

 private:
  int line_;
};

struct Scene {
  World world;
  bool hasView = false;
  AABB view;  // only meaningful when hasView
  std::string title;
  std::vector<std::pair<Vec2, Vec2>> rays;  // `ray` lines: drawn in every frame, and printed by the command line tool
};

// Parses the text scene format described in docs/SCENE_FORMAT.md.
Scene parseScene(const std::string& text);
Scene parseScene(std::istream& in);
// Reads a scene from disk; throws SceneError or std::runtime_error when the file cannot be read.
Scene loadSceneFile(const std::string& path);

}  // namespace orbit
