#include "scene.h"

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

namespace orbit {

namespace {

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::string cur;
  for (char ch : s) {
    if (ch == sep) {
      out.push_back(cur);
      cur.clear();
    } else {
      cur += ch;
    }
  }
  out.push_back(cur);
  return out;
}

double parseNumber(int line, const std::string& text, const std::string& what) {
  if (text.empty()) throw SceneError(line, "missing number for " + what);
  char* end = nullptr;
  errno = 0;
  double v = std::strtod(text.c_str(), &end);
  if (end != text.c_str() + text.size() || errno != 0 || !std::isfinite(v)) {
    throw SceneError(line, "invalid number '" + text + "' for " + what);
  }
  return v;
}

int parseCount(int line, const std::string& text, const std::string& what) {
  double v = parseNumber(line, text, what);
  if (v < 0 || v != std::floor(v) || v > 100000) throw SceneError(line, "invalid count '" + text + "' for " + what);
  return static_cast<int>(v);
}

Vec2 parseVec(int line, const std::string& text, const std::string& what) {
  std::vector<std::string> parts = split(text, ',');
  if (parts.size() != 2) throw SceneError(line, "expected x,y for " + what + " but got '" + text + "'");
  return {parseNumber(line, parts[0], what), parseNumber(line, parts[1], what)};
}

// key=value options of a body line; flags (no '=') map to an empty value.
struct Options {
  std::vector<std::pair<std::string, std::string>> items;

  bool has(const std::string& key) const {
    for (const auto& kv : items) {
      if (kv.first == key) return true;
    }
    return false;
  }
  std::string get(const std::string& key) const {
    for (const auto& kv : items) {
      if (kv.first == key) return kv.second;
    }
    return "";
  }
};

}  // namespace
