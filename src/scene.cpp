#include "scene.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <map>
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

namespace {

const char* const kBodyKeys[] = {"pos",     "angle",    "vel",      "omega",  "density", "friction", "restitution",
                                 "static",  "damping", "spin_damping", "name",     "radius",   "size",   "points",  "repeat",
                                 "sensor",  "category", "mask",    "group",   "nosleep"};

void rejectUnknownKeys(int line, const Options& opts) {
  for (const auto& kv : opts.items) {
    bool known = false;
    for (const char* k : kBodyKeys) {
      if (kv.first == k) known = true;
    }
    if (!known) throw SceneError(line, "unknown option '" + kv.first + "'");
  }
}

Shape buildShape(int line, const std::string& kind, const Options& opts) {
  try {
    if (kind == "circle") {
      if (!opts.has("radius")) throw SceneError(line, "circle needs radius=");
      return Shape::circle(parseNumber(line, opts.get("radius"), "radius"));
    }
    if (kind == "box") {
      if (!opts.has("size")) throw SceneError(line, "box needs size=w,h");
      Vec2 size = parseVec(line, opts.get("size"), "size");
      return Shape::box(size.x, size.y);
    }
    if (!opts.has("points")) throw SceneError(line, "polygon needs points=x,y;x,y;...");
    std::vector<Vec2> pts;
    for (const std::string& p : split(opts.get("points"), ';')) pts.push_back(parseVec(line, p, "points"));
    return Shape::polygon(pts);
  } catch (const std::invalid_argument& e) {
    throw SceneError(line, e.what());
  }
}

std::uint32_t parseMask(int line, const std::string& text, const std::string& what) {
  if (text.empty()) throw SceneError(line, "missing value for " + what);
  char* end = nullptr;
  errno = 0;
  const unsigned long v = std::strtoul(text.c_str(), &end, 0);  // decimal, 0x hex or 0 octal
  if (end != text.c_str() + text.size() || errno != 0 || v > 0xFFFFFFFFul || text[0] == '-') {
    throw SceneError(line, "invalid " + what + " '" + text + "' (use a number from 0 to 0xFFFFFFFF)");
  }
  return static_cast<std::uint32_t>(v);
}

void addBodies(int line, Scene& scene, std::map<std::string, int>& names, const std::string& kind, const Options& opts) {
  World& world = scene.world;
  rejectUnknownKeys(line, opts);
  Shape shape = buildShape(line, kind, opts);

  BodyDef def;
  if (opts.has("pos")) def.position = parseVec(line, opts.get("pos"), "pos");
  if (opts.has("angle")) def.angle = degToRad(parseNumber(line, opts.get("angle"), "angle"));
  if (opts.has("vel")) def.velocity = parseVec(line, opts.get("vel"), "vel");
  if (opts.has("omega")) def.angularVelocity = parseNumber(line, opts.get("omega"), "omega");
  if (opts.has("density")) def.density = parseNumber(line, opts.get("density"), "density");
  if (opts.has("friction")) def.friction = parseNumber(line, opts.get("friction"), "friction");
  if (opts.has("restitution")) def.restitution = parseNumber(line, opts.get("restitution"), "restitution");
  if (opts.has("damping")) def.linearDamping = parseNumber(line, opts.get("damping"), "damping");
  if (opts.has("spin_damping")) def.angularDamping = parseNumber(line, opts.get("spin_damping"), "spin_damping");
  if (def.linearDamping < 0 || def.angularDamping < 0) throw SceneError(line, "damping must not be negative");
  def.isStatic = opts.has("static");
  def.sensor = opts.has("sensor");
  def.allowSleep = !opts.has("nosleep");
  if (opts.has("category")) def.filter.category = parseMask(line, opts.get("category"), "category");
  if (opts.has("mask")) def.filter.mask = parseMask(line, opts.get("mask"), "mask");
  if (opts.has("group")) {
    const double g = parseNumber(line, opts.get("group"), "group");
    if (g != std::floor(g) || std::fabs(g) > 1e6) throw SceneError(line, "group must be a whole number");
    def.filter.group = static_cast<int>(g);
  }
  def.name = opts.get("name");
  if (def.density < 0 || def.friction < 0 || def.restitution < 0) throw SceneError(line, "material values must not be negative");

  int count = 1;
  Vec2 step{0, 0};
  if (opts.has("repeat")) {
    std::vector<std::string> parts = split(opts.get("repeat"), ',');
    if (parts.size() != 3) throw SceneError(line, "repeat expects N,dx,dy");
    count = parseCount(line, parts[0], "repeat count");
    step = {parseNumber(line, parts[1], "repeat dx"), parseNumber(line, parts[2], "repeat dy")};
  }
  const std::string baseName = def.name;
  for (int i = 0; i < count; ++i) {
    BodyDef d = def;
    d.position = def.position + step * static_cast<double>(i);
    if (!baseName.empty() && count > 1) d.name = baseName + std::to_string(i);
    const int id = world.addBody(shape, d);
    if (!d.name.empty()) {
      if (names.count(d.name) != 0) throw SceneError(line, "body name '" + d.name + "' is already used");
      names[d.name] = id;
    }
  }
}

void expectArgs(int line, const std::vector<std::string>& tok, std::size_t n, const char* usage) {
  if (tok.size() != n + 1) throw SceneError(line, std::string("usage: ") + usage);
}

}  // namespace

Scene parseScene(std::istream& in) {
  Scene scene;
  std::map<std::string, int> names;  // body name -> id, for joints
  std::string raw;
  int line = 0;
  while (std::getline(in, raw)) {
    ++line;
    std::size_t hash = raw.find('#');
    if (hash != std::string::npos) raw.erase(hash);
    std::istringstream ls(raw);
    std::vector<std::string> tok;
    for (std::string t; ls >> t;) tok.push_back(t);
    if (tok.empty()) continue;

    const std::string& cmd = tok[0];
    WorldSettings& s = scene.world.settings;
    if (cmd == "gravity") {
      expectArgs(line, tok, 2, "gravity gx gy");
      s.gravity = {parseNumber(line, tok[1], "gravity x"), parseNumber(line, tok[2], "gravity y")};
    } else if (cmd == "timestep") {
      expectArgs(line, tok, 1, "timestep seconds");
      s.dt = parseNumber(line, tok[1], "timestep");
      if (!(s.dt > 0.0 && s.dt <= 0.1)) throw SceneError(line, "timestep must be in (0, 0.1]");
    } else if (cmd == "iterations") {
      expectArgs(line, tok, 1, "iterations n");
      s.iterations = parseCount(line, tok[1], "iterations");
      if (s.iterations < 1) throw SceneError(line, "iterations must be at least 1");
    } else if (cmd == "warmstart") {
      expectArgs(line, tok, 1, "warmstart on|off");
      if (tok[1] != "on" && tok[1] != "off") throw SceneError(line, "warmstart expects on or off");
      s.warmStarting = tok[1] == "on";
    } else if (cmd == "title") {
      std::string rest = raw.substr(raw.find("title") + 5);
      std::size_t b = rest.find_first_not_of(" \t");
      scene.title = b == std::string::npos ? "" : rest.substr(b);
    } else if (cmd == "view") {
      expectArgs(line, tok, 4, "view x0 y0 x1 y1");
      Vec2 lo{parseNumber(line, tok[1], "view x0"), parseNumber(line, tok[2], "view y0")};
      Vec2 hi{parseNumber(line, tok[3], "view x1"), parseNumber(line, tok[4], "view y1")};
      if (!(hi.x > lo.x && hi.y > lo.y)) throw SceneError(line, "view needs x1 > x0 and y1 > y0");
      scene.hasView = true;
      scene.view = AABB(lo, hi);
    } else if (cmd == "circle" || cmd == "box" || cmd == "polygon") {
      Options opts;
      for (std::size_t i = 1; i < tok.size(); ++i) {
        std::size_t eq = tok[i].find('=');
        if (eq == std::string::npos) opts.items.emplace_back(tok[i], "");
        else opts.items.emplace_back(tok[i].substr(0, eq), tok[i].substr(eq + 1));
      }
      addBodies(line, scene, names, cmd, opts);
    } else {
      throw SceneError(line, "unknown directive '" + cmd + "'");
    }
  }
  return scene;
}

Scene parseScene(const std::string& text) {
  std::istringstream in(text);
  return parseScene(in);
}

Scene loadSceneFile(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open scene file '" + path + "'");
  return parseScene(in);
}

}  // namespace orbit
