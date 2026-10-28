#include "scene.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <vector>

#include "softbody.h"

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
                                 "sensor",  "category", "mask",    "group",   "nosleep", "bullet", "kinematic", "fixedrotation",
                                 "gravityscale", "swing", "period", "phase", "round", "length", "walk", "walkaccel"};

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
    if (kind == "capsule") {
      if (!opts.has("length") || !opts.has("radius")) throw SceneError(line, "capsule needs length= and radius=");
      return Shape::capsule(parseNumber(line, opts.get("length"), "length"), parseNumber(line, opts.get("radius"), "radius"));
    }
    if (opts.has("radius") && opts.has("round")) throw SceneError(line, "use either radius= (grows the shape) or round= (rounds its corners), not both");
    if (kind == "box") {
      if (!opts.has("size")) throw SceneError(line, "box needs size=w,h");
      Vec2 size = parseVec(line, opts.get("size"), "size");
      if (opts.has("round")) return Shape::roundedBox(size.x, size.y, parseNumber(line, opts.get("round"), "round"));
      if (opts.has("radius")) {
        const double r = parseNumber(line, opts.get("radius"), "radius");
        return Shape::polygon({{-size.x / 2, -size.y / 2}, {size.x / 2, -size.y / 2}, {size.x / 2, size.y / 2}, {-size.x / 2, size.y / 2}}, r);
      }
      return Shape::box(size.x, size.y);
    }
    if (opts.has("round")) throw SceneError(line, "round= is only for boxes; give a polygon radius= to round its corners");
    if (!opts.has("points")) throw SceneError(line, "polygon needs points=x,y;x,y;...");
    std::vector<Vec2> pts;
    for (const std::string& p : split(opts.get("points"), ';')) pts.push_back(parseVec(line, p, "points"));
    return Shape::polygon(pts, opts.has("radius") ? parseNumber(line, opts.get("radius"), "radius") : 0.0);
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

// Reads the body options of a line (position, material, flags, repeat, ...) and creates the
// bodies with `make`, which turns each BodyDef into a body of the caller's choosing.
void addBodiesWith(int line, Scene& scene, std::map<std::string, int>& names, const Options& opts,
                   const std::function<int(const BodyDef&)>& make) {
  World& world = scene.world;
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
  def.bullet = opts.has("bullet");
  if (def.bullet && def.isStatic) throw SceneError(line, "a static body cannot be a bullet");
  def.kinematic = opts.has("kinematic");
  if (def.kinematic && def.isStatic) throw SceneError(line, "a body cannot be both static and kinematic");
  if (def.kinematic && def.bullet) throw SceneError(line, "a kinematic body cannot be a bullet");
  def.fixedRotation = opts.has("fixedrotation");
  if (opts.has("gravityscale")) def.gravityScale = parseNumber(line, opts.get("gravityscale"), "gravityscale");
  if (opts.has("walk") || opts.has("walkaccel")) {
    if (!opts.has("walk")) throw SceneError(line, "walkaccel= needs walk=speed");
    def.walks = true;
    def.walkSpeed = parseNumber(line, opts.get("walk"), "walk");
    if (opts.has("walkaccel")) def.walkAccel = parseNumber(line, opts.get("walkaccel"), "walkaccel");
    if (!(def.walkAccel > 0.0)) throw SceneError(line, "walkaccel must be positive");
    if (def.isStatic || def.kinematic) throw SceneError(line, "only a dynamic body can walk");
  }
  const bool swings = opts.has("swing");
  if ((swings || opts.has("period") || opts.has("phase")) && !def.kinematic) {
    throw SceneError(line, "swing=, period= and phase= drive a kinematic body; add the 'kinematic' flag");
  }
  Vec2 swingAmplitude{0, 0};
  double swingPeriod = 0.0, swingPhase = 0.0;
  if (swings) {
    swingAmplitude = parseVec(line, opts.get("swing"), "swing");
    if (!opts.has("period")) throw SceneError(line, "swing= needs period=seconds");
    swingPeriod = parseNumber(line, opts.get("period"), "period");
    if (!(swingPeriod > 0.0)) throw SceneError(line, "period must be positive");
    if (opts.has("phase")) swingPhase = degToRad(parseNumber(line, opts.get("phase"), "phase"));
  } else if (opts.has("period") || opts.has("phase")) {
    throw SceneError(line, "period= and phase= need swing=dx,dy");
  }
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
    const int id = make(d);
    if (swings) {
      Body& b = world.body(id);
      b.hasDrive = true;
      // The body starts where it was drawn, whatever the phase: shift the swing's centre to match.
      b.drive.origin = b.position - swingAmplitude * std::sin(swingPhase);
      b.drive.amplitude = swingAmplitude;
      b.drive.period = swingPeriod;
      b.drive.phase = swingPhase;
      b.drive.angle0 = b.angle;
      b.drive.angularSpeed = b.angularVelocity;  // omega= keeps spinning a swinging platform
    }
    if (!d.name.empty()) {
      if (names.count(d.name) != 0) throw SceneError(line, "body name '" + d.name + "' is already used");
      names[d.name] = id;
    }
  }
}


void addBodies(int line, Scene& scene, std::map<std::string, int>& names, const std::string& kind, const Options& opts) {
  rejectUnknownKeys(line, opts);
  const Shape shape = buildShape(line, kind, opts);
  addBodiesWith(line, scene, names, opts, [&](const BodyDef& d) { return scene.world.addBody(shape, d); });
}

// ---- soft bodies ---------------------------------------------------------

void requireKeys(int line, const Options& opts, std::initializer_list<const char*> allowed, const char* what) {
  for (const auto& kv : opts.items) {
    bool known = false;
    for (const char* k : allowed) known = known || kv.first == k;
    if (!known) throw SceneError(line, std::string("unknown ") + what + " option '" + kv.first + "'");
  }
}

void registerParticles(int line, const SoftBody& sb, const World& world, std::map<std::string, int>& names) {
  for (int id : sb.particles) {
    const std::string& n = world.body(id).name;
    if (n.empty()) continue;
    if (names.count(n) != 0) throw SceneError(line, "body name '" + n + "' is already used");
    names[n] = id;
  }
}

double numberOr(int line, const Options& opts, const char* key, double fallback) {
  return opts.has(key) ? parseNumber(line, opts.get(key), key) : fallback;
}

void addBlob(int line, Scene& scene, std::map<std::string, int>& names, const Options& opts) {
  requireKeys(line, opts, {"center", "radius", "segments", "particle", "density", "friction", "restitution", "frequency", "damping", "inflation", "nobraces", "name"}, "blob");
  BlobDef def;
  if (opts.has("center")) def.center = parseVec(line, opts.get("center"), "center");
  def.radius = numberOr(line, opts, "radius", def.radius);
  def.segments = opts.has("segments") ? parseCount(line, opts.get("segments"), "segments") : def.segments;
  def.particleRadius = numberOr(line, opts, "particle", def.particleRadius);
  def.density = numberOr(line, opts, "density", def.density);
  def.friction = numberOr(line, opts, "friction", def.friction);
  def.restitution = numberOr(line, opts, "restitution", def.restitution);
  def.frequency = numberOr(line, opts, "frequency", def.frequency);
  def.damping = numberOr(line, opts, "damping", def.damping);
  def.inflation = numberOr(line, opts, "inflation", def.inflation);
  def.braces = !opts.has("nobraces");
  const std::string name = opts.get("name");
  def.name = name.c_str();
  try {
    registerParticles(line, makeBlob(scene.world, def), scene.world, names);
  } catch (const std::invalid_argument& e) {
    throw SceneError(line, e.what());
  }
}

void addRope(int line, Scene& scene, std::map<std::string, int>& names, const Options& opts) {
  requireKeys(line, opts, {"from", "to", "segments", "radius", "density", "friction", "frequency", "damping", "pin", "name"}, "rope");
  if (!opts.has("from") || !opts.has("to")) throw SceneError(line, "rope needs from=x,y and to=x,y");
  RopeDef def;
  def.from = parseVec(line, opts.get("from"), "from");
  def.to = parseVec(line, opts.get("to"), "to");
  def.segments = opts.has("segments") ? parseCount(line, opts.get("segments"), "segments") : def.segments;
  def.particleRadius = numberOr(line, opts, "radius", def.particleRadius);
  def.density = numberOr(line, opts, "density", def.density);
  def.friction = numberOr(line, opts, "friction", def.friction);
  def.frequency = numberOr(line, opts, "frequency", def.frequency);
  def.damping = numberOr(line, opts, "damping", def.damping);
  const std::string pin = opts.get("pin");
  if (pin == "from" || pin == "both") def.pinFrom = true;
  if (pin == "to" || pin == "both") def.pinTo = true;
  if (!pin.empty() && pin != "from" && pin != "to" && pin != "both" && pin != "none") {
    throw SceneError(line, "pin= expects from, to, both or none");
  }
  const std::string name = opts.get("name");
  def.name = name.c_str();
  try {
    registerParticles(line, makeRope(scene.world, def), scene.world, names);
  } catch (const std::invalid_argument& e) {
    throw SceneError(line, e.what());
  }
}

void addCloth(int line, Scene& scene, std::map<std::string, int>& names, const Options& opts) {
  requireKeys(line, opts, {"origin", "size", "grid", "radius", "density", "friction", "frequency", "damping", "pin", "noshear", "nobend", "name"}, "cloth");
  if (!opts.has("origin") || !opts.has("size") || !opts.has("grid")) throw SceneError(line, "cloth needs origin=x,y size=w,h and grid=columns,rows");
  ClothDef def;
  def.origin = parseVec(line, opts.get("origin"), "origin");
  const Vec2 size = parseVec(line, opts.get("size"), "size");
  def.width = size.x;
  def.height = size.y;
  const std::vector<std::string> grid = split(opts.get("grid"), ',');
  if (grid.size() != 2) throw SceneError(line, "grid expects columns,rows");
  def.columns = parseCount(line, grid[0], "grid columns");
  def.rows = parseCount(line, grid[1], "grid rows");
  def.particleRadius = numberOr(line, opts, "radius", def.particleRadius);
  def.density = numberOr(line, opts, "density", def.density);
  def.friction = numberOr(line, opts, "friction", def.friction);
  def.frequency = numberOr(line, opts, "frequency", def.frequency);
  def.damping = numberOr(line, opts, "damping", def.damping);
  def.shear = !opts.has("noshear");
  def.bend = !opts.has("nobend");
  const std::string pin = opts.has("pin") ? opts.get("pin") : "top";
  if (pin == "top") def.pinTop = true;
  else if (pin == "corners") def.pinTopCorners = true;
  else if (pin == "none") def.pinTop = false;
  else throw SceneError(line, "pin= expects top, corners or none");
  const std::string name = opts.get("name");
  def.name = name.c_str();
  try {
    registerParticles(line, makeCloth(scene.world, def), scene.world, names);
  } catch (const std::invalid_argument& e) {
    throw SceneError(line, e.what());
  }
}

// ---- compound bodies ----------------------------------------------------

// One `part` line waiting for the rest of its compound.
struct PendingPart {
  int line;
  std::string kind;
  Options opts;
};

struct PendingCompound {
  bool open = false;
  int line = 0;
  Options opts;
  std::vector<PendingPart> parts;
};

const char* const kPartKeys[] = {"radius", "size", "points", "round", "length", "offset", "angle", "density", "friction", "restitution"};
const char* const kShapeKeys[] = {"radius", "size", "points", "round", "length"};

void rejectUnknownPartKeys(int line, const Options& opts) {
  for (const auto& kv : opts.items) {
    bool known = false;
    for (const char* k : kPartKeys) known = known || kv.first == k;
    if (!known) throw SceneError(line, "unknown part option '" + kv.first + "'");
  }
}

void flushCompound(Scene& scene, std::map<std::string, int>& names, PendingCompound& pending) {
  if (!pending.open) return;
  pending.open = false;
  const int line = pending.line;
  if (pending.parts.empty()) throw SceneError(line, "a compound needs at least one 'part' line after it");
  rejectUnknownKeys(line, pending.opts);
  for (const char* k : kShapeKeys) {
    if (pending.opts.has(k)) throw SceneError(line, std::string(k) + "= belongs on a 'part' line, not on the compound itself");
  }
  addBodiesWith(line, scene, names, pending.opts, [&](const BodyDef& d) {
    std::vector<FixtureDef> defs;
    for (const PendingPart& p : pending.parts) {
      rejectUnknownPartKeys(p.line, p.opts);
      FixtureDef f;
      f.shape = buildShape(p.line, p.kind, p.opts);
      f.density = d.density;
      f.friction = d.friction;
      f.restitution = d.restitution;
      if (p.opts.has("offset")) f.offset = parseVec(p.line, p.opts.get("offset"), "offset");
      if (p.opts.has("angle")) f.angle = degToRad(parseNumber(p.line, p.opts.get("angle"), "angle"));
      if (p.opts.has("density")) f.density = parseNumber(p.line, p.opts.get("density"), "density");
      if (p.opts.has("friction")) f.friction = parseNumber(p.line, p.opts.get("friction"), "friction");
      if (p.opts.has("restitution")) f.restitution = parseNumber(p.line, p.opts.get("restitution"), "restitution");
      if (f.density < 0 || f.friction < 0 || f.restitution < 0) throw SceneError(p.line, "material values must not be negative");
      defs.push_back(f);
    }
    return scene.world.addBody(Body::createCompound(defs, d));
  });
}

Options optionsFrom(const std::vector<std::string>& tok, std::size_t first) {
  Options opts;
  for (std::size_t i = first; i < tok.size(); ++i) {
    const std::size_t eq = tok[i].find('=');
    if (eq == std::string::npos) opts.items.emplace_back(tok[i], "");
    else opts.items.emplace_back(tok[i].substr(0, eq), tok[i].substr(eq + 1));
  }
  return opts;
}

// ---- joints --------------------------------------------------------------

const char* const kJointKeys[] = {"a",     "b",     "anchor", "anchor_a", "anchor_b", "axis", "length",
                                  "frequency", "damping", "limit", "motor",    "collide", "rope", "name"};

int resolveBody(int line, const std::map<std::string, int>& names, int count, const std::string& ref, const char* which) {
  if (ref.empty()) throw SceneError(line, std::string("joint needs ") + which + "=BODY");
  const auto it = names.find(ref);
  if (it != names.end()) return it->second;
  if (ref.find_first_not_of("0123456789") == std::string::npos) {
    const int id = std::atoi(ref.c_str());
    if (id < count) return id;
  }
  throw SceneError(line, "unknown body '" + ref + "' for " + which + "= (use a body name or its index)");
}

Vec2 requireVec(int line, const Options& opts, const char* key, const char* joint) {
  if (!opts.has(key)) throw SceneError(line, std::string(joint) + " joint needs " + key + "=x,y");
  return parseVec(line, opts.get(key), key);
}

void addJointLine(int line, Scene& scene, const std::map<std::string, int>& names, const std::vector<std::string>& tok) {
  if (tok.size() < 2) throw SceneError(line, "usage: joint distance|revolute|prismatic|weld a=BODY b=BODY ...");
  const std::string& kind = tok[1];
  const Options opts = optionsFrom(tok, 2);
  for (const auto& kv : opts.items) {
    bool known = false;
    for (const char* k : kJointKeys) known = known || kv.first == k;
    if (!known) throw SceneError(line, "unknown joint option '" + kv.first + "'");
  }

  JointDef def;
  if (kind == "distance") def.type = JointType::Distance;
  else if (kind == "revolute") def.type = JointType::Revolute;
  else if (kind == "prismatic") def.type = JointType::Prismatic;
  else if (kind == "weld") def.type = JointType::Weld;
  else throw SceneError(line, "unknown joint type '" + kind + "' (expected distance, revolute, prismatic or weld)");

  World& world = scene.world;
  const int count = static_cast<int>(world.bodies().size());
  def.a = resolveBody(line, names, count, opts.get("a"), "a");
  def.b = resolveBody(line, names, count, opts.get("b"), "b");
  if (def.a == def.b) throw SceneError(line, "a joint needs two different bodies");
  const Body& A = world.body(def.a);
  const Body& B = world.body(def.b);
  def.name = opts.get("name");
  def.collideConnected = opts.has("collide");
  def.referenceAngle = B.angle - A.angle;  // the pose at load time is the joint's rest pose

  const bool isDistance = def.type == JointType::Distance;
  if (isDistance) {
    Vec2 pa, pb;
    if (opts.has("anchor")) {
      pa = pb = parseVec(line, opts.get("anchor"), "anchor");
    } else {
      pa = requireVec(line, opts, "anchor_a", "distance");
      pb = requireVec(line, opts, "anchor_b", "distance");
    }
    def.localAnchorA = A.toLocal(pa);
    def.localAnchorB = B.toLocal(pb);
    def.length = opts.has("length") ? parseNumber(line, opts.get("length"), "length") : distance(pa, pb);
    if (def.length < 0) throw SceneError(line, "length must not be negative");
    if (opts.has("frequency")) def.frequency = parseNumber(line, opts.get("frequency"), "frequency");
    if (opts.has("damping")) def.dampingRatio = parseNumber(line, opts.get("damping"), "damping");
    if (def.frequency < 0 || def.dampingRatio < 0) throw SceneError(line, "frequency and damping must not be negative");
    def.rope = opts.has("rope");
    if (def.rope && def.frequency > 0) throw SceneError(line, "a rope cannot also be a spring");
  } else {
    if (opts.has("anchor_a") || opts.has("anchor_b")) throw SceneError(line, "only distance joints take anchor_a and anchor_b; use anchor=x,y");
    const Vec2 p = requireVec(line, opts, "anchor", kind.c_str());
    def.localAnchorA = A.toLocal(p);
    def.localAnchorB = B.toLocal(p);
    for (const char* k : {"length", "frequency", "damping", "rope"}) {
      if (opts.has(k)) throw SceneError(line, std::string("option ") + k + " only applies to distance joints");
    }
  }
  if (def.type == JointType::Prismatic) {
    const Vec2 axis = normalized(requireVec(line, opts, "axis", "prismatic"));
    if (axis == Vec2(0, 0)) throw SceneError(line, "axis must not be the zero vector");
    def.localAxisA = A.rot.applyInv(axis);
  } else if (opts.has("axis")) {
    throw SceneError(line, "only prismatic joints take axis=");
  }

  const bool canLimit = def.type == JointType::Revolute || def.type == JointType::Prismatic;
  if (opts.has("limit")) {
    if (!canLimit) throw SceneError(line, "limit= applies to revolute and prismatic joints only");
    const std::vector<std::string> parts = split(opts.get("limit"), ',');
    if (parts.size() != 2) throw SceneError(line, "limit expects lower,upper");
    def.lower = parseNumber(line, parts[0], "limit lower");
    def.upper = parseNumber(line, parts[1], "limit upper");
    if (def.type == JointType::Revolute) {  // written in degrees
      def.lower = degToRad(def.lower);
      def.upper = degToRad(def.upper);
    }
    if (def.lower > def.upper) throw SceneError(line, "limit lower must not exceed upper");
    def.enableLimit = true;
  }
  if (opts.has("motor")) {
    if (!canLimit) throw SceneError(line, "motor= applies to revolute and prismatic joints only");
    const std::vector<std::string> parts = split(opts.get("motor"), ',');
    if (parts.size() != 2) throw SceneError(line, "motor expects speed,maxForce (maxTorque for revolute)");
    def.motorSpeed = parseNumber(line, parts[0], "motor speed");
    def.maxMotor = parseNumber(line, parts[1], "motor max");
    if (def.maxMotor < 0) throw SceneError(line, "motor max must not be negative");
    def.enableMotor = true;
  }

  try {
    world.addJoint(def);
  } catch (const std::invalid_argument& e) {
    throw SceneError(line, e.what());
  }
}

void expectArgs(int line, const std::vector<std::string>& tok, std::size_t n, const char* usage) {
  if (tok.size() != n + 1) throw SceneError(line, std::string("usage: ") + usage);
}

}  // namespace

Scene parseScene(std::istream& in) {
  Scene scene;
  std::map<std::string, int> names;  // body name -> id, for joints
  PendingCompound pending;           // a `compound` line collects its `part` lines before the body is made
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
    if (cmd != "part") flushCompound(scene, names, pending);  // any other line ends the compound
    if (cmd == "compound") {
      pending.open = true;
      pending.line = line;
      pending.opts = optionsFrom(tok, 1);
      pending.parts.clear();
    } else if (cmd == "endcompound") {
      expectArgs(line, tok, 0, "endcompound");
    } else if (cmd == "part") {
      if (!pending.open) throw SceneError(line, "'part' belongs after a 'compound' line");
      if (tok.size() < 2) throw SceneError(line, "usage: part circle|box|polygon|capsule options...");
      const std::string& kind = tok[1];
      if (kind != "circle" && kind != "box" && kind != "polygon" && kind != "capsule") {
        throw SceneError(line, "unknown part shape '" + kind + "' (use circle, box, polygon or capsule)");
      }
      pending.parts.push_back({line, kind, optionsFrom(tok, 2)});
    } else if (cmd == "gravity") {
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
    } else if (cmd == "substeps") {
      expectArgs(line, tok, 1, "substeps n");
      s.substeps = parseCount(line, tok[1], "substeps");
      if (s.substeps < 1 || s.substeps > 64) throw SceneError(line, "substeps must be between 1 and 64");
    } else if (cmd == "softcontacts") {
      if (tok.size() != 2 && tok.size() != 3) throw SceneError(line, "usage: softcontacts hertz [damping]  (hertz 0 turns it off)");
      s.contactHertz = parseNumber(line, tok[1], "softcontacts hertz");
      if (s.contactHertz < 0.0 || s.contactHertz > 1000.0) throw SceneError(line, "softcontacts hertz must be between 0 and 1000");
      if (tok.size() == 3) {
        s.contactDamping = parseNumber(line, tok[2], "softcontacts damping");
        if (s.contactDamping < 0.0) throw SceneError(line, "softcontacts damping must not be negative");
      }
    } else if (cmd == "warmscale") {
      expectArgs(line, tok, 1, "warmscale fraction");
      s.warmStartScale = parseNumber(line, tok[1], "warmscale");
      if (s.warmStartScale < 0.0 || s.warmStartScale > 1.0) throw SceneError(line, "warmscale must be between 0 and 1");
    } else if (cmd == "baumgarte") {
      expectArgs(line, tok, 1, "baumgarte fraction");
      s.baumgarte = parseNumber(line, tok[1], "baumgarte");
      if (s.baumgarte < 0.0 || s.baumgarte > 1.0) throw SceneError(line, "baumgarte must be between 0 and 1");
    } else if (cmd == "slop") {
      expectArgs(line, tok, 1, "slop metres");
      s.slop = parseNumber(line, tok[1], "slop");
      if (s.slop < 0.0 || s.slop > 0.1) throw SceneError(line, "slop must be between 0 and 0.1");
    } else if (cmd == "pushlimit") {
      expectArgs(line, tok, 1, "pushlimit metres_per_second");
      s.maxPushVelocity = parseNumber(line, tok[1], "pushlimit");
      if (s.maxPushVelocity < 0.0) throw SceneError(line, "pushlimit must not be negative");
    } else if (cmd == "relax") {
      expectArgs(line, tok, 1, "relax n");
      s.relaxIterations = parseCount(line, tok[1], "relax");
      if (s.relaxIterations > 100) throw SceneError(line, "relax must be at most 100");
    } else if (cmd == "tolerance") {
      expectArgs(line, tok, 1, "tolerance impulse");
      s.solverTolerance = parseNumber(line, tok[1], "tolerance");
      if (s.solverTolerance < 0.0) throw SceneError(line, "tolerance must not be negative");
    } else if (cmd == "joint_iterations") {
      expectArgs(line, tok, 1, "joint_iterations n");
      s.jointPositionIterations = parseCount(line, tok[1], "joint_iterations");
      if (s.jointPositionIterations > 100) throw SceneError(line, "joint_iterations must be at most 100");
    } else if (cmd == "warmstart") {
      expectArgs(line, tok, 1, "warmstart on|off");
      if (tok[1] != "on" && tok[1] != "off") throw SceneError(line, "warmstart expects on or off");
      s.warmStarting = tok[1] == "on";
    } else if (cmd == "impacts") {
      expectArgs(line, tok, 1, "impacts sequential|simultaneous");
      if (tok[1] != "sequential" && tok[1] != "simultaneous") throw SceneError(line, "impacts expects sequential or simultaneous");
      s.sequentialImpacts = tok[1] == "sequential";
    } else if (cmd == "blocksolver") {
      expectArgs(line, tok, 1, "blocksolver on|off");
      if (tok[1] != "on" && tok[1] != "off") throw SceneError(line, "blocksolver expects on or off");
      s.blockSolver = tok[1] == "on";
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
    } else if (cmd == "joint") {
      addJointLine(line, scene, names, tok);
    } else if (cmd == "continuous") {
      expectArgs(line, tok, 1, "continuous on|off");
      if (tok[1] != "on" && tok[1] != "off") throw SceneError(line, "continuous expects on or off");
      s.continuous = tok[1] == "on";
    } else if (cmd == "sleeping") {
      expectArgs(line, tok, 1, "sleeping on|off");
      if (tok[1] != "on" && tok[1] != "off") throw SceneError(line, "sleeping expects on or off");
      s.allowSleeping = tok[1] == "on";
    } else if (cmd == "ray") {
      expectArgs(line, tok, 4, "ray x0 y0 x1 y1");
      const Vec2 from{parseNumber(line, tok[1], "ray x0"), parseNumber(line, tok[2], "ray y0")};
      const Vec2 to{parseNumber(line, tok[3], "ray x1"), parseNumber(line, tok[4], "ray y1")};
      if (from == to) throw SceneError(line, "a ray needs two different points");
      scene.rays.emplace_back(from, to);
    } else if (cmd == "blob") {
      addBlob(line, scene, names, optionsFrom(tok, 1));
    } else if (cmd == "rope") {
      addRope(line, scene, names, optionsFrom(tok, 1));
    } else if (cmd == "cloth") {
      addCloth(line, scene, names, optionsFrom(tok, 1));
    } else if (cmd == "circle" || cmd == "box" || cmd == "polygon" || cmd == "capsule") {
      addBodies(line, scene, names, cmd, optionsFrom(tok, 1));
    } else {
      throw SceneError(line, "unknown directive '" + cmd + "'");
    }
  }
  flushCompound(scene, names, pending);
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
