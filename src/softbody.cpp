#include "softbody.h"

#include <cmath>
#include <stdexcept>

namespace orbit {

namespace {

int freshGroup(const World& world, int requested) {
  if (requested != 0) return requested;
  // Negative groups never collide with themselves; derive one from the body count so every soft body gets its own.
  return -static_cast<int>(world.bodies().size()) - 1;
}

int addParticle(World& world, Vec2 pos, double radius, double density, double friction, double restitution, int group,
                bool pinned, const std::string& name) {
  BodyDef d;
  d.position = pos;
  d.density = density;
  d.friction = friction;
  d.restitution = restitution;
  d.isStatic = pinned;
  d.filter.group = group;
  d.angularDamping = 4.0;  // particles have no use for spin, and spinning ones never fall asleep
  d.name = name;
  return world.addBody(Shape::circle(radius), d);
}

int addSpring(World& world, SoftBody& sb, int a, int b, double frequency, double damping) {
  JointDef j;
  j.type = JointType::Distance;
  j.a = a;
  j.b = b;
  j.length = distance(world.body(a).position, world.body(b).position);
  j.frequency = frequency;
  j.dampingRatio = damping;
  const int id = world.addJoint(j);
  sb.joints.push_back(id);
  return id;
}

std::string indexed(const char* base, int i) { return base[0] == '\0' ? std::string() : std::string(base) + std::to_string(i); }

}  // namespace

SoftBody makeBlob(World& world, const BlobDef& def) {
  if (!(def.radius > 0.0)) throw std::invalid_argument("blob radius must be positive");
  if (def.segments < 6) throw std::invalid_argument("a blob needs at least 6 segments");
  if (def.frequency < 0.0 || def.damping < 0.0 || def.inflation < 0.0) throw std::invalid_argument("blob spring and pressure values must not be negative");
  const int n = def.segments;
  const double spacing = 2.0 * def.radius * std::sin(kPi / n);
  const double pr = def.particleRadius > 0.0 ? def.particleRadius : 0.45 * spacing;
  const int group = freshGroup(world, def.group);

  SoftBody sb;
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * kPi * i / n;  // counter-clockwise
    sb.particles.push_back(
        addParticle(world, def.center + Vec2(std::cos(a), std::sin(a)) * def.radius, pr, def.density, def.friction, def.restitution, group, false, indexed(def.name, i)));
  }
  for (int i = 0; i < n; ++i) addSpring(world, sb, sb.particles[static_cast<std::size_t>(i)], sb.particles[static_cast<std::size_t>((i + 1) % n)], def.frequency, def.damping);
  if (def.braces) {
    for (int i = 0; i < n; ++i) {
      addSpring(world, sb, sb.particles[static_cast<std::size_t>(i)], sb.particles[static_cast<std::size_t>((i + 2) % n)], def.frequency, def.damping);
    }
    for (int i = 0; i < n / 2; ++i) {
      addSpring(world, sb, sb.particles[static_cast<std::size_t>(i)], sb.particles[static_cast<std::size_t>(i + n / 2)], def.frequency, def.damping);
    }
  }
  if (def.inflation > 0.0) {
    double mass = 0.0;
    for (int id : sb.particles) mass += world.body(id).mass;
    const double circumference = n * spacing;
    const double weightPerLength = mass * std::fabs(length(world.settings.gravity) > 0.0 ? length(world.settings.gravity) : 9.81) / circumference;
    sb.pressureBody = world.addPressureBody(sb.particles, def.inflation * weightPerLength);
  }
  return sb;
}

SoftBody makeRope(World& world, const RopeDef& def) {
  if (def.segments < 1) throw std::invalid_argument("a rope needs at least one segment");
  if (!(def.particleRadius > 0.0)) throw std::invalid_argument("rope particle radius must be positive");
  const Vec2 span = def.to - def.from;
  if (length(span) < kEpsilon) throw std::invalid_argument("a rope needs distinct end points");
  const int group = freshGroup(world, def.group);
  SoftBody sb;
  const int count = def.segments + 1;
  for (int i = 0; i < count; ++i) {
    const bool pinned = (i == 0 && def.pinFrom) || (i == count - 1 && def.pinTo);
    sb.particles.push_back(addParticle(world, def.from + span * (static_cast<double>(i) / def.segments), def.particleRadius, def.density,
                                       def.friction, 0.0, group, pinned, indexed(def.name, i)));
  }
  for (int i = 0; i + 1 < count; ++i) {
    addSpring(world, sb, sb.particles[static_cast<std::size_t>(i)], sb.particles[static_cast<std::size_t>(i + 1)], def.frequency, def.damping);
  }
  return sb;
}

SoftBody makeCloth(World& world, const ClothDef& def) {
  if (def.columns < 2 || def.rows < 2) throw std::invalid_argument("cloth needs at least 2 columns and 2 rows");
  if (!(def.width > 0.0) || !(def.height > 0.0)) throw std::invalid_argument("cloth size must be positive");
  const double dx = def.width / (def.columns - 1);
  const double dy = def.height / (def.rows - 1);
  const double pr = def.particleRadius > 0.0 ? def.particleRadius : 0.4 * std::max(dx, dy);
  const int group = freshGroup(world, def.group);
  SoftBody sb;
  auto at = [&](int c, int r) { return sb.particles[static_cast<std::size_t>(r * def.columns + c)]; };
  for (int r = 0; r < def.rows; ++r) {
    for (int c = 0; c < def.columns; ++c) {
      bool pinned = false;
      if (r == 0) pinned = def.pinTopCorners ? (c == 0 || c == def.columns - 1) : def.pinTop;
      sb.particles.push_back(addParticle(world, def.origin + Vec2(c * dx, -r * dy), pr, def.density, def.friction, 0.0, group, pinned,
                                         indexed(def.name, r * def.columns + c)));
    }
  }
  auto spring = [&](int c0, int r0, int c1, int r1) {
    // Two pinned particles need no spring between them.
    const Body& a = world.body(at(c0, r0));
    const Body& b = world.body(at(c1, r1));
    if (!a.isDynamic() && !b.isDynamic()) return;
    addSpring(world, sb, a.id, b.id, def.frequency, def.damping);
  };
  for (int r = 0; r < def.rows; ++r) {
    for (int c = 0; c < def.columns; ++c) {
      if (c + 1 < def.columns) spring(c, r, c + 1, r);
      if (r + 1 < def.rows) spring(c, r, c, r + 1);
      if (def.shear && c + 1 < def.columns && r + 1 < def.rows) {
        spring(c, r, c + 1, r + 1);
        spring(c + 1, r, c, r + 1);
      }
      if (def.bend && c + 2 < def.columns) spring(c, r, c + 2, r);
      if (def.bend && r + 2 < def.rows) spring(c, r, c, r + 2);
    }
  }
  return sb;
}

double blobArea(const World& world, const SoftBody& blob) {
  if (blob.pressureBody < 0) return 0.0;
  return world.pressureArea(blob.pressureBody);
}

}  // namespace orbit
