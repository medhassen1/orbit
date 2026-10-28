#include "render.h"

#include <algorithm>
#include <cstdio>
#include <sstream>

namespace orbit {

namespace {

std::string fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.3f", v);
  return buf;
}

std::string colorFor(const Body& b) {
  if (b.kinematic) return "#a78bfa";
  if (!b.isDynamic()) return "#6b7280";
  // Golden-angle hue steps keep neighbouring ids visually distinct. Sleeping
  // bodies keep their hue but fade to grey so a settled pile reads at a glance.
  int hue = (b.id * 137) % 360;
  char buf[48];
  std::snprintf(buf, sizeof buf, b.awake ? "hsl(%d,65%%,55%%)" : "hsl(%d,18%%,42%%)", hue);
  return buf;
}

std::string escapeXml(const std::string& s) {
  std::string out;
  for (char c : s) {
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      default: out += c;
    }
  }
  return out;
}

struct Projection {
  AABB view;
  double scale;
  double x(double wx) const { return (wx - view.lo.x) * scale; }
  double y(double wy) const { return (view.hi.y - wy) * scale; }
};


void line(std::ostream& out, const Projection& proj, Vec2 a, Vec2 b, const char* stroke, double width, const char* dash = nullptr) {
  out << "<line x1=\"" << fmt(proj.x(a.x)) << "\" y1=\"" << fmt(proj.y(a.y)) << "\" x2=\"" << fmt(proj.x(b.x)) << "\" y2=\""
      << fmt(proj.y(b.y)) << "\" stroke=\"" << stroke << "\" stroke-width=\"" << fmt(width) << "\"";
  if (dash) out << " stroke-dasharray=\"" << dash << "\"";
  out << "/>\n";
}

// Joints are drawn on top of the bodies: pins as rings, rods and ropes as
// lines, springs as zigzags, rails as dashed tracks and welds as small squares.
void drawJoint(std::ostream& out, const Projection& proj, const World& world, const Joint& j, bool dense) {
  const std::vector<Body>& bodies = world.bodies();
  const Vec2 pa = j.anchorA(bodies);
  const Vec2 pb = j.anchorB(bodies);
  const char* const kInk = "#fde68a";
  switch (j.type()) {
    case JointType::Distance: {
      if (dense) {
        // Soft bodies have hundreds of springs: thin straight lines keep the picture readable and the file small.
        line(out, proj, pa, pb, "#64748b", 1.0);
      } else if (j.def().frequency > 0.0) {
        const Vec2 d = pb - pa;
        const double len = length(d);
        const Vec2 dir = len > kEpsilon ? d / len : Vec2(1, 0);
        const Vec2 side = perp(dir);
        const int teeth = 8;
        Vec2 prev = pa;
        for (int i = 1; i <= teeth * 2; ++i) {
          const double t = static_cast<double>(i) / (teeth * 2);
          Vec2 p = pa + d * t;
          if (i < teeth * 2) p += side * ((i % 2 == 0 ? -1.0 : 1.0) * 0.12);
          line(out, proj, prev, p, kInk, 1.5);
          prev = p;
        }
      } else if (j.def().rope) {
        line(out, proj, pa, pb, "#d6b88a", 2.0, length(pb - pa) < j.def().length - 0.01 ? "4 3" : nullptr);
      } else {
        line(out, proj, pa, pb, kInk, 2.0);
      }
      break;
    }
    case JointType::Revolute: {
      out << "<circle cx=\"" << fmt(proj.x(pa.x)) << "\" cy=\"" << fmt(proj.y(pa.y)) << "\" r=\"4\" fill=\"#0f172a\" stroke=\"" << kInk
          << "\" stroke-width=\"1.5\"/>\n";
      break;
    }
    case JointType::Weld: {
      out << "<rect x=\"" << fmt(proj.x(pa.x) - 3.5) << "\" y=\"" << fmt(proj.y(pa.y) - 3.5)
          << "\" width=\"7\" height=\"7\" fill=\"" << kInk << "\" stroke=\"#0f172a\"/>\n";
      break;
    }
    case JointType::Prismatic: {
      const Vec2 ax = j.axis(bodies);
      const double lo = j.def().enableLimit ? j.def().lower : -1.0;
      const double hi = j.def().enableLimit ? j.def().upper : 1.0;
      const Vec2 origin = pa;
      line(out, proj, origin + ax * lo, origin + ax * hi, kInk, 1.0, "5 4");
      out << "<rect x=\"" << fmt(proj.x(pb.x) - 3.5) << "\" y=\"" << fmt(proj.y(pb.y) - 3.5)
          << "\" width=\"7\" height=\"7\" fill=\"none\" stroke=\"" << kInk << "\" stroke-width=\"1.5\"/>\n";
      break;
    }
  }
}

}  // namespace

AABB fitView(const World& world, double margin) {
  if (world.bodies().empty()) return AABB({-5, -5}, {5, 5});
  AABB box = world.bodies()[0].aabb();
  for (const Body& b : world.bodies()) box = box.merged(b.aabb());
  return box.expanded(margin);
}

std::string renderSvg(const World& world, const AABB& view, const RenderOptions& options) {
  const Vec2 size = view.size();
  Projection proj{view, options.width / size.x};
  const double w = options.width;
  const double h = size.y * proj.scale;

  std::ostringstream out;
  out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << fmt(w) << "\" height=\"" << fmt(h) << "\" viewBox=\"0 0 "
      << fmt(w) << " " << fmt(h) << "\">\n";
  out << "<rect width=\"100%\" height=\"100%\" fill=\"#0f172a\"/>\n";

  for (const Body& b : world.bodies()) {
    const bool sensor = b.sensor;
    const std::string color = sensor ? "#38bdf8" : colorFor(b);
    // Bullets get an orange outline so the swept bodies stand out.
    const std::string style = sensor ? "fill-opacity=\"0.12\" stroke=\"#38bdf8\" stroke-width=\"1.5\" stroke-dasharray=\"6 4\""
                              : b.bullet ? "stroke=\"#f97316\" stroke-width=\"2.5\""
                                         : "stroke=\"#0f172a\" stroke-width=\"1\"";
    if (options.showMotion && b.isDynamic() && b.awake && lengthSq(b.velocity) > 1e-12) {
      const Vec2 end = b.position + b.velocity * world.settings.dt;
      line(out, proj, b.position, end, "#fbbf24", 2.0, "4 3");
    }
    if (options.showAabbs) {
      AABB a = b.aabb();
      out << "<rect x=\"" << fmt(proj.x(a.lo.x)) << "\" y=\"" << fmt(proj.y(a.hi.y)) << "\" width=\""
          << fmt((a.hi.x - a.lo.x) * proj.scale) << "\" height=\"" << fmt((a.hi.y - a.lo.y) * proj.scale)
          << "\" fill=\"none\" stroke=\"#334155\" stroke-width=\"1\"/>\n";
    }
    // A compound is drawn part by part, in the body's colour.
    for (int part = 0; part < b.fixtureCount(); ++part) {
      const Shape& shape = b.fixtureShape(part);
      const Transform xf = b.fixtureTransform(part);
      if (shape.type() == ShapeType::Circle) {
        const double r = shape.radius();
        out << "<circle cx=\"" << fmt(proj.x(xf.p.x)) << "\" cy=\"" << fmt(proj.y(xf.p.y)) << "\" r=\""
            << fmt(r * proj.scale) << "\" fill=\"" << color << "\" " << style << "/>\n";
        // A spoke shows the rotation.
        const Vec2 tip = xf.p + xf.q.apply({r, 0});
        if (!sensor) out << "<line x1=\"" << fmt(proj.x(xf.p.x)) << "\" y1=\"" << fmt(proj.y(xf.p.y)) << "\" x2=\""
            << fmt(proj.x(tip.x)) << "\" y2=\"" << fmt(proj.y(tip.y)) << "\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n";
      } else {
        out << "<polygon points=\"";
        bool first = true;
        for (const Vec2& v : shape.outline()) {
          const Vec2 p = xf.apply(v);
          if (!first) out << ' ';
          out << fmt(proj.x(p.x)) << ',' << fmt(proj.y(p.y));
          first = false;
        }
        out << "\" fill=\"" << color << "\" " << style << "/>\n";
      }
    }
  }

  if (options.showJoints) {
    const bool dense = world.joints().size() > 60;
    for (const Joint& j : world.joints()) drawJoint(out, proj, world, j, dense);
  }

  for (const auto& ray : options.rays) {
    RayHit hit;
    if (world.rayCastClosest(ray.first, ray.second, hit)) {
      line(out, proj, ray.first, hit.point, "#22d3ee", 1.5);
      line(out, proj, hit.point, hit.point + hit.normal * 0.3, "#22d3ee", 1.5);
      out << "<circle cx=\"" << fmt(proj.x(hit.point.x)) << "\" cy=\"" << fmt(proj.y(hit.point.y)) << "\" r=\"3.5\" fill=\"#22d3ee\"/>\n";
    } else {
      line(out, proj, ray.first, ray.second, "#22d3ee", 1.0, "5 4");
    }
  }

  if (options.showContacts) {
    for (const Manifold& m : world.manifolds()) {
      for (int i = 0; i < m.count; ++i) {
        const Vec2 p = m.contacts[i].point;
        const Vec2 q = p + m.normal * 0.3;
        out << "<line x1=\"" << fmt(proj.x(p.x)) << "\" y1=\"" << fmt(proj.y(p.y)) << "\" x2=\"" << fmt(proj.x(q.x))
            << "\" y2=\"" << fmt(proj.y(q.y)) << "\" stroke=\"#f87171\" stroke-width=\"1.5\"/>\n";
        out << "<circle cx=\"" << fmt(proj.x(p.x)) << "\" cy=\"" << fmt(proj.y(p.y)) << "\" r=\"2.5\" fill=\"#ef4444\"/>\n";
      }
    }
  }

  if (!options.label.empty()) {
    out << "<text x=\"8\" y=\"18\" font-family=\"monospace\" font-size=\"13\" fill=\"#e2e8f0\">" << escapeXml(options.label)
        << "</text>\n";
  }
  out << "</svg>\n";
  return out.str();
}

std::string renderAscii(const World& world, const AABB& view, int columns, int rows) {
  columns = std::max(columns, 4);
  rows = std::max(rows, 2);
  static const char kGlyphs[] = "oxO*+@%&";
  const Vec2 size = view.size();
  std::string out;
  out.reserve(static_cast<std::size_t>((columns + 1) * rows));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < columns; ++c) {
      const Vec2 p{view.lo.x + (c + 0.5) / columns * size.x, view.hi.y - (r + 0.5) / rows * size.y};
      char ch = '.';
      // Later bodies draw over earlier ones; static bodies never hide dynamic ones.
      for (const Body& b : world.bodies()) {
        if (!b.contains(p)) continue;
        if (!b.isDynamic()) {
          if (ch == '.') ch = '#';
        } else {
          ch = kGlyphs[b.id % 8];
        }
      }
      out += ch;
    }
    out += '\n';
  }
  return out;
}

}  // namespace orbit
