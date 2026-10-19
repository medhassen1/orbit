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
  if (!b.isDynamic()) return "#6b7280";
  // Golden-angle hue steps keep neighbouring ids visually distinct.
  int hue = (b.id * 137) % 360;
  char buf[48];
  std::snprintf(buf, sizeof buf, "hsl(%d,65%%,55%%)", hue);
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
    const std::string color = colorFor(b);
    if (options.showAabbs) {
      AABB a = b.aabb();
      out << "<rect x=\"" << fmt(proj.x(a.lo.x)) << "\" y=\"" << fmt(proj.y(a.hi.y)) << "\" width=\""
          << fmt((a.hi.x - a.lo.x) * proj.scale) << "\" height=\"" << fmt((a.hi.y - a.lo.y) * proj.scale)
          << "\" fill=\"none\" stroke=\"#334155\" stroke-width=\"1\"/>\n";
    }
    if (b.shape.type() == ShapeType::Circle) {
      const double r = b.shape.radius();
      out << "<circle cx=\"" << fmt(proj.x(b.position.x)) << "\" cy=\"" << fmt(proj.y(b.position.y)) << "\" r=\""
          << fmt(r * proj.scale) << "\" fill=\"" << color << "\" stroke=\"#0f172a\" stroke-width=\"1\"/>\n";
      // A spoke shows the rotation.
      const Vec2 tip = b.position + b.rot.apply({r, 0});
      out << "<line x1=\"" << fmt(proj.x(b.position.x)) << "\" y1=\"" << fmt(proj.y(b.position.y)) << "\" x2=\""
          << fmt(proj.x(tip.x)) << "\" y2=\"" << fmt(proj.y(tip.y)) << "\" stroke=\"#0f172a\" stroke-width=\"1.5\"/>\n";
    } else {
      out << "<polygon points=\"";
      const Transform xf = b.transform();
      bool first = true;
      for (const Vec2& v : b.shape.vertices()) {
        const Vec2 p = xf.apply(v);
        if (!first) out << ' ';
        out << fmt(proj.x(p.x)) << ',' << fmt(proj.y(p.y));
        first = false;
      }
      out << "\" fill=\"" << color << "\" stroke=\"#0f172a\" stroke-width=\"1\"/>\n";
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
