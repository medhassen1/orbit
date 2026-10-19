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
