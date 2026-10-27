#pragma once

#include <string>
#include <utility>
#include <vector>

#include "aabb.h"
#include "world.h"

namespace orbit {

struct RenderOptions {
  int width = 800;            // SVG width in pixels; height follows the view's aspect ratio
  bool showContacts = false;  // draw contact points and normals
  bool showAabbs = false;     // draw each body's bounding box
  bool showJoints = true;     // draw joints: pins, rods, springs, rails and welds
  bool showMotion = false;    // draw the path each moving body covers during the next step
  // Rays to draw: each runs from its start to the first body it hits (or to its end), with a
  // dot and a short normal tick at the hit. Drawn on every frame, so they sweep across moving bodies.
  std::vector<std::pair<Vec2, Vec2>> rays;
  std::string label;          // text drawn in the top-left corner
};

// View that frames every body with a margin; used when a scene has no `view`.
AABB fitView(const World& world, double margin = 0.5);

// One animation frame as a standalone SVG document. World y points up.
std::string renderSvg(const World& world, const AABB& view, const RenderOptions& options = {});

// Coarse text rendering for terminals: '#' marks static bodies, other
// characters mark dynamic bodies by id, '.' is empty space.
std::string renderAscii(const World& world, const AABB& view, int columns = 72, int rows = 24);

}  // namespace orbit
