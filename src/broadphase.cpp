#include "broadphase.h"

#include <algorithm>

#include "collision.h"

namespace orbit {

namespace {

// A body takes part in the simulation only while it is dynamic and awake.
// (A kinematic body that is moving counts: it must wake whatever it runs into.)
bool isActive(const Body& b) { return (b.isDynamic() && b.awake) || b.isMovingKinematic(); }

bool skipPair(const Body& a, const Body& b) {
  if (!shouldCollide(a.filter, b.filter)) return true;
  // Sensors keep watching sleeping bodies so an exit is never missed, but two
  // sensors, or a sensor and a static body, never matter to each other.
  if (a.sensor || b.sensor) {
    if (a.sensor && b.sensor) return true;
    const Body& other = a.sensor ? b : a;
    const Body& sensor = a.sensor ? a : b;
    return !other.isDynamic() && !sensor.isDynamic();
  }
  if (!a.isDynamic() && !b.isDynamic()) return true;  // static and kinematic bodies never collide with each other
  return !isActive(a) && !isActive(b);
}

}  // namespace

std::vector<BodyPair> findPairsBruteForce(const std::vector<Body>& bodies) {
  std::vector<AABB> boxes;
  boxes.reserve(bodies.size());
  for (const Body& b : bodies) boxes.push_back(b.aabb().expanded(kContactMargin * 0.5));
  std::vector<BodyPair> pairs;
  for (std::size_t i = 0; i < bodies.size(); ++i) {
    for (std::size_t j = i + 1; j < bodies.size(); ++j) {
      if (skipPair(bodies[i], bodies[j])) continue;
      if (boxes[i].overlaps(boxes[j])) pairs.emplace_back(static_cast<int>(i), static_cast<int>(j));
    }
  }
  return pairs;
}

std::vector<BodyPair> findPairs(const std::vector<Body>& bodies) {
  const std::size_t n = bodies.size();
  std::vector<AABB> boxes;
  boxes.reserve(n);
  for (const Body& b : bodies) boxes.push_back(b.aabb().expanded(kContactMargin * 0.5));

  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) order[i] = i;
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    if (boxes[a].lo.x != boxes[b].lo.x) return boxes[a].lo.x < boxes[b].lo.x;
    return a < b;
  });

  std::vector<BodyPair> pairs;
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t a = order[i];
    for (std::size_t j = i + 1; j < n; ++j) {
      const std::size_t b = order[j];
      if (boxes[b].lo.x > boxes[a].hi.x) break;
      if (skipPair(bodies[a], bodies[b])) continue;
      if (boxes[a].lo.y > boxes[b].hi.y || boxes[b].lo.y > boxes[a].hi.y) continue;
      pairs.emplace_back(static_cast<int>(std::min(a, b)), static_cast<int>(std::max(a, b)));
    }
  }
  std::sort(pairs.begin(), pairs.end());
  return pairs;
}

}  // namespace orbit
