#pragma once

#include <utility>
#include <vector>

#include "body.h"

namespace orbit {

using BodyPair = std::pair<int, int>;  // (lower index, higher index)

// Memory that findPairs can reuse from one call to the next. Bodies barely move between
// steps, so the sorted order from the last call is almost right and is repaired with an
// insertion sort instead of sorted from scratch. The result does not depend on the scratch.
struct BroadphaseScratch {
  std::vector<AABB> boxes;
  std::vector<std::size_t> order;
};

// Sweep and prune along the x axis. Pairs where both bodies are immovable are
// skipped. The result is sorted so simulation order is deterministic.
std::vector<BodyPair> findPairs(const std::vector<Body>& bodies);
std::vector<BodyPair> findPairs(const std::vector<Body>& bodies, BroadphaseScratch& scratch);

// O(n^2) reference implementation used by tests and benchmarks.
std::vector<BodyPair> findPairsBruteForce(const std::vector<Body>& bodies);

}  // namespace orbit
