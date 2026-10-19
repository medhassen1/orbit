#pragma once

#include <utility>
#include <vector>

#include "body.h"

namespace orbit {

using BodyPair = std::pair<int, int>;  // (lower index, higher index)

// Sweep and prune along the x axis. Pairs where both bodies are immovable are
// skipped. The result is sorted so simulation order is deterministic.
std::vector<BodyPair> findPairs(const std::vector<Body>& bodies);

// O(n^2) reference implementation used by tests and benchmarks.
std::vector<BodyPair> findPairsBruteForce(const std::vector<Body>& bodies);

}  // namespace orbit
