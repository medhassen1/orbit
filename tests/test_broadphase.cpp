#include "broadphase.h"
#include "test.h"

using namespace orbit;

namespace {

Body circleAt(double x, double y, double r = 0.5, bool isStatic = false) {
  BodyDef d;
  d.position = {x, y};
  d.isStatic = isStatic;
  return Body::create(Shape::circle(r), d);
}

// Small deterministic generator so the test needs no <random> state.
struct Lcg {
  unsigned long long s = 12345;
  double next() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>((s >> 33) & 0xFFFFFF) / static_cast<double>(0x1000000);
  }
};

}  // namespace

TEST(broadphase_finds_overlapping_pairs_only) {
  std::vector<Body> bodies{circleAt(0, 0), circleAt(0.8, 0), circleAt(10, 10)};
  auto pairs = findPairs(bodies);
  CHECK_EQ(static_cast<int>(pairs.size()), 1);
  CHECK(pairs[0] == BodyPair(0, 1));
}

TEST(broadphase_skips_static_static_pairs) {
  std::vector<Body> bodies{circleAt(0, 0, 1, true), circleAt(0.5, 0, 1, true), circleAt(0.2, 0, 1, false)};
  auto pairs = findPairs(bodies);
  CHECK_EQ(static_cast<int>(pairs.size()), 2);
  CHECK(pairs[0] == BodyPair(0, 2));
  CHECK(pairs[1] == BodyPair(1, 2));
}

TEST(broadphase_matches_brute_force_on_random_scenes) {
  Lcg rng;
  for (int round = 0; round < 20; ++round) {
    std::vector<Body> bodies;
    for (int i = 0; i < 60; ++i) {
      bool isStatic = rng.next() < 0.2;
      bodies.push_back(circleAt(rng.next() * 20, rng.next() * 20, 0.3 + rng.next(), isStatic));
    }
    CHECK(findPairs(bodies) == findPairsBruteForce(bodies));
  }
}

TEST(broadphase_handles_empty_and_single) {
  CHECK(findPairs({}).empty());
  CHECK(findPairs({circleAt(0, 0)}).empty());
}

TEST(broadphase_pairs_are_sorted_and_ordered) {
  std::vector<Body> bodies{circleAt(2, 0), circleAt(1, 0), circleAt(0, 0)};
  auto pairs = findPairs(bodies);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    CHECK(pairs[i].first < pairs[i].second);
    if (i > 0) CHECK(pairs[i - 1] < pairs[i]);
  }
}

TEST(broadphase_skips_pairs_the_filter_forbids) {
  Body a = circleAt(0, 0);
  Body b = circleAt(0.5, 0);
  a.filter.category = 0x1;
  a.filter.mask = 0x1;
  b.filter.category = 0x2;
  std::vector<Body> bodies{a, b};
  CHECK(findPairs(bodies).empty());
  CHECK(findPairsBruteForce(bodies).empty());
  bodies[0].filter.mask = 0xFF;  // now both agree
  CHECK(findPairs(bodies).size() == 1);
}

TEST(broadphase_skips_pairs_of_sleeping_bodies) {
  std::vector<Body> bodies{circleAt(0, 0), circleAt(0.5, 0)};
  bodies[0].awake = false;
  CHECK(findPairs(bodies).size() == 1);  // one awake side is enough
  bodies[1].awake = false;
  CHECK(findPairs(bodies).empty());
  CHECK(findPairsBruteForce(bodies).empty());
}

TEST(broadphase_skips_sleeper_against_static_ground) {
  std::vector<Body> bodies{circleAt(0, 0, 0.5, true), circleAt(0.5, 0)};
  bodies[1].awake = false;
  CHECK(findPairs(bodies).empty());
}

TEST(broadphase_keeps_sensors_watching_sleeping_bodies) {
  std::vector<Body> bodies{circleAt(0, 0, 0.5, true), circleAt(0.5, 0)};
  bodies[0].sensor = true;
  bodies[1].awake = false;
  CHECK(findPairs(bodies).size() == 1);   // so an exit is never missed
  bodies[1].isStatic = true;
  bodies[1].invMass = 0.0;
  CHECK(findPairs(bodies).empty());       // sensor versus static is pointless
}

TEST(broadphase_ignores_pairs_of_sensors) {
  std::vector<Body> bodies{circleAt(0, 0), circleAt(0.5, 0)};
  bodies[0].sensor = true;
  bodies[1].sensor = true;
  CHECK(findPairs(bodies).empty());
}

TEST(broadphase_sweep_and_brute_force_agree_with_filters_and_sleep) {
  Lcg rng;
  std::vector<Body> bodies;
  for (int i = 0; i < 80; ++i) {
    Body b = circleAt(rng.next() * 10, rng.next() * 10, 0.4, i % 9 == 0);
    b.filter.category = 1u << (i % 3);
    b.filter.mask = 0xFFFFFFFFu ^ (1u << ((i + 1) % 3));
    b.filter.group = (i % 7 == 0) ? -1 : 0;
    b.awake = i % 5 != 0;
    b.sensor = i % 11 == 0 && !b.isStatic;
    bodies.push_back(b);
  }
  CHECK(findPairs(bodies) == findPairsBruteForce(bodies));
}

