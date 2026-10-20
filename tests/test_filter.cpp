#include "filter.h"
#include "test.h"

using namespace orbit;

TEST(filter_defaults_collide) {
  CollisionFilter a, b;
  CHECK(shouldCollide(a, b));
}

TEST(filter_masks_must_agree_in_both_directions) {
  CollisionFilter player{0x1, 0x2, 0};
  CollisionFilter wall{0x2, 0xFFFFFFFFu, 0};
  CollisionFilter ghost{0x4, 0x1, 0};  // wants to hit players, but players ignore category 4
  CHECK(shouldCollide(player, wall));
  CHECK(shouldCollide(wall, player));
  CHECK(!shouldCollide(player, ghost));
  CHECK(!shouldCollide(ghost, player));
}

TEST(filter_positive_group_forces_collision) {
  CollisionFilter a{0x1, 0x0, 3};
  CollisionFilter b{0x2, 0x0, 3};
  CHECK(shouldCollide(a, b));  // masks say no, shared positive group says yes
}

TEST(filter_negative_group_prevents_collision) {
  CollisionFilter a{0x1, 0xFFFFFFFFu, -2};
  CollisionFilter b{0x1, 0xFFFFFFFFu, -2};
  CollisionFilter c{0x1, 0xFFFFFFFFu, -3};
  CHECK(!shouldCollide(a, b));
  CHECK(shouldCollide(a, c));  // different groups fall back to masks
}

TEST(filter_zero_group_never_overrides) {
  CollisionFilter a{0x1, 0x0, 0};
  CollisionFilter b{0x1, 0x0, 0};
  CHECK(!shouldCollide(a, b));
}
