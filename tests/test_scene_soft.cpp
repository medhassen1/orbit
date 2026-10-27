#include <cmath>
#include <string>

#include "scene.h"
#include "test.h"

using namespace orbit;

namespace {

std::string parseError(const std::string& text) {
  try {
    parseScene(text);
  } catch (const SceneError& e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(scene_blob_creates_named_particles_and_a_pressure_ring) {
  Scene s = parseScene(
      "gravity 0 -9.81\n"
      "box size=40,1 pos=0,-0.5 static\n"
      "blob center=0,3 radius=1 segments=10 inflation=1.5 frequency=4 damping=0.4 name=jelly\n");
  World& w = s.world;
  CHECK(w.bodies().size() == 1 + 10);
  CHECK(w.body(1).name == "jelly0" && w.body(10).name == "jelly9");
  CHECK(w.joints().size() == 10 + 10 + 5);
  CHECK(w.pressureBodies().size() == 1);
  for (int i = 0; i < 120; ++i) w.step();
  for (int i = 1; i <= 10; ++i) CHECK(std::isfinite(w.body(i).position.y));
}

TEST(scene_blob_particles_can_be_used_in_joints) {
  Scene s = parseScene(
      "gravity 0 0\n"
      "blob center=0,0 radius=1 segments=8 name=b nobraces inflation=0\n"
      "box size=1,1 pos=5,0 name=anchor static\n"
      "joint distance a=b0 b=anchor anchor_a=0,0 anchor_b=0,0 length=4.2\n");
  CHECK(s.world.joints().size() == 8 + 1);
  CHECK(s.world.pressureBodies().empty());
}

TEST(scene_rope_pins_and_springs) {
  Scene s = parseScene(
      "rope from=0,5 to=4,5 segments=8 pin=from name=r\n"
      "rope from=0,2 to=4,2 segments=4 pin=both frequency=6 damping=0.5\n");
  const World& w = s.world;
  CHECK(w.bodies().size() == 9 + 5);
  CHECK(!w.body(0).isDynamic() && w.body(1).isDynamic() && w.body(8).isDynamic());
  CHECK(!w.body(9).isDynamic() && !w.body(13).isDynamic());
  CHECK(w.joints().size() == 8 + 4);
  CHECK(w.joint(8).def().frequency == 6.0);
  CHECK(w.body(3).name == "r3");
}

TEST(scene_cloth_pin_modes) {
  const std::string base = "cloth origin=0,5 size=3,2 grid=6,4 ";
  Scene top = parseScene(base + "\n");
  int pinned = 0;
  for (const Body& b : top.world.bodies()) pinned += b.isDynamic() ? 0 : 1;
  CHECK(pinned == 6);
  Scene corners = parseScene(base + "pin=corners noshear nobend\n");
  pinned = 0;
  for (const Body& b : corners.world.bodies()) pinned += b.isDynamic() ? 0 : 1;
  CHECK(pinned == 2);
  CHECK(corners.world.joints().size() == (5 * 4) + (6 * 3));  // structural springs only
  Scene none = parseScene(base + "pin=none\n");
  pinned = 0;
  for (const Body& b : none.world.bodies()) pinned += b.isDynamic() ? 0 : 1;
  CHECK(pinned == 0);
}

TEST(scene_soft_body_errors) {
  CHECK(parseError("blob wobble=1\n").find("unknown blob option 'wobble'") != std::string::npos);
  CHECK(parseError("blob radius=0\n").find("blob radius must be positive") != std::string::npos);
  CHECK(parseError("blob segments=4\n").find("at least 6 segments") != std::string::npos);
  CHECK(parseError("rope from=0,0\n").find("rope needs from=x,y and to=x,y") != std::string::npos);
  CHECK(parseError("rope from=0,0 to=1,0 pin=left\n").find("pin= expects") != std::string::npos);
  CHECK(parseError("rope from=0,0 to=0,0\n").find("distinct end points") != std::string::npos);
  CHECK(parseError("cloth origin=0,0 size=1,1\n").find("cloth needs origin") != std::string::npos);
  CHECK(parseError("cloth origin=0,0 size=1,1 grid=1,4\n").find("at least 2 columns") != std::string::npos);
  CHECK(parseError("cloth origin=0,0 size=1,1 grid=4\n").find("grid expects columns,rows") != std::string::npos);
  CHECK(parseError("cloth origin=0,0 size=1,1 grid=4,4 pin=middle\n").find("pin= expects") != std::string::npos);
  CHECK(parseError("blob name=a segments=6\nblob name=a segments=6\n").find("already used") != std::string::npos);
}
