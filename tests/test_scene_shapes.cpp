#include <cmath>
#include <string>

#include "render.h"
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

double polygonArea(const std::vector<Vec2>& p) {
  double a = 0.0;
  for (std::size_t i = 0; i < p.size(); ++i) a += cross(p[i], p[(i + 1) % p.size()]);
  return 0.5 * a;
}

}  // namespace

TEST(scene_capsule_and_rounded_boxes) {
  const Scene s = parseScene(
      "capsule length=2 radius=0.5 pos=0,0\n"
      "box size=2,1 radius=0.25 pos=5,0\n"
      "box size=2,1 round=0.25 pos=10,0\n"
      "polygon points=0,0;2,0;1,2 radius=0.1 pos=15,0\n");
  const World& w = s.world;
  CHECK(w.bodies().size() == 4);
  CHECK(w.body(0).shape.vertexCount() == 2);
  CHECK_NEAR(w.body(0).shape.radius(), 0.5, 1e-12);
  // radius= grows the box outward; round= keeps its outer size.
  CHECK_NEAR(w.body(1).aabb().hi.x - w.body(1).aabb().lo.x, 2.5, 1e-9);
  CHECK_NEAR(w.body(2).aabb().hi.x - w.body(2).aabb().lo.x, 2.0, 1e-9);
  CHECK(w.body(3).shape.isRounded());
}

TEST(scene_shape_errors_name_the_problem) {
  CHECK(parseError("capsule radius=0.5\n").find("capsule needs length= and radius=") != std::string::npos);
  CHECK(parseError("capsule length=1 radius=0\n").find("capsule radius") != std::string::npos);
  CHECK(parseError("box size=1,1 radius=0.1 round=0.1\n").find("not both") != std::string::npos);
  CHECK(parseError("box size=1,1 round=0.9\n").find("larger than half") != std::string::npos);
  CHECK(parseError("polygon points=0,0;1,0;0,1 round=0.1\n").find("only for boxes") != std::string::npos);
  CHECK(parseError("box size=1,1 radius=-1\n").find("radius must not be negative") != std::string::npos);
}

TEST(scene_kinematic_bodies_and_drives) {
  Scene s = parseScene(
      "gravity 0 -9.81\n"
      "box size=4,0.5 pos=0,2 kinematic vel=1,0 name=slider\n"
      "box size=4,0.5 pos=0,6 kinematic swing=3,0 period=4 name=swinger\n"
      "box size=1,1 pos=0,9 fixedrotation gravityscale=0.5\n");
  World& w = s.world;
  CHECK(w.body(0).kinematic && !w.body(0).isDynamic());
  CHECK(w.body(1).hasDrive);
  CHECK(w.body(1).drive.origin == Vec2(0, 6));
  CHECK(w.body(2).fixedRotation && w.body(2).invInertia == 0.0);
  CHECK_NEAR(w.body(2).gravityScale, 0.5, 1e-12);
  for (int i = 0; i < 60; ++i) w.step();
  CHECK_NEAR(w.body(0).position.x, 1.0, 1e-9);
  CHECK_NEAR(w.body(1).position.x, 3.0 * std::sin(2.0 * kPi * 1.0 / 4.0), 1e-9);
}

TEST(scene_kinematic_errors) {
  CHECK(parseError("box size=1,1 kinematic static\n").find("both static and kinematic") != std::string::npos);
  CHECK(parseError("box size=1,1 kinematic bullet\n").find("kinematic body cannot be a bullet") != std::string::npos);
  CHECK(parseError("box size=1,1 swing=1,0 period=2\n").find("add the 'kinematic' flag") != std::string::npos);
  CHECK(parseError("box size=1,1 kinematic swing=1,0\n").find("needs period") != std::string::npos);
  CHECK(parseError("box size=1,1 kinematic swing=1,0 period=0\n").find("period must be positive") != std::string::npos);
  CHECK(parseError("box size=1,1 kinematic period=2\n").find("need swing") != std::string::npos);
  CHECK(parseError("box size=1,1 gravityscale=abc\n").find("invalid number") != std::string::npos);
}

TEST(outline_of_a_rounded_box_encloses_the_expected_area) {
  const Shape s = Shape::polygon({{-1, -0.5}, {1, -0.5}, {1, 0.5}, {-1, 0.5}}, 0.5);
  const std::vector<Vec2> o = s.outline(16);
  CHECK(o.size() > 16);
  // A fine polygon inscribed in the true outline is a little smaller, never larger.
  CHECK(polygonArea(o) <= s.area() + 1e-9);
  CHECK(polygonArea(o) > 0.995 * s.area());
  for (const Vec2& p : o) CHECK(s.containsLocal(p * 0.9999));
}

TEST(outline_of_sharp_polygons_and_circles) {
  const Shape box = Shape::box(2, 1);
  CHECK(box.outline().size() == 4);
  const Shape c = Shape::circle(1.0);
  const std::vector<Vec2> o = c.outline();
  CHECK(o.size() >= 8);
  for (const Vec2& p : o) CHECK_NEAR(length(p), 1.0, 1e-12);
}

TEST(svg_draws_rounded_shapes_and_marks_kinematic_bodies) {
  Scene s = parseScene(
      "capsule length=2 radius=0.5 pos=0,3\n"
      "box size=4,0.5 kinematic pos=0,0\n");
  RenderOptions opt;
  opt.width = 400;
  const std::string svg = renderSvg(s.world, AABB({-4, -2}, {4, 5}), opt);
  CHECK(svg.find("#a78bfa") != std::string::npos);  // kinematic colour
  // The capsule polygon carries many more than four points.
  const std::size_t at = svg.find("<polygon points=\"");
  CHECK(at != std::string::npos);
  std::size_t commas = 0;
  for (std::size_t i = at; i < svg.find("\"", at + 17); ++i) commas += svg[i] == ',' ? 1 : 0;
  CHECK(commas >= 12);
}

TEST(a_phased_swing_starts_exactly_where_the_body_was_drawn) {
  Scene s = parseScene("box size=2,0.5 pos=3,4 kinematic swing=2,1 period=4 phase=90\n");
  World& w = s.world;
  const Vec2 start = w.body(0).position;
  CHECK_NEAR(start.x, 3.0, 1e-12);
  w.step();
  // Phase 90 starts at the end of the swing, at rest: after one step it has barely moved.
  CHECK(distance(w.body(0).position, start) < 1e-3);
  for (int i = 0; i < 119; ++i) w.step();  // two seconds: half a period, the far end of the swing
  CHECK_NEAR(w.body(0).position.x, 3.0 - 4.0, 1e-9);
  CHECK_NEAR(w.body(0).position.y, 4.0 - 2.0, 1e-9);
}

TEST(scene_ray_directive_stores_rays_for_drawing) {
  const Scene s = parseScene("ray 0 0 4 3\nray -1 -1 -2 -2\n");
  CHECK(s.rays.size() == 2);
  CHECK(s.rays[0].first == Vec2(0, 0) && s.rays[0].second == Vec2(4, 3));
}
