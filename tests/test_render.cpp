#include <sstream>

#include "render.h"
#include "scene.h"
#include "test.h"
#include "trace.h"

using namespace orbit;

namespace {

World smallWorld() {
  World w;
  BodyDef g;
  g.position = {0, -0.5};
  g.isStatic = true;
  w.addBody(Shape::box(10, 1), g);
  BodyDef c;
  c.position = {0, 1};
  c.name = "ball";
  w.addBody(Shape::circle(0.5), c);
  BodyDef b;
  b.position = {2, 1};
  w.addBody(Shape::box(1, 1), b);
  return w;
}

int countOf(const std::string& text, const std::string& needle) {
  int n = 0;
  for (std::size_t pos = text.find(needle); pos != std::string::npos; pos = text.find(needle, pos + 1)) ++n;
  return n;
}

}  // namespace

TEST(render_fit_view_contains_all_bodies) {
  World w = smallWorld();
  AABB v = fitView(w, 1.0);
  for (const Body& b : w.bodies()) {
    AABB a = b.aabb();
    CHECK(v.contains(a.lo));
    CHECK(v.contains(a.hi));
  }
  CHECK_NEAR(v.lo.x, -6.0, 1e-9);
  CHECK(fitView(World()).hi.x > 0.0);
}

TEST(render_svg_has_one_shape_per_body) {
  World w = smallWorld();
  std::string svg = renderSvg(w, fitView(w));
  CHECK(svg.rfind("<svg ", 0) == 0);
  CHECK(svg.find("</svg>") != std::string::npos);
  CHECK_EQ(countOf(svg, "<circle"), 1);
  CHECK_EQ(countOf(svg, "<polygon"), 2);
  CHECK(svg.find("#6b7280") != std::string::npos);  // static body colour
}

TEST(render_svg_flips_y_so_up_is_up) {
  World w;
  BodyDef hi;
  hi.position = {0, 4};
  w.addBody(Shape::circle(0.25), hi);
  BodyDef lo;
  lo.position = {0, 0};
  w.addBody(Shape::circle(0.25), lo);
  AABB view({-1, -1}, {1, 5});
  RenderOptions ro;
  ro.width = 100;
  std::string svg = renderSvg(w, view, ro);
  // scale = 50 px per unit: y=4 -> (5-4)*50 = 50, y=0 -> 250
  CHECK(svg.find("cy=\"50.000\"") != std::string::npos);
  CHECK(svg.find("cy=\"250.000\"") != std::string::npos);
  CHECK(svg.find("height=\"300.000\"") != std::string::npos);
}

TEST(render_svg_options) {
  World w = smallWorld();
  for (int i = 0; i < 3; ++i) w.step();
  RenderOptions ro;
  ro.showAabbs = true;
  ro.label = "a<b & \"c\"";
  std::string svg = renderSvg(w, fitView(w), ro);
  CHECK(svg.find("a&lt;b &amp; &quot;c&quot;") != std::string::npos);
  CHECK(countOf(svg, "<rect") == 4);  // background + one box per body
  ro.showContacts = true;
  ro.showAabbs = false;
  World resting = smallWorld();
  resting.body(1).position.y = 0.49;
  resting.step();
  std::string withContacts = renderSvg(resting, fitView(resting), ro);
  CHECK(withContacts.find("#ef4444") != std::string::npos);
}

TEST(render_svg_is_deterministic) {
  World a = smallWorld(), b = smallWorld();
  for (int i = 0; i < 30; ++i) {
    a.step();
    b.step();
  }
  CHECK(renderSvg(a, fitView(a)) == renderSvg(b, fitView(b)));
}

TEST(render_ascii_marks_static_and_dynamic_bodies) {
  World w = smallWorld();
  std::string art = renderAscii(w, AABB({-6, -1.5}, {6, 3}), 48, 18);
  CHECK(art.find('#') != std::string::npos);
  CHECK(art.find('x') != std::string::npos);  // body id 1 -> 'x'
  CHECK(art.find('O') != std::string::npos);  // body id 2 -> 'O'
  int lines = countOf(art, "\n");
  CHECK_EQ(lines, 18);
  // ground is at the bottom, ball above it
  CHECK(art.find('#') > art.find('x'));
}

TEST(trace_writes_header_and_rows) {
  World w = smallWorld();
  std::ostringstream out;
  CsvTrace trace(out);
  trace.sample(w);
  w.step();
  trace.sample(w);
  std::string csv = out.str();
  CHECK(csv.rfind("step,time,id,name,x,y,angle,vx,vy,omega,awake\n", 0) == 0);
  CHECK_EQ(countOf(csv, "\n"), 1 + 3 + 3);
  CHECK(csv.find(",ball,") != std::string::npos);
  CHECK(csv.find("\n1,0.016667,") != std::string::npos);
}

TEST(trace_records_whether_each_body_is_awake) {
  World w = smallWorld();
  w.sleep(2);
  std::ostringstream out;
  CsvTrace trace(out);
  trace.sample(w);
  const std::string csv = out.str();
  CHECK(csv.find(",ball,") != std::string::npos);
  CHECK(countOf(csv, ",0\n") == 1);   // only the sleeping box
  CHECK(countOf(csv, ",1\n") == 2);   // the ball; the static ground never sleeps
}

TEST(render_outlines_bullets_and_draws_motion_streaks_on_request) {
  Scene s = parseScene(
      "gravity 0 0\n"
      "view -2 -2 20 2\n"
      "circle pos=0,0 radius=0.2 vel=300,0 bullet\n"
      "circle pos=5,1 radius=0.2\n");
  const AABB view = s.view;
  const std::string plain = renderSvg(s.world, view);
  CHECK(plain.find("#f97316") != std::string::npos);  // the bullet outline
  CHECK(plain.find("#fbbf24") == std::string::npos);  // no streaks unless asked
  RenderOptions ro;
  ro.showMotion = true;
  const std::string moving = renderSvg(s.world, view, ro);
  std::size_t streaks = 0;
  for (std::size_t at = moving.find("#fbbf24"); at != std::string::npos; at = moving.find("#fbbf24", at + 1)) ++streaks;
  CHECK_EQ(static_cast<int>(streaks), 1);  // only the moving body
}

TEST(svg_draws_rays_to_their_hit_or_dashed_when_they_miss) {
  World w;
  BodyDef d;
  d.position = {5, 0};
  d.isStatic = true;
  w.addBody(Shape::circle(1.0), d);
  RenderOptions opt;
  opt.width = 400;
  opt.rays.emplace_back(Vec2(0, 0), Vec2(10, 0));   // hits
  opt.rays.emplace_back(Vec2(0, 3), Vec2(10, 3));   // misses
  const std::string svg = renderSvg(w, AABB({-1, -4}, {11, 4}), opt);
  CHECK(countOf(svg, "#22d3ee") == 4);               // the hit: ray line, normal tick and dot; the miss: one dashed line
  CHECK(svg.find("stroke-dasharray=\"5 4\"") != std::string::npos);
  RenderOptions none;
  none.width = 400;
  CHECK(renderSvg(w, AABB({-1, -4}, {11, 4}), none).find("#22d3ee") == std::string::npos);
}

TEST(svg_draws_big_spring_lattices_as_plain_lines) {
  World w;
  for (int i = 0; i < 70; ++i) {
    BodyDef d;
    d.position = {static_cast<double>(i) * 0.5, 0};
    w.addBody(Shape::circle(0.1), d);
  }
  for (int i = 0; i + 1 < 70; ++i) {
    JointDef j;
    j.type = JointType::Distance;
    j.a = i;
    j.b = i + 1;
    j.length = 0.5;
    j.frequency = 5.0;
    w.addJoint(j);
  }
  RenderOptions opt;
  opt.width = 600;
  const std::string svg = renderSvg(w, AABB({-1, -1}, {36, 1}), opt);
  CHECK(countOf(svg, "#64748b") == 69);             // one thin line per spring
  CHECK(countOf(svg, "#fde68a") == 0);              // no zigzag ink
  CHECK(svg.size() < 30000);  // zigzags would add about 17 more line segments per spring
}
