#include <cmath>

#include "test.h"
#include "world.h"

using namespace orbit;

namespace {

int addFloor(World& w, double friction = 0.6) {
  BodyDef d;
  d.isStatic = true;
  d.position = {0, -0.5};
  d.friction = friction;
  d.restitution = 0.0;  // the bouncier of the two surfaces wins, so a dead floor lets the ball decide
  return w.addBody(Shape::box(60, 1), d);
}

int count(const World& w, ContactEvent::Kind k) {
  int n = 0;
  for (const ContactEvent& e : w.contactEventLog()) n += e.kind == k ? 1 : 0;
  return n;
}

}  // namespace

TEST(contact_events_are_off_by_default) {
  World w;
  addFloor(w);
  BodyDef d;
  d.position = {0, 1};
  w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.contactEventLog().empty());
  CHECK(w.contactReports().empty());
}

TEST(a_dropped_ball_reports_one_begin_with_its_impact_speed) {
  World w;
  w.settings.recordContactEvents = true;
  const int floor = addFloor(w);
  BodyDef d;
  d.position = {0, 5.5};
  d.restitution = 0.0;
  const int ball = w.addBody(Shape::circle(0.5), d);
  for (int i = 0; i < 180; ++i) w.step();
  CHECK(w.contactEventLog().size() == 1);
  const ContactEvent e = w.contactEventLog()[0];
  CHECK(e.kind == ContactEvent::Kind::Begin);
  CHECK(e.a == floor && e.b == ball);
  CHECK_NEAR(e.normal.y, 1.0, 1e-9);
  CHECK_NEAR(e.impactSpeed, std::sqrt(2.0 * 9.81 * 5.0), 0.3);
  CHECK(e.normalImpulse > 0.0);
  CHECK(e.step > 40 && e.step < 80);
}

TEST(pairs_are_reported_lower_index_first) {
  World w;
  w.settings.recordContactEvents = true;
  BodyDef d;
  d.position = {0, 2};
  const int ball = w.addBody(Shape::circle(0.5), d);  // id 0: dynamic, listed before the floor
  const int floor = addFloor(w);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.contactEventLog().size() >= 1);
  CHECK(w.contactEventLog()[0].a == ball && w.contactEventLog()[0].b == floor);
  CHECK_NEAR(w.contactEventLog()[0].normal.y, -1.0, 1e-9);  // from the ball down to the floor
}

TEST(a_bouncing_ball_alternates_begin_and_end_with_decaying_impact_speeds) {
  World w;
  w.settings.recordContactEvents = true;
  addFloor(w);
  BodyDef d;
  d.position = {0, 4.5};
  d.restitution = 0.8;
  w.addBody(Shape::circle(0.5), d);
  for (int i = 0; i < 300; ++i) w.step();
  const auto& log = w.contactEventLog();
  CHECK(log.size() >= 6);
  for (std::size_t i = 0; i < log.size(); ++i) {
    CHECK(log[i].kind == (i % 2 == 0 ? ContactEvent::Kind::Begin : ContactEvent::Kind::End));
  }
  if (log.size() >= 3) CHECK_NEAR(log[2].impactSpeed / log[0].impactSpeed, 0.8, 0.05);
  CHECK(count(w, ContactEvent::Kind::Begin) >= 3);
}

TEST(resting_contact_impulse_matches_the_weight) {
  World w;
  w.settings.recordContactEvents = true;
  addFloor(w);
  BodyDef d;
  d.position = {0, 0.5};
  d.allowSleep = false;
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.contactReports().size() == 1);
  const ContactReport r = w.contactReports()[0];
  const double weightImpulse = w.body(box).mass * 9.81 * w.settings.dt;
  CHECK_NEAR(r.normalImpulse, weightImpulse, 0.02 * weightImpulse);
  CHECK(r.points == 2);
  CHECK_NEAR(r.normal.y, 1.0, 1e-9);
}

TEST(impulse_reports_add_up_over_substeps) {
  World w;
  w.settings.recordContactEvents = true;
  w.settings.substeps = 4;
  addFloor(w);
  BodyDef d;
  d.position = {0, 0.5};
  d.allowSleep = false;
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 120; ++i) w.step();
  CHECK(w.contactReports().size() == 1);
  const double weightImpulse = w.body(box).mass * 9.81 * w.settings.dt;
  CHECK_NEAR(w.contactReports()[0].normalImpulse, weightImpulse, 0.03 * weightImpulse);
}

TEST(friction_impulse_on_a_slope_balances_the_downhill_pull) {
  World w;
  w.settings.recordContactEvents = true;
  BodyDef g;
  g.isStatic = true;
  g.angle = 0.3;
  g.friction = 1.0;
  w.addBody(Shape::box(60, 1), g);
  BodyDef d;
  d.angle = 0.3;
  d.position = Rot(0.3).apply({0, 1.0});
  d.friction = 1.0;
  d.allowSleep = false;
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 240; ++i) w.step();
  CHECK(w.contactReports().size() == 1);
  const ContactReport r = w.contactReports()[0];
  const double m = w.body(box).mass;
  CHECK_NEAR(r.tangentImpulse, m * 9.81 * std::sin(0.3) * w.settings.dt, 0.05 * m * 9.81 * w.settings.dt);
  CHECK_NEAR(r.normalImpulse, m * 9.81 * std::cos(0.3) * w.settings.dt, 0.03 * m * 9.81 * w.settings.dt);
}

TEST(stay_events_report_every_step_when_asked) {
  World w;
  w.settings.recordContactEvents = true;
  w.settings.reportContactStay = true;
  addFloor(w);
  BodyDef d;
  d.position = {0, 0.5};
  d.allowSleep = false;
  w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 30; ++i) w.step();
  const int before = count(w, ContactEvent::Kind::Stay);
  w.step();
  CHECK(w.contactEvents().size() == 1);
  CHECK(w.contactEvents()[0].kind == ContactEvent::Kind::Stay);
  CHECK(count(w, ContactEvent::Kind::Stay) == before + 1);
  CHECK(count(w, ContactEvent::Kind::Begin) == 1);
  CHECK(count(w, ContactEvent::Kind::End) == 0);
}

TEST(falling_asleep_in_contact_is_not_an_end) {
  World w;
  w.settings.recordContactEvents = true;
  addFloor(w);
  BodyDef d;
  d.position = {0, 0.5};
  const int box = w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 200; ++i) w.step();
  CHECK(w.isAsleep(box));
  CHECK(count(w, ContactEvent::Kind::Begin) == 1);
  CHECK(count(w, ContactEvent::Kind::End) == 0);
  w.applyImpulse(box, {0, 30});  // throw it into the air
  for (int i = 0; i < 20; ++i) w.step();
  CHECK(count(w, ContactEvent::Kind::End) == 1);
}

TEST(a_box_carried_by_a_platform_does_not_chatter) {
  World w;
  w.settings.recordContactEvents = true;
  BodyDef p;
  p.kinematic = true;
  p.velocity = {1, 0};
  p.position = {0, -0.25};
  p.friction = 0.8;
  w.addBody(Shape::box(80, 0.5), p);
  BodyDef d;
  d.position = {0, 0.5};
  d.friction = 0.8;
  w.addBody(Shape::box(1, 1), d);
  for (int i = 0; i < 240; ++i) w.step();
  CHECK(count(w, ContactEvent::Kind::Begin) == 1);
  CHECK(count(w, ContactEvent::Kind::End) == 0);
}

TEST(contact_callback_sees_the_same_events_as_the_log) {
  World w;
  w.settings.recordContactEvents = true;
  int calls = 0;
  w.onContactEvent = [&](const ContactEvent&) { ++calls; };
  addFloor(w);
  BodyDef d;
  d.position = {0, 3};
  d.restitution = 0.7;
  w.addBody(Shape::circle(0.5), d);
  for (int i = 0; i < 200; ++i) w.step();
  CHECK(calls > 0);
  CHECK(static_cast<std::size_t>(calls) == w.contactEventLog().size());
}

TEST(sensor_overlap_accessors) {
  World w;
  BodyDef z;
  z.isStatic = true;
  z.sensor = true;
  z.position = {0, 1};
  const int zone = w.addBody(Shape::box(4, 4), z);
  BodyDef d;
  d.position = {0, 1};
  d.gravityScale = 0.0;
  const int ball = w.addBody(Shape::circle(0.5), d);
  w.step();
  CHECK(w.sensorOverlaps(zone) == std::vector<int>({ball}));
  CHECK(w.isOverlapping(zone, ball));
  CHECK(!w.isOverlapping(ball, zone));
  w.body(ball).position = {20, 1};
  w.step();
  CHECK(w.sensorOverlaps(zone).empty());
}
