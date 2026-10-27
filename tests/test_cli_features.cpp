#include <filesystem>
#include <fstream>
#include <sstream>

#include "cli.h"
#include "test.h"

using namespace orbit;

namespace {

bool parse(std::initializer_list<const char*> args, CliOptions& o, std::string& err) {
  std::vector<const char*> argv{"orbit"};
  argv.insert(argv.end(), args.begin(), args.end());
  return parseArgs(static_cast<int>(argv.size()), argv.data(), o, err);
}

std::string writeScene(const char* name, const std::string& text) {
  const auto p = std::filesystem::temp_directory_path() / (std::string("orbit-cli-") + name + ".txt");
  std::ofstream(p) << text;
  return p.string();
}

}  // namespace

TEST(cli_parses_rays_and_contact_events) {
  CliOptions o;
  std::string err;
  CHECK(parse({"s.txt", "--contact-events", "--ray", "0,5,10,-5", "--ray", "-1.5,2,3e1,4"}, o, err));
  CHECK(o.contactEvents);
  CHECK(o.rays.size() == 2);
  CHECK(o.rays[0].from == Vec2(0, 5) && o.rays[0].to == Vec2(10, -5));
  CHECK(o.rays[1].from == Vec2(-1.5, 2) && o.rays[1].to == Vec2(30, 4));
}

TEST(cli_rejects_malformed_rays) {
  for (const char* bad : {"1,2,3", "1,2,3,4,5", "a,b,c,d", "1;2;3;4", "1,2,3,", ",1,2,3", "1,2,3,nan"}) {
    CliOptions o;
    std::string err;
    CHECK(!parse({"s.txt", "--ray", bad}, o, err));
    CHECK(err.find("--ray expects") != std::string::npos);
  }
  CliOptions o;
  std::string err;
  CHECK(!parse({"s.txt", "--ray"}, o, err));
}

TEST(cli_prints_contact_events_with_impact_speed) {
  const std::string scene = writeScene("events",
                                       "box size=20,1 pos=0,-0.5 static restitution=0 name=floor\n"
                                       "circle radius=0.5 pos=0,5.5 restitution=0 name=ball\n");
  CliOptions o;
  std::string err;
  CHECK(parse({scene.c_str(), "--steps", "120", "--contact-events"}, o, err));
  std::ostringstream out, errs;
  CHECK(runCli(o, out, errs) == 0);
  const std::string text = out.str();
  CHECK(text.find("floor and ball touched at 9.") != std::string::npos);  // sqrt(2 g 5) = 9.9 m/s
  CHECK(text.find("separated") == std::string::npos);
}

TEST(cli_ray_reports_the_hit_or_a_miss) {
  const std::string scene = writeScene("ray",
                                       "gravity 0 0\n"
                                       "circle radius=1 pos=5,0 name=target static\n");
  CliOptions o;
  std::string err;
  CHECK(parse({scene.c_str(), "--steps", "1", "--ray", "0,0,10,0", "--ray", "0,3,10,3"}, o, err));
  std::ostringstream out, errs;
  CHECK(runCli(o, out, errs) == 0);
  const std::string text = out.str();
  CHECK(text.find("hit target at (4.000, 0.000), fraction 0.400, normal (-1.000, 0.000)") != std::string::npos);
  CHECK(text.find("(0, 3) -> (10, 3): no hit") != std::string::npos);
}
