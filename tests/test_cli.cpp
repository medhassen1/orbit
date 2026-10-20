#include <filesystem>
#include <fstream>
#include <sstream>

#include "cli.h"
#include "test.h"
#include "version.h"

using namespace orbit;

namespace {

bool parse(std::initializer_list<const char*> args, CliOptions& o, std::string& err) {
  std::vector<const char*> argv{"orbit"};
  argv.insert(argv.end(), args.begin(), args.end());
  return parseArgs(static_cast<int>(argv.size()), argv.data(), o, err);
}

std::string scenesDir() { return ORBIT_SCENES_DIR; }

std::string tempDir(const char* name) {
  auto p = std::filesystem::temp_directory_path() / (std::string("orbit-test-") + name);
  std::filesystem::remove_all(p);
  std::filesystem::create_directories(p);
  return p.string();
}

}  // namespace

TEST(cli_parses_all_options) {
  CliOptions o;
  std::string err;
  CHECK(parse({"scene.txt", "--steps", "10", "--every", "2", "--out", "frames", "--csv", "t.csv", "--dt", "0.01",
               "--width", "400", "--ascii", "--contacts", "--checksum", "--stats"},
              o, err));
  CHECK(o.scenePath == "scene.txt");
  CHECK_EQ(o.steps, 10);
  CHECK_EQ(o.every, 2);
  CHECK(o.outDir == "frames");
  CHECK(o.csvPath == "t.csv");
  CHECK_NEAR(o.dt, 0.01, 1e-12);
  CHECK_EQ(o.width, 400);
  CHECK(o.ascii && o.contacts && o.checksum && o.stats);
}

TEST(cli_rejects_bad_input) {
  const char* const bad[][3] = {
      {"--steps", "abc", "s.txt"}, {"--steps", "-1", "s.txt"}, {"--every", "0", "s.txt"},
      {"--width", "10", "s.txt"},  {"--dt", "0", "s.txt"},     {"--dt", "1", "s.txt"},
      {"--bogus", "x", "s.txt"},
  };
  for (const auto& b : bad) {
    CliOptions o;
    std::string err;
    CHECK(!parse({b[0], b[1], b[2]}, o, err));
    CHECK(!err.empty());
  }
  CliOptions o;
  std::string err;
  CHECK(!parse({}, o, err));
  CHECK(err == "missing scene file");
  CliOptions two;
  CHECK(!parse({"a.txt", "b.txt"}, two, err));
  CHECK(err.find("unexpected argument") != std::string::npos);
  CliOptions dangling;
  CHECK(!parse({"a.txt", "--steps"}, dangling, err));
  CHECK(err.find("needs a value") != std::string::npos);
}

TEST(cli_help_and_version) {
  CliOptions o;
  std::string err;
  CHECK(parse({"--help"}, o, err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  CHECK(out.str().find("usage: orbit") != std::string::npos);
  CliOptions v;
  CHECK(parse({"--version"}, v, err));
  std::ostringstream vout;
  CHECK_EQ(runCli(v, vout, errs), 0);
  CHECK(vout.str() == std::string("orbit ") + version() + "\n");
}

TEST(cli_runs_a_scene_and_writes_frames_and_csv) {
  std::string dir = tempDir("frames");
  CliOptions o;
  std::string err;
  std::string scene = scenesDir() + "/stack.txt";
  std::string csv = dir + "/trace.csv";
  std::string frames = dir + "/frames";
  CHECK(parse({scene.c_str(), "--steps", "20", "--every", "5", "--out", frames.c_str(), "--csv", csv.c_str(), "--stats",
               "--checksum", "--ascii"},
              o, err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  std::string text = out.str();
  CHECK(text.find("simulated 6 bodies for 20 steps") != std::string::npos);
  CHECK(text.find("wrote 5 frames") != std::string::npos);  // steps 0,5,10,15,20
  CHECK(text.find("checksum ") != std::string::npos);
  CHECK(text.find("energy ") != std::string::npos);
  CHECK(text.find('#') != std::string::npos);
  CHECK(std::filesystem::exists(frames + "/frame_00000.svg"));
  CHECK(std::filesystem::exists(frames + "/frame_00004.svg"));
  CHECK(!std::filesystem::exists(frames + "/frame_00005.svg"));
  std::ifstream f(csv);
  std::string header;
  std::getline(f, header);
  CHECK(header.rfind("step,time", 0) == 0);
}

TEST(cli_reports_scene_errors) {
  std::string dir = tempDir("bad");
  std::ofstream(dir + "/bad.txt") << "circle pos=1,2\n";
  CliOptions o;
  std::string err;
  std::string path = dir + "/bad.txt";
  CHECK(parse({path.c_str()}, o, err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 1);
  CHECK(errs.str().find("line 1: circle needs radius") != std::string::npos);

  CliOptions missing;
  CHECK(parse({"/no/such/scene.txt"}, missing, err));
  std::ostringstream e2;
  CHECK_EQ(runCli(missing, out, e2), 1);
  CHECK(e2.str().find("cannot open") != std::string::npos);
}

TEST(cli_dt_override_changes_simulated_time) {
  CliOptions o;
  std::string err;
  std::string scene = scenesDir() + "/bounce.txt";
  CHECK(parse({scene.c_str(), "--steps", "100", "--dt", "0.01"}, o, err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  CHECK(out.str().find("(1 s)") != std::string::npos);
}
