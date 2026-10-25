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

TEST(cli_parses_html_and_preview_options) {
  CliOptions o;
  std::string err;
  CHECK(parse({"s.txt", "--html", "play.html", "--fps", "24", "--cols", "40", "--rows", "10", "--aabbs"}, o, err));
  CHECK(o.htmlPath == "play.html");
  CHECK_EQ(o.fps, 24);
  CHECK_EQ(o.cols, 40);
  CHECK_EQ(o.rows, 10);
  CHECK(o.aabbs);
  CliOptions bad;
  CHECK(!parse({"s.txt", "--cols", "1000"}, bad, err));
  CliOptions bad2;
  CHECK(!parse({"s.txt", "--fps", "0"}, bad2, err));
}

TEST(cli_writes_html_player_and_sized_ascii) {
  std::string dir = tempDir("html");
  std::string scene = scenesDir() + "/bounce.txt";
  std::string html = dir + "/play.html";
  CliOptions o;
  std::string err;
  CHECK(parse({scene.c_str(), "--steps", "10", "--every", "5", "--html", html.c_str(), "--ascii", "--cols", "20", "--rows", "5"}, o,
              err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  CHECK(out.str().find("wrote HTML player with 3 frames") != std::string::npos);
  std::ifstream f(html);
  std::stringstream content;
  content << f.rdbuf();
  CHECK(content.str().find("const frames = [") != std::string::npos);
  CHECK(content.str().find("<circle") != std::string::npos);
  // 20 columns x 5 rows of ASCII art follow the summary lines
  std::string text = out.str();
  std::size_t art = text.rfind("\n", text.size() - 2);
  CHECK(text.size() - art - 2 == 20);

  CliOptions unwritable;
  CHECK(parse({scene.c_str(), "--steps", "1", "--html", "/no/such/dir/x.html"}, unwritable, err));
  std::ostringstream e2;
  CHECK_EQ(runCli(unwritable, out, e2), 1);
}

TEST(cli_parses_events_and_no_joints_flags) {
  CliOptions o;
  std::string err;
  CHECK(parse({"scene.txt", "--events", "--no-joints"}, o, err));
  CHECK(o.events && o.hideJoints);
  CliOptions d;
  CHECK(parse({"scene.txt"}, d, err));
  CHECK(!d.events && !d.hideJoints);
}

TEST(cli_events_lists_sensor_overlaps_by_name) {
  CliOptions o;
  std::string err;
  std::string scene = scenesDir() + "/gate.txt";
  CHECK(parse({scene.c_str(), "--steps", "120", "--events"}, o, err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  const std::string text = out.str();
  CHECK(text.find("step 56: silver0 entered counter") != std::string::npos);
  CHECK(text.find("step 65: silver2 left counter") != std::string::npos);
}

TEST(cli_stats_reports_sleepers_joints_and_sensor_events) {
  CliOptions o;
  std::string err;
  std::string scene = scenesDir() + "/pile.txt";
  CHECK(parse({scene.c_str(), "--steps", "500", "--stats"}, o, err));
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  CHECK(out.str().find("sleeping 17 of 17 dynamic bodies, 0 joints") != std::string::npos);

  CliOptions j;
  std::string rope = scenesDir() + "/rope.txt";
  CHECK(parse({rope.c_str(), "--steps", "60", "--stats"}, j, err));
  std::ostringstream out2, errs2;
  CHECK_EQ(runCli(j, out2, errs2), 0);
  CHECK(out2.str().find("13 joints (worst error") != std::string::npos);
}

TEST(cli_no_joints_leaves_joint_markers_out_of_frames) {
  std::string dir = tempDir("nojoints");
  std::string scene = scenesDir() + "/pendulums.txt";
  for (bool hide : {false, true}) {
    std::string frames = dir + (hide ? "/hidden" : "/shown");
    CliOptions o;
    std::string err;
    CHECK(hide ? parse({scene.c_str(), "--steps", "1", "--out", frames.c_str(), "--no-joints"}, o, err)
               : parse({scene.c_str(), "--steps", "1", "--out", frames.c_str()}, o, err));
    std::ostringstream out, errs;
    CHECK_EQ(runCli(o, out, errs), 0);
    std::ifstream f(frames + "/frame_00001.svg");
    std::string svg((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    CHECK((svg.find("r=\"4\"") != std::string::npos) == !hide);
  }
}


TEST(cli_draws_motion_streaks_and_reports_sweep_statistics) {
  std::string dir = tempDir("motion");
  CliOptions o;
  std::string err;
  std::string scene = scenesDir() + "/bullet.txt";
  std::string frames = dir + "/frames";
  CHECK(parse({scene.c_str(), "--steps", "6", "--every", "6", "--out", frames.c_str(), "--motion", "--stats"}, o, err));
  CHECK(o.motion);
  std::ostringstream out, errs;
  CHECK_EQ(runCli(o, out, errs), 0);
  const std::string text = out.str();
  CHECK(text.find("solver ") != std::string::npos);
  CHECK(text.find("swept body-steps") != std::string::npos);
  CHECK(text.find("stopped short") != std::string::npos);
  std::ifstream f(frames + "/frame_00001.svg");
  std::stringstream svg;
  svg << f.rdbuf();
  CHECK(svg.str().find("#fbbf24") != std::string::npos);
  CHECK(svg.str().find("#f97316") != std::string::npos);
}

TEST(cli_substeps_and_no_sweep_override_the_scene) {
  CliOptions o;
  std::string err;
  CHECK(parse({"scene.txt", "--substeps", "4", "--no-sweep"}, o, err));
  CHECK_EQ(o.substeps, 4);
  CHECK(o.noSweep);
  CliOptions bad;
  CHECK(!parse({"scene.txt", "--substeps", "0"}, bad, err));
  CHECK(err.find("--substeps expects") != std::string::npos);
  CHECK(!parse({"scene.txt", "--substeps", "65"}, bad, err));
  CHECK(!parse({"scene.txt", "--substeps"}, bad, err));

  // End to end: shooting through the wall with sweeping off passes through it.
  std::string scene = scenesDir() + "/bullet.txt";
  auto fastShotX = [&](bool noSweep) {
    CliOptions run;
    std::vector<const char*> args{scene.c_str(), "--steps", "30", "--csv", nullptr};
    std::string csv = tempDir("override") + "/trace.csv";
    args[4] = csv.c_str();
    if (noSweep) args.push_back("--no-sweep");
    std::string e;
    std::vector<const char*> argv{"orbit"};
    argv.insert(argv.end(), args.begin(), args.end());
    CHECK(parseArgs(static_cast<int>(argv.size()), argv.data(), run, e));
    std::ostringstream out, errs;
    CHECK_EQ(runCli(run, out, errs), 0);
    std::ifstream f(csv);
    std::string line, last;
    while (std::getline(f, line)) {
      if (line.find("fast") != std::string::npos) last = line;
    }
    return last;
  };
  CHECK(!fastShotX(false).empty());
  CHECK(fastShotX(false) != fastShotX(true));
}
