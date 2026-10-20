#include "html.h"
#include "test.h"

using namespace orbit;

namespace {

int countOf(const std::string& text, const std::string& needle) {
  int n = 0;
  for (std::size_t pos = text.find(needle); pos != std::string::npos; pos = text.find(needle, pos + 1)) ++n;
  return n;
}

}  // namespace

TEST(html_player_embeds_every_frame) {
  std::string html = renderHtmlPlayer({"<svg>a</svg>", "<svg>b</svg>", "<svg>c</svg>"}, 30.0, "Demo");
  CHECK(html.rfind("<!doctype html>", 0) == 0);
  CHECK(html.find("<title>Demo</title>") != std::string::npos);
  CHECK(html.find("max=\"2\"") != std::string::npos);
  CHECK(html.find("`<svg>a<\\/svg>`") != std::string::npos);
  CHECK(html.find("`<svg>c<\\/svg>`") != std::string::npos);
  CHECK(html.find("const fps = 30;") != std::string::npos);
  CHECK(html.find("http") == std::string::npos);  // nothing external
}

TEST(html_player_escapes_hostile_frame_text) {
  std::string html = renderHtmlPlayer({"x`y${z}\\w</script>"}, 10.0, "<b>t&</b>");
  CHECK(html.find("x\\`y\\${z}\\\\w<\\/script>") != std::string::npos);
  CHECK(html.find("&lt;b&gt;t&amp;&lt;/b&gt;") != std::string::npos);
  CHECK_EQ(countOf(html, "</script>"), 1);  // only the real closing tag
}

TEST(html_player_handles_no_frames) {
  std::string html = renderHtmlPlayer({}, 10.0, "");
  CHECK(html.find("<title>Orbit</title>") != std::string::npos);
  CHECK(html.find("max=\"0\"") != std::string::npos);
}
