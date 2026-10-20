#include "html.h"

#include <sstream>

namespace orbit {

namespace {

// SVG text goes inside a JS template literal, so escape the characters that
// would end it or start an interpolation; "</" is split to keep </script> safe.
std::string jsEscape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + s.size() / 16);
  for (std::size_t i = 0; i < s.size(); ++i) {
    char c = s[i];
    if (c == '\\' || c == '`') {
      out += '\\';
      out += c;
    } else if (c == '$' && i + 1 < s.size() && s[i + 1] == '{') {
      out += "\\$";
    } else if (c == '<' && i + 1 < s.size() && s[i + 1] == '/') {
      out += "<\\/";
      ++i;  // the '/' is already written
    } else {
      out += c;
    }
  }
  return out;
}

std::string htmlEscape(const std::string& s) {
  std::string out;
  for (char c : s) {
    if (c == '&') out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else out += c;
  }
  return out;
}

}  // namespace

std::string renderHtmlPlayer(const std::vector<std::string>& svgFrames, double framesPerSecond, const std::string& title) {
  std::ostringstream out;
  out << "<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\"><title>" << htmlEscape(title.empty() ? "Orbit" : title)
      << "</title>\n<style>body{margin:0;background:#020617;color:#e2e8f0;font:14px monospace;display:flex;flex-direction:column;"
         "align-items:center;gap:8px;padding:12px}#stage svg{max-width:100%;height:auto}"
         "#bar{display:flex;gap:10px;align-items:center;width:min(800px,100%)}#bar input{flex:1}</style></head>\n<body>\n"
         "<div id=\"stage\"></div>\n<div id=\"bar\"><button id=\"play\">Pause</button><input id=\"seek\" type=\"range\" min=\"0\" "
         "max=\""
      << (svgFrames.empty() ? 0 : svgFrames.size() - 1) << "\" value=\"0\"><span id=\"count\"></span></div>\n<script>\nconst frames = [\n";
  for (const std::string& f : svgFrames) out << '`' << jsEscape(f) << "`,\n";
  out << "];\nconst fps = " << framesPerSecond << ";\n"
      << "const stage = document.getElementById('stage'), seek = document.getElementById('seek');\n"
         "const count = document.getElementById('count'), play = document.getElementById('play');\n"
         "let index = 0, playing = true, timer = null;\n"
         "function show(i){ index = i; stage.innerHTML = frames[i] || ''; seek.value = i; count.textContent = (i + 1) + ' / ' + frames.length; }\n"
         "function tick(){ if(!playing) return; show((index + 1) % frames.length); }\n"
         "play.onclick = () => { playing = !playing; play.textContent = playing ? 'Pause' : 'Play'; };\n"
         "seek.oninput = () => show(Number(seek.value));\n"
         "if (frames.length) { show(0); timer = setInterval(tick, 1000 / fps); }\n"
         "</script>\n</body></html>\n";
  return out.str();
}

}  // namespace orbit
