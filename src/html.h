#pragma once

#include <string>
#include <vector>

namespace orbit {

// Self-contained HTML page that plays a list of SVG frames with play/pause
// and a scrubber. No external resources are referenced.
std::string renderHtmlPlayer(const std::vector<std::string>& svgFrames, double framesPerSecond, const std::string& title);

}  // namespace orbit
