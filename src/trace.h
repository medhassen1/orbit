#pragma once

#include <ostream>

#include "world.h"

namespace orbit {

// Writes a CSV row per body per sample: step,time,id,name,x,y,angle,vx,vy,omega.
class CsvTrace {
 public:
  explicit CsvTrace(std::ostream& out);
  void sample(const World& world);

 private:
  std::ostream& out_;
};

}  // namespace orbit
