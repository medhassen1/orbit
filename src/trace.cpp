#include "trace.h"

#include <cstdio>

namespace orbit {

CsvTrace::CsvTrace(std::ostream& out) : out_(out) { out_ << "step,time,id,name,x,y,angle,vx,vy,omega,awake\n"; }

void CsvTrace::sample(const World& world) {
  char buf[256];
  for (const Body& b : world.bodies()) {
    std::snprintf(buf, sizeof buf, "%ld,%.6f,%d,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\n", world.stepCount(), world.time(), b.id,
                  b.name.c_str(), b.position.x, b.position.y, b.angle, b.velocity.x, b.velocity.y, b.angularVelocity, b.awake ? 1 : 0);
    out_ << buf;
  }
}

}  // namespace orbit
