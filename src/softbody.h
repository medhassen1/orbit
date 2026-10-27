#pragma once

#include <vector>

#include "world.h"

namespace orbit {

// Soft bodies are made of ordinary circle bodies (particles) joined by distance
// joints, so they collide, rest, sleep and render like everything else. The builders
// here create the particles and joints in a world and report their ids.
//
// Particles of one soft body never collide with each other (they share a negative
// collision group); they collide normally with everything else.

struct SoftBody {
  std::vector<int> particles;
  std::vector<int> joints;
  int pressureBody = -1;  // blobs only: the id for World::pressureBodies()
};

// An inflated ring of springs, like a jelly or a balloon.
struct BlobDef {
  Vec2 center{0, 0};
  double radius = 1.0;           // radius of the ring of particle centres
  int segments = 16;             // particles around the ring (at least 6)
  double particleRadius = 0.0;   // 0 picks 0.45 x the spacing, so neighbours nearly touch
  double density = 1.0;          // of each particle disc
  double friction = 0.5;
  double restitution = 0.0;
  double frequency = 5.0;        // spring frequency in Hz; 0 makes the springs rigid
  double damping = 0.3;          // spring damping ratio
  double inflation = 2.0;        // pressure as a multiple of (weight per unit of circumference); 0 leaves it limp
  bool braces = true;            // springs across the ring keep it from folding
  int group = 0;                 // collision group shared by the particles; 0 picks a fresh negative one
  const char* name = "";
};

// A line of particles joined end to end.
struct RopeDef {
  Vec2 from{0, 0};
  Vec2 to{4, 0};
  int segments = 10;
  double particleRadius = 0.08;
  double density = 1.0;
  double friction = 0.4;
  double frequency = 0.0;      // 0: rigid links
  double damping = 0.5;
  bool pinFrom = false;        // the first particle is static
  bool pinTo = false;
  int group = 0;
  const char* name = "";
};

// A sheet of particles joined by structural springs (and shear and bend springs).
struct ClothDef {
  Vec2 origin{0, 0};           // top-left particle
  double width = 3.0;
  double height = 2.0;
  int columns = 12;            // particles across (at least 2)
  int rows = 8;                // particles down (at least 2)
  double particleRadius = 0.0; // 0 picks 0.4 x the larger spacing
  double density = 1.0;
  double friction = 0.4;
  double frequency = 12.0;
  double damping = 0.4;
  bool shear = true;           // diagonal springs resist skewing
  bool bend = true;            // skip-one springs resist folding
  bool pinTop = true;          // top row static
  bool pinTopCorners = false;  // only the two top corners static (overrides pinTop)
  int group = 0;
  const char* name = "";
};

// Throw std::invalid_argument for degenerate definitions.
SoftBody makeBlob(World& world, const BlobDef& def);
SoftBody makeRope(World& world, const RopeDef& def);
SoftBody makeCloth(World& world, const ClothDef& def);

// Area enclosed by a blob's ring right now (0 for a soft body without a pressure ring).
double blobArea(const World& world, const SoftBody& blob);

}  // namespace orbit
