// Loads a scene file, runs it and prints a checksum: the quickest way to try a scene from code.
//   ./build/example_load_scene scenes/pyramid.txt 300
#include <cstdio>
#include <cstdlib>

#include "orbit.h"

using namespace orbit;

int main(int argc, char** argv) {
  const char* path = argc > 1 ? argv[1] : ORBIT_SCENES_DIR "/pyramid.txt";
  const int steps = argc > 2 ? std::atoi(argv[2]) : 300;
  try {
    Scene scene = loadSceneFile(path);
    for (int i = 0; i < steps; ++i) scene.world.step();
    std::printf("%s: %zu bodies, %d asleep, energy %.3f, checksum %016llx\n", path, scene.world.bodies().size(),
                scene.world.sleepingCount(), scene.world.totalEnergy(), static_cast<unsigned long long>(scene.world.checksum()));
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  return 0;
}
