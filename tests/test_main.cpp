#include <cstring>

#include "test.h"

int main(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int ran = 0;
  for (const auto& c : orbit_test::registry()) {
    if (filter && !std::strstr(c.name, filter)) continue;
    int before = orbit_test::failures();
    try {
      c.fn();
    } catch (const std::exception& e) {
      orbit_test::fail(c.name, 0, std::string("unexpected exception: ") + e.what());
    }
    ++ran;
    if (orbit_test::failures() != before) std::cerr << "FAILED " << c.name << "\n";
  }
  std::cout << ran << " tests, " << orbit_test::failures() << " failures\n";
  return orbit_test::failures() == 0 ? 0 : 1;
}
