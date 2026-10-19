// A very small unit test harness: TEST(name) registers a case, CHECK macros
// record failures without aborting the case.
#pragma once

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace orbit_test {

struct Case {
  const char* name;
  std::function<void()> fn;
};

inline std::vector<Case>& registry() {
  static std::vector<Case> cases;
  return cases;
}

inline int& failures() {
  static int n = 0;
  return n;
}

struct Registrar {
  Registrar(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

inline void fail(const char* file, int line, const std::string& msg) {
  ++failures();
  std::cerr << "  FAIL " << file << ":" << line << ": " << msg << "\n";
}

}  // namespace orbit_test

#define TEST(name)                                                  \
  static void test_##name();                                        \
  static orbit_test::Registrar registrar_##name(#name, test_##name); \
  static void test_##name()

#define CHECK(cond)                                                      \
  do {                                                                   \
    if (!(cond)) orbit_test::fail(__FILE__, __LINE__, "CHECK(" #cond ")"); \
  } while (0)

#define CHECK_EQ(a, b)                                                                  \
  do {                                                                                  \
    auto va_ = (a);                                                                     \
    auto vb_ = (b);                                                                     \
    if (!(va_ == vb_)) {                                                                \
      orbit_test::fail(__FILE__, __LINE__,                                              \
                       std::string("CHECK_EQ(" #a ", " #b ") got ") + std::to_string(va_) + \
                           " vs " + std::to_string(vb_));                               \
    }                                                                                   \
  } while (0)

#define CHECK_NEAR(a, b, eps)                                                              \
  do {                                                                                     \
    double va_ = (a);                                                                      \
    double vb_ = (b);                                                                      \
    if (!(std::fabs(va_ - vb_) <= (eps))) {                                                \
      orbit_test::fail(__FILE__, __LINE__,                                                 \
                       std::string("CHECK_NEAR(" #a ", " #b ") got ") + std::to_string(va_) + \
                           " vs " + std::to_string(vb_));                                  \
    }                                                                                      \
  } while (0)

#define CHECK_THROWS(expr)                                                       \
  do {                                                                           \
    bool threw_ = false;                                                         \
    try {                                                                        \
      (void)(expr);                                                              \
    } catch (...) {                                                              \
      threw_ = true;                                                             \
    }                                                                            \
    if (!threw_) orbit_test::fail(__FILE__, __LINE__, "expected throw: " #expr); \
  } while (0)
