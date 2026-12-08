#pragma once

// A minimal test framework for the host tests (no dependencies).
//
//   TEST(name) { CHECK(x); CHECK_NEAR(a, b, tol); CHECK_LT(a, b); ... }
//
// A failed CHECK reports and carries on; a failed REQUIRE ends the test.
// Run the binary with a substring to run only matching tests.

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace fbtest {

struct Case {
    const char* name;
    void (*fn)();
};

std::vector<Case>& registry();

struct Registrar {
    Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

struct RequireFailed {};

void fail(const char* file, int line, const std::string& message);
std::string format(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
/// Print a note under the running test (shown with -v, or when it fails).
void note(const std::string& message);

}  // namespace fbtest

#define FBTEST_CAT2(a, b) a##b
#define FBTEST_CAT(a, b) FBTEST_CAT2(a, b)

#define TEST(name)                                                                        \
    static void name();                                                                   \
    static ::fbtest::Registrar FBTEST_CAT(fbtestRegistrar_, name)(#name, &name);          \
    static void name()

#define CHECK(cond)                                                                       \
    do {                                                                                  \
        if (!(cond)) ::fbtest::fail(__FILE__, __LINE__, "CHECK(" #cond ")");             \
    } while (0)

#define REQUIRE(cond)                                                                     \
    do {                                                                                  \
        if (!(cond)) {                                                                    \
            ::fbtest::fail(__FILE__, __LINE__, "REQUIRE(" #cond ")");                     \
            throw ::fbtest::RequireFailed{};                                              \
        }                                                                                 \
    } while (0)

#define FBTEST_CMP(a, b, op)                                                              \
    do {                                                                                  \
        const double fbA = static_cast<double>(a);                                        \
        const double fbB = static_cast<double>(b);                                        \
        if (!(fbA op fbB))                                                                \
            ::fbtest::fail(__FILE__, __LINE__,                                            \
                           ::fbtest::format("%s " #op " %s: %g vs %g", #a, #b, fbA, fbB)); \
    } while (0)

#define CHECK_EQ(a, b) FBTEST_CMP(a, b, ==)
#define CHECK_NE(a, b) FBTEST_CMP(a, b, !=)
#define CHECK_LT(a, b) FBTEST_CMP(a, b, <)
#define CHECK_LE(a, b) FBTEST_CMP(a, b, <=)
#define CHECK_GT(a, b) FBTEST_CMP(a, b, >)
#define CHECK_GE(a, b) FBTEST_CMP(a, b, >=)

#define CHECK_NEAR(a, b, tol)                                                             \
    do {                                                                                  \
        const double fbA = static_cast<double>(a);                                        \
        const double fbB = static_cast<double>(b);                                        \
        const double fbT = static_cast<double>(tol);                                      \
        if (!(std::fabs(fbA - fbB) <= fbT))                                               \
            ::fbtest::fail(__FILE__, __LINE__,                                            \
                           ::fbtest::format("%s ~= %s (+-%g): %g vs %g", #a, #b, fbT, fbA, fbB)); \
    } while (0)
