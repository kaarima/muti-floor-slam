#pragma once
// Minimal assertion helpers for CTest executables (no external framework).

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace mfslam_test {
inline int& failures() {
  static int n = 0;
  return n;
}
}  // namespace mfslam_test

#define CHECK(cond)                                                                  \
  do {                                                                               \
    if (!(cond)) {                                                                   \
      std::cerr << __FILE__ << ":" << __LINE__ << ": CHECK failed: " #cond << "\n"; \
      ++mfslam_test::failures();                                                     \
    }                                                                                \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                          \
  do {                                                                                 \
    const double va_ = (a), vb_ = (b);                                                 \
    if (!(std::abs(va_ - vb_) <= (tol))) {                                             \
      std::cerr << __FILE__ << ":" << __LINE__ << ": CHECK_NEAR failed: " #a " = " << va_ \
                << ", " #b " = " << vb_ << ", tol = " << (tol) << "\n";               \
      ++mfslam_test::failures();                                                       \
    }                                                                                  \
  } while (0)

#define TEST_MAIN_END()                                                     \
  do {                                                                      \
    if (mfslam_test::failures() > 0) {                                      \
      std::cerr << mfslam_test::failures() << " check(s) failed\n";         \
      return EXIT_FAILURE;                                                  \
    }                                                                       \
    std::cout << "all checks passed\n";                                     \
    return EXIT_SUCCESS;                                                    \
  } while (0)
