#include <cstdlib>
#include <iostream>
#include "mfslam/version.hpp"

int main() {
  if (mfslam::version().empty()) {
    std::cerr << "version() returned empty string\n";
    return EXIT_FAILURE;
  }
  std::cout << "mfslam " << mfslam::version() << "\n";
  return EXIT_SUCCESS;
}
