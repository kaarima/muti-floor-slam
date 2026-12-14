// Optimises the standard 2D pose-graph benchmarks and compares the final chi2
// with reference values. The datasets are not in the repository: run
// scripts/fetch_datasets.sh first. Missing files make the test skip (exit 77).
//
// Reference values: our Gauss-Newton optimum from the file's initial guess
// (vertices if present, else odometry chaining). They were cross-checked with
// an independent residual and solver (scipy least_squares) on intel and CSAIL,
// which reached 45.006 and 40.95 (no lower) from the same start.

#include <chrono>
#include <fstream>
#include <iostream>
#include <string>

#include "mfslam/optimizer2d.hpp"
#include "mfslam/pose_graph2d.hpp"
#include "test_util.hpp"

#ifndef MFSLAM_DATA_DIR
#define MFSLAM_DATA_DIR "data"
#endif

using namespace mfslam;

namespace {

struct Dataset {
  const char* name;
  std::size_t nodes, edges;
  double reference_chi2;
  int lm_iterations;  // LM needs more iterations from poor initial guesses
};

}  // namespace

int main() {
  const Dataset sets[] = {
      {"intel", 1728, 2512, 45.0047, 50},          {"MIT", 808, 827, 770.664, 300},
      {"CSAIL", 1045, 1172, 40.5551, 50},          {"manhattan", 3500, 5453, 3549.04, 50},
      {"city10000", 10000, 20687, 511.985, 50},    {"ais2klinik", 15115, 16727, 172.816, 100},
  };
  int found = 0;
  for (const auto& d : sets) {
    const std::string path = std::string(MFSLAM_DATA_DIR) + "/" + d.name + ".g2o";
    if (!std::ifstream(path)) {
      std::cout << d.name << ": not found at " << path << ", skipped\n";
      continue;
    }
    ++found;
    PoseGraph2D initial;
    std::string err;
    CHECK(initial.loadG2o(path, &err));
    CHECK(initial.numNodes() == d.nodes);
    CHECK(initial.numEdges() == d.edges);

    for (OptimizerMethod m : {OptimizerMethod::GaussNewton, OptimizerMethod::LevenbergMarquardt}) {
      PoseGraph2D g = initial;
      OptimizerParams p;
      p.method = m;
      p.max_iterations = m == OptimizerMethod::GaussNewton ? 50 : d.lm_iterations;
      const auto t0 = std::chrono::steady_clock::now();
      const OptimizerResult r = optimize(g, p);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      std::cout << d.name << " " << (m == OptimizerMethod::GaussNewton ? "GN" : "LM") << ": chi2 " << r.initial_chi2
                << " -> " << r.final_chi2 << " in " << r.iterations << " it, " << ms << " ms\n";
      CHECK(r.success);
      CHECK(r.final_chi2 <= d.reference_chi2 * 1.001);
      CHECK(r.final_chi2 >= d.reference_chi2 * 0.999);
    }
  }
  if (found == 0) {
    std::cout << "no datasets found; run scripts/fetch_datasets.sh\n";
    return 77;
  }
  TEST_MAIN_END();
}
