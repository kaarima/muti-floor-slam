// Optimises a 2D g2o pose graph and writes the result.
//
//   mfslam_optimize_g2o input.g2o [output.g2o] [--gn] [--huber W | --cauchy W]
//                       [--all-edges] [--iterations N] [--verbose]
//
// Prints the initial and final chi2, iterations and wall time.

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>

#include "mfslam/optimizer2d.hpp"
#include "mfslam/pose_graph2d.hpp"

int main(int argc, char** argv) {
  using namespace mfslam;
  if (argc < 2) {
    std::cerr << "usage: " << argv[0]
              << " input.g2o [output.g2o] [--gn] [--huber W | --cauchy W] [--all-edges] [--iterations N] "
                 "[--verbose]\n";
    return 2;
  }
  std::string in = argv[1], out;
  OptimizerParams p;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> double {
      if (i + 1 >= argc) {
        std::cerr << a << " needs a value\n";
        std::exit(2);
      }
      return std::atof(argv[++i]);
    };
    if (a == "--gn") {
      p.method = OptimizerMethod::GaussNewton;
    } else if (a == "--huber") {
      p.kernel = RobustKernel::Huber;
      p.kernel_width = next();
    } else if (a == "--cauchy") {
      p.kernel = RobustKernel::Cauchy;
      p.kernel_width = next();
    } else if (a == "--all-edges") {
      p.kernel_on_loops_only = false;
    } else if (a == "--iterations") {
      p.max_iterations = static_cast<int>(next());
    } else if (a == "--verbose") {
      p.verbose = true;
    } else if (!a.empty() && a[0] != '-' && out.empty()) {
      out = a;
    } else {
      std::cerr << "unknown argument " << a << "\n";
      return 2;
    }
  }

  PoseGraph2D g;
  std::string err;
  if (!g.loadG2o(in, &err)) {
    std::cerr << "failed to load " << in << ": " << err << "\n";
    return 1;
  }
  std::cout << in << ": " << g.numNodes() << " nodes, " << g.numEdges() << " edges\n";
  const auto t0 = std::chrono::steady_clock::now();
  const OptimizerResult r = optimize(g, p);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::cout << (p.method == OptimizerMethod::GaussNewton ? "GN" : "LM") << ": chi2 " << r.initial_chi2 << " -> "
            << r.final_chi2 << " in " << r.iterations << " iterations, " << ms << " ms (" << r.message << ")\n";
  if (!r.success) return 1;
  if (!out.empty() && !g.saveG2o(out)) {
    std::cerr << "failed to write " << out << "\n";
    return 1;
  }
  return 0;
}
