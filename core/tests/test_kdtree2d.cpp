#include <algorithm>
#include <random>

#include "mfslam/kdtree2d.hpp"
#include "test_util.hpp"

using namespace mfslam;

namespace {

std::vector<Neighbor> bruteKnn(const PointCloud2& pts, const Point2& q, std::size_t k, double max_dist) {
  std::vector<Neighbor> all;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const double d2 = (pts[i] - q).squaredNorm();
    if (d2 <= max_dist * max_dist) all.push_back({i, d2});
  }
  std::sort(all.begin(), all.end(), [](const Neighbor& a, const Neighbor& b) { return a.sq_dist < b.sq_dist; });
  if (all.size() > k) all.resize(k);
  return all;
}

void testRandomAgainstBruteForce() {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  for (std::size_t leaf : {1u, 4u, 16u}) {
    PointCloud2 pts(2000);
    for (auto& p : pts) p = Point2(u(rng), u(rng));
    const KdTree2D tree(pts, leaf);
    CHECK(tree.size() == pts.size());
    for (int t = 0; t < 300; ++t) {
      const Point2 q(u(rng) * 1.2, u(rng) * 1.2);
      // nearest
      Neighbor nn;
      CHECK(tree.nearest(q, nn));
      const auto bf1 = bruteKnn(pts, q, 1, 1e9);
      CHECK_NEAR(nn.sq_dist, bf1[0].sq_dist, 1e-12);
      // knn
      const auto k = tree.knn(q, 7);
      const auto bfk = bruteKnn(pts, q, 7, 1e9);
      CHECK(k.size() == 7);
      for (std::size_t i = 0; i < std::min(k.size(), bfk.size()); ++i) CHECK_NEAR(k[i].sq_dist, bfk[i].sq_dist, 1e-12);
      // radius
      const auto r = tree.radius(q, 1.0);
      const auto bfr = bruteKnn(pts, q, pts.size(), 1.0);
      CHECK(r.size() == bfr.size());
      // max distance gating
      Neighbor g;
      const bool found = tree.nearest(q, g, 0.05);
      CHECK(found == (bf1[0].sq_dist <= 0.05 * 0.05));
    }
  }
}

void testDegenerate() {
  KdTree2D empty;
  Neighbor n;
  CHECK(!empty.nearest(Point2(0, 0), n));
  CHECK(empty.knn(Point2(0, 0), 3).empty());

  // Many duplicate points must not recurse forever.
  PointCloud2 dup(500, Point2(1.0, 1.0));
  dup.emplace_back(2.0, 2.0);
  const KdTree2D t(dup, 2);
  CHECK(t.nearest(Point2(2.1, 2.1), n));
  CHECK(n.index == 500);
  CHECK(t.knn(Point2(0, 0), 10).size() == 10);
  CHECK(t.radius(Point2(1, 1), 0.0).size() == 500);

  // Collinear points (zero spread on one axis).
  PointCloud2 line;
  for (int i = 0; i < 100; ++i) line.emplace_back(i * 0.1, 0.0);
  const KdTree2D tl(line);
  CHECK(tl.nearest(Point2(5.04, 3.0), n));
  CHECK(n.index == 50);

  // k larger than size.
  CHECK(tl.knn(Point2(0, 0), 1000).size() == 100);
}

}  // namespace

int main() {
  testRandomAgainstBruteForce();
  testDegenerate();
  TEST_MAIN_END();
}
