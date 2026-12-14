#pragma once
// Static 2D k-d tree for nearest-neighbour queries (Bentley 1975;
// Friedman, Bentley, Finkel 1977). Built once over a point cloud, split on the
// axis of largest spread at the median, stored as an implicit array of nodes.

#include <cstddef>
#include <limits>
#include <vector>

#include "mfslam/scan.hpp"

namespace mfslam {

struct Neighbor {
  std::size_t index = 0;  ///< index into the cloud the tree was built from
  double sq_dist = std::numeric_limits<double>::infinity();
};

class KdTree2D {
 public:
  KdTree2D() = default;
  /// Copies the points; indices returned by queries refer to this cloud.
  explicit KdTree2D(const PointCloud2& points, std::size_t leaf_size = 8);

  void build(const PointCloud2& points, std::size_t leaf_size = 8);

  std::size_t size() const { return points_.size(); }
  bool empty() const { return points_.empty(); }
  const PointCloud2& points() const { return points_; }

  /// Nearest neighbour within max_dist (Euclidean). Returns false if none.
  bool nearest(const Point2& q, Neighbor& out,
               double max_dist = std::numeric_limits<double>::infinity()) const;

  /// Up to k nearest neighbours within max_dist, sorted by distance.
  std::vector<Neighbor> knn(const Point2& q, std::size_t k,
                            double max_dist = std::numeric_limits<double>::infinity()) const;

  /// All points within radius, sorted by distance.
  std::vector<Neighbor> radius(const Point2& q, double radius) const;

 private:
  struct Node {
    // Leaf: [begin, end) into perm_. Inner: split axis/value and children.
    std::size_t begin = 0, end = 0;
    int axis = -1;  // -1 for a leaf
    double split = 0.0;
    int left = -1, right = -1;
  };

  int buildRec(std::size_t begin, std::size_t end);

  template <typename Visitor>
  void search(int node, const Point2& q, Visitor& v) const;

  PointCloud2 points_;
  std::vector<std::size_t> perm_;
  std::vector<Node> nodes_;
  std::size_t leaf_size_ = 8;
};

}  // namespace mfslam
