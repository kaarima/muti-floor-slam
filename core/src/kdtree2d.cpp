#include "mfslam/kdtree2d.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace mfslam {

namespace {
// Bounded max-heap of the k best candidates so far.
class KnnCollector {
 public:
  KnnCollector(std::size_t k, double max_sq) : k_(k), max_sq_(max_sq) {}
  double bound() const { return heap_.size() < k_ ? max_sq_ : heap_.front().sq_dist; }
  void add(std::size_t idx, double d2) {
    if (d2 > bound() || k_ == 0) return;
    if (heap_.size() == k_) {
      std::pop_heap(heap_.begin(), heap_.end(), cmp);
      heap_.pop_back();
    }
    heap_.push_back({idx, d2});
    std::push_heap(heap_.begin(), heap_.end(), cmp);
  }
  std::vector<Neighbor> sorted() {
    std::sort_heap(heap_.begin(), heap_.end(), cmp);
    return std::move(heap_);
  }

 private:
  static bool cmp(const Neighbor& a, const Neighbor& b) { return a.sq_dist < b.sq_dist; }
  std::size_t k_;
  double max_sq_;
  std::vector<Neighbor> heap_;
};

class RadiusCollector {
 public:
  explicit RadiusCollector(double sq) : sq_(sq) {}
  double bound() const { return sq_; }
  void add(std::size_t idx, double d2) {
    if (d2 <= sq_) out.push_back({idx, d2});
  }
  std::vector<Neighbor> out;

 private:
  double sq_;
};
}  // namespace

KdTree2D::KdTree2D(const PointCloud2& points, std::size_t leaf_size) { build(points, leaf_size); }

void KdTree2D::build(const PointCloud2& points, std::size_t leaf_size) {
  points_ = points;
  leaf_size_ = std::max<std::size_t>(1, leaf_size);
  perm_.resize(points_.size());
  std::iota(perm_.begin(), perm_.end(), 0);
  nodes_.clear();
  if (!points_.empty()) {
    nodes_.reserve(2 * points_.size() / leaf_size_ + 1);
    buildRec(0, points_.size());
  }
}

int KdTree2D::buildRec(std::size_t begin, std::size_t end) {
  const int id = static_cast<int>(nodes_.size());
  nodes_.emplace_back();
  nodes_[id].begin = begin;
  nodes_[id].end = end;
  if (end - begin <= leaf_size_) return id;

  // Split on the axis with the largest extent.
  Eigen::Vector2d lo = points_[perm_[begin]], hi = lo;
  for (std::size_t i = begin + 1; i < end; ++i) {
    lo = lo.cwiseMin(points_[perm_[i]]);
    hi = hi.cwiseMax(points_[perm_[i]]);
  }
  const int axis = (hi.x() - lo.x()) >= (hi.y() - lo.y()) ? 0 : 1;
  if (hi[axis] - lo[axis] <= 0.0) return id;  // all points identical: keep as leaf

  const std::size_t mid = begin + (end - begin) / 2;
  std::nth_element(perm_.begin() + begin, perm_.begin() + mid, perm_.begin() + end,
                   [&](std::size_t a, std::size_t b) { return points_[a][axis] < points_[b][axis]; });
  const double split = points_[perm_[mid]][axis];

  const int l = buildRec(begin, mid);
  const int r = buildRec(mid, end);
  Node& n = nodes_[id];  // re-fetch: vector may have reallocated
  n.axis = axis;
  n.split = split;
  n.left = l;
  n.right = r;
  return id;
}

template <typename Visitor>
void KdTree2D::search(int node, const Point2& q, Visitor& v) const {
  const Node& n = nodes_[node];
  if (n.axis < 0) {
    for (std::size_t i = n.begin; i < n.end; ++i) {
      const std::size_t idx = perm_[i];
      v.add(idx, (points_[idx] - q).squaredNorm());
    }
    return;
  }
  // Left subtree holds coordinates <= split, right holds >= split.
  const double diff = q[n.axis] - n.split;
  const int first = diff < 0 ? n.left : n.right;
  const int second = diff < 0 ? n.right : n.left;
  search(first, q, v);
  if (diff * diff <= v.bound()) search(second, q, v);
}

bool KdTree2D::nearest(const Point2& q, Neighbor& out, double max_dist) const {
  const auto res = knn(q, 1, max_dist);
  if (res.empty()) return false;
  out = res.front();
  return true;
}

std::vector<Neighbor> KdTree2D::knn(const Point2& q, std::size_t k, double max_dist) const {
  if (nodes_.empty() || k == 0) return {};
  const double max_sq = std::isinf(max_dist) ? max_dist : max_dist * max_dist;
  KnnCollector c(k, max_sq);
  search(0, q, c);
  return c.sorted();
}

std::vector<Neighbor> KdTree2D::radius(const Point2& q, double radius) const {
  if (nodes_.empty() || radius < 0) return {};
  RadiusCollector c(radius * radius);
  search(0, q, c);
  std::sort(c.out.begin(), c.out.end(),
            [](const Neighbor& a, const Neighbor& b) { return a.sq_dist < b.sq_dist; });
  return std::move(c.out);
}

}  // namespace mfslam
