# M1 – Core foundations: design notes

## Conventions
- `SE2` stores `(x, y, theta)` with `theta` always wrapped to (-pi, pi].
  A pose maps body-frame points to the parent frame: `p_parent = T * p_body`.
  Composition is `T_ac = T_ab * T_bc`; `a.between(b) = a^-1 * b`.
- Tangent vectors are ordered `(vx, vy, omega)`. `exp`/`log` use the closed
  forms with the `V(omega)` matrix (Sola et al. 2018) and Taylor expansions
  below |omega| = 1e-6.
- Point clouds are `std::vector<Eigen::Vector2d>` (`PointCloud2`). C++17
  aligned `new` makes this safe without `aligned_allocator`.

## Scan conversion and voxel filter
- A beam is valid if finite and inside `[range_min, range_max]`; anything else
  is dropped (simulator uses +inf for "no echo", like real drivers).
- The voxel filter keeps the centroid of each cell (not the first point),
  which reduces range noise; cells are keyed with `floor`, so cells don't merge
  across zero. Output order is first-appearance order (deterministic).

## k-d tree
- Static tree, built once per target cloud, median split on the axis of
  largest spread, leaves of up to 8 points. Degenerate cases (duplicates,
  zero spread) become leaves instead of recursing forever.
- Queries: nearest, kNN (bounded max-heap), radius. Correctness is tested
  against brute force on random clouds.

## ICP
- `Icp2D::align(source, guess)` returns `T` with `target ≈ T * source`.
- Point-to-point: closed-form weighted 2D alignment from the cross-covariance
  (`theta = atan2(C01 - C10, C00 + C11)`), equivalent to the SVD solution in 2D.
- Point-to-line: target normals from PCA over k = 5 neighbours (rejected if the
  patch is not line-like: `lambda_min > 0.3 lambda_max`). Each iteration solves
  the small-angle linearised normal equations with LDLT and a tiny damping term
  (1e-9 * trace) so degenerate geometry doesn't produce NaNs.
- Robustness: correspondence gate (`max_correspondence_distance`) plus optional
  Huber weights.
- Convergence: update below `translation_epsilon` / `rotation_epsilon`, or the
  estimate returns to where it was two iterations ago. The second rule exists
  because with noisy scans nearest-neighbour association can flip between two
  match sets and the estimate oscillates by ~1e-4 m forever; both states are
  equally good, so that is a fixed point of the whole iteration.
- `IcpResult::hessian` is `J^T W J` at the solution. In a corridor its smallest
  eigenvalue (along the corridor axis) is ~0, which the tests check. It will be
  used to build edge information matrices and to flag degenerate matches in M2.

## Results on synthetic data (office room, 360 beams)
| case | point-to-point | point-to-line |
|------|----------------|---------------|
| no noise, 0.35 m / 0.12 rad apart | 4.6 mm, 29 it | 0.06 mm, 4 it |
| 1 cm noise | 0.9 mm / 4.4 mrad, 24 it | 1.2 mm / 0.02 mrad, 6 it |

Point-to-point is biased when the two scans sample different points on the
same wall; point-to-line is not, and converges in far fewer iterations. Default
is point-to-line.
