#pragma once
// Online multi-floor 2D LiDAR SLAM.
//
// One 4-DoF pose graph holds the keyframes of all floors; every keyframe
// carries a floor id from the FloorTracker (barometric altitude). Per floor
// there is a separate loop detector, and scan matching only uses keyframes of
// the current floor, so floors with identical layouts are never confused with
// each other.
//
//  * On a floor: as Slam2D. Scan-to-local-map ICP (the local map is built from
//    the current floor's keyframes near the robot), keyframes linked by
//    odometry edges (z constrained to stay level), Scan Context loop closure
//    within the floor.
//  * During a transition (elevator / stairs): pose by wheel odometry only. The
//    LiDAR sees a moving cabin or a stairwell, and no keyframes are made.
//  * After a transition: the first keyframe is linked to the last one before
//    by an InterFloor edge (planar motion from odometry, z = measured dz).
//  * Online floor fusion: on a floor seen before, the new visit is tied to
//    that floor's map, first by relocalising near the odometry estimate, and
//    if that fails (odometry lost on stairs, ...) by appearance on every
//    following keyframe. On success the segment since arrival is moved onto
//    the old map and the match becomes a loop edge. Until then the visit is
//    tracked on its own keyframes only. If the correction is far larger than
//    the transition noise, the planar part of the InterFloor edge is dropped
//    (only its height change is kept).
//  * Every loop or relocalisation triggers a robust LM optimisation of the
//    whole 4-DoF graph.

#include <iosfwd>
#include <map>
#include <string>
#include <optional>
#include <vector>

#include "mfslam/floor_tracker.hpp"
#include "mfslam/icp.hpp"
#include "mfslam/occupancy_grid.hpp"
#include "mfslam/optimizer2d.hpp"
#include "mfslam/pose_graph4d.hpp"
#include "mfslam/manhattan.hpp"
#include "mfslam/scan.hpp"
#include "mfslam/scan_context.hpp"
#include "mfslam/slam2d.hpp"

namespace mfslam {

struct MultiFloorSlamParams {
  Slam2DParams slam;  ///< front-end, keyframing, loop closure and optimiser settings
  FloorTrackerParams floor;
  double local_map_radius = 10.0;   ///< m, keyframes of the current floor used for tracking
  double level_sigma_z = 0.02;      ///< z noise on same-floor edges (floors are level)
  double transition_sigma_xy = 0.2; ///< planar noise of the odometry across a transition
  double transition_sigma_yaw = 0.03;
  double transition_sigma_z = 0.15; ///< barometric dz noise
  double relocalization_radius = 4.0;  ///< m, search window on a known floor
  /// With wheel odometry, ICP corrections larger than this (per scan) are
  /// rejected: the scan does not show the floor (e.g. elevator cabin before
  /// the transition is detected).
  double max_icp_correction = 0.15;      ///< m
  double max_icp_correction_angle = 0.1; ///< rad
  /// Between floors, scans are matched against a reference scan to catch
  /// wheel slip when turning. A match is used only if it fits this well (RMS
  /// residual, m); otherwise the view changed (cabin to floor, doors) and the
  /// scan becomes the new reference.
  double transition_max_rmse = 0.05;
  /// Building grid heading prior (see manhattan.hpp): every keyframe whose
  /// scan shows a clear wall grid gets a yaw-only edge to the grid direction,
  /// fixed by the first keyframes near the start. Keeps floors reached by lift (and
  /// long corridors) aligned with the rest of the building. Turn it off for
  /// buildings whose walls do not follow one grid.
  bool grid_prior = true;
  ManhattanParams grid;
  double grid_gate = 0.035;       ///< rad, keyframes farther than this from the grid get no edge
  double grid_min_sigma = 0.003;  ///< rad, lower bound on one keyframe's direction noise
  int grid_optimise_every = 20;   ///< optimise after this many new grid edges (without a loop closure)
  /// The first keyframes with a clear grid fix the grid direction (no edge).
  int grid_anchor_keyframes = 30;
  /// Floor-to-floor alignment: walls that run through every floor (stairwell,
  /// lift shaft, outer walls) look the same in the 2D scans of keyframes
  /// stacked above each other. Every cross_floor_every-th keyframe is matched
  /// against keyframes of the other floors within cross_floor_radius of its
  /// estimate; a match adds an x, y, yaw edge between the two floors (no
  /// height information). Without it floors are joined only through the
  /// transitions, and their odometry error stays between them. Furniture
  /// differs between floors, so the match needs a smaller inlier fraction
  /// than a same-floor loop; the ambiguity test still applies. Turn it off
  /// for buildings whose floors share no walls.
  bool cross_floor_alignment = true;
  int cross_floor_every = 5;
  double cross_floor_radius = 1.0;               ///< m
  double cross_floor_min_inlier_fraction = 0.6;  ///< of the query points
  double cross_floor_sigma_xy = 0.1;             ///< m
  double cross_floor_sigma_yaw = 0.02;           ///< rad
  int cross_floor_optimise_every = 10;  ///< optimise after this many new cross-floor edges

  MultiFloorSlamParams();
};

struct FloorKeyframe {
  int id = 0;
  int floor = 0;
  double t = 0.0;
  LaserScan scan;
  PointCloud2 points;
};

struct FloorSummary {
  int floor = 0;
  int keyframes = 0;
  int loop_closures = 0;
  double height = 0.0;  ///< mean z of its keyframes in the optimised graph
};

class MultiFloorSlam {
 public:
  explicit MultiFloorSlam(const MultiFloorSlamParams& p = MultiFloorSlamParams());

  /// Altitude sample (barometer), typically at a higher rate than scans.
  void processAltitude(double t, double altitude);
  /// Scan with optional wheel odometry (planar pose in the odometry frame).
  /// Returns the current pose estimate.
  Pose4D processScan(double t, const LaserScan& scan, const std::optional<SE2>& odometry = std::nullopt);

  const Pose4D& pose() const { return pose_; }
  int currentFloor() const { return tracker_.currentFloor(); }
  bool inTransition() const { return tracker_.inTransition(); }
  const PoseGraph4D& graph() const { return graph_; }
  const std::vector<FloorKeyframe>& keyframes() const { return keyframes_; }
  const std::vector<FloorEvent>& floorEvents() const { return events_; }
  const FloorTracker& floorTracker() const { return tracker_; }
  int numLoopClosures() const { return num_loops_; }
  /// Times a floor visit was fused into that floor's existing map (on arrival
  /// or later by appearance).
  int numRelocalizations() const { return num_relocs_; }
  /// True while the current visit of a known floor is not yet fused.
  bool fusionPending() const { return fusion_pending_; }
  /// Keyframes tied to the building's wall grid (grid_prior).
  int numGridEdges() const { return num_grid_edges_; }
  /// Transitions whose planar odometry was found wrong at fusion and dropped.
  int numTransitionFixes() const { return num_transition_fixes_; }
  /// Floor-to-floor edges from shared walls (cross_floor_alignment).
  int numCrossFloorEdges() const { return num_cross_floor_; }
  std::vector<FloorSummary> floors() const;

  /// Occupancy grid of one floor from its keyframes at their current estimates.
  OccupancyGrid floorMap(int floor, const OccupancyGridParams& p = OccupancyGridParams()) const;

  /// Writes the map (floor levels, keyframe scans, 4-DoF graph) as text.
  void saveMap(std::ostream& out) const;
  /// Loads a map written by saveMap() into a fresh instance (before any
  /// scan). Afterwards call startInMap() to say where the robot starts.
  bool loadMap(std::istream& in, std::string* error = nullptr);
  /// After loadMap(): the robot starts on `floor` (e.g. from FloorIdentifier),
  /// optionally near `pose_guess` (map frame). The new trajectory is tracked
  /// on its own until it is fused into the floor's map (relocalisation near
  /// the guess, else by appearance), then mapping continues in the loaded map.
  void startInMap(int floor, const std::optional<SE2>& pose_guess = std::nullopt);
  bool mapLoaded() const { return map_loaded_; }

 private:
  struct FloorData {
    LoopDetector detector;
    std::vector<int> keyframe_ids;
    int loops = 0;
  };

  PointCloud2 preprocess(const LaserScan& scan) const;
  FloorData& floorData(int floor);
  void addKeyframe(double t, const LaserScan& scan, const PointCloud2& pts);
  enum class LoopMode {
    Normal,      ///< loop detector with the search window around the estimate
    Relocalize,  ///< just arrived on a known floor: its keyframes near the estimate
    Appearance   ///< Scan Context over the whole floor, no position prior
  };
  /// Loop closure within the keyframe's floor. A match with a keyframe older
  /// than the current segment while fusion is pending fuses the segment.
  bool tryLoopClosure(int id, const PointCloud2& pts, LoopMode mode, bool register_keyframe = true);
  /// Matches keyframe `id` against stacked keyframes of the other floors.
  bool tryCrossFloor(int id, const PointCloud2& pts);
  void runOptimisation();
  void rebuildLocalMap();
  void addGridAnchor(int id);
  bool isGridAnchor(int id) const;
  void addGridEdge(int id);
  /// Re-anchors every grid edge to the current grid direction (before optimising).
  void updateGridEdges();

  MultiFloorSlamParams p_;
  FloorTracker tracker_;
  PoseGraph4D graph_;
  std::vector<FloorKeyframe> keyframes_;
  std::map<int, FloorData> floors_;
  std::vector<FloorEvent> events_;

  Icp2D local_map_;
  /// Between floors: a reference scan and the pose it was taken at. Later
  /// scans are matched against it until the view changes.
  Icp2D transit_ref_;
  SE2 transit_ref_pose_;
  bool transit_ref_valid_ = false;
  bool local_map_valid_ = false;

  Pose4D pose_;
  SE2 last_motion_;
  std::optional<SE2> last_odom_;
  bool initialised_ = false;
  int last_keyframe_ = -1;
  /// Set by a floor event; consumed by the next keyframe.
  std::optional<FloorEvent> pending_transition_;
  int num_loops_ = 0;
  int num_relocs_ = 0;
  /// First keyframe of the current floor visit.
  int segment_start_ = 0;
  /// On a known floor whose map the current segment is not yet tied to.
  bool fusion_pending_ = false;
  /// Index of the latest InterFloor edge, -1 if none.
  int transition_edge_ = -1;
  /// A saved map was loaded; the first scan starts a free-floating segment.
  bool map_loaded_ = false;
  bool resume_pending_ = false;
  std::optional<SE2> start_guess_;
  int num_transition_fixes_ = 0;
  /// Wall grid direction of every keyframe's scan (sensor frame), if clear.
  std::vector<std::optional<GridDirection>> grid_dirs_;
  int grid_edges_since_opt_ = 0;
  /// Building grid direction in the map frame, once the anchors are in.
  std::optional<double> grid_angle_;
  Eigen::Vector2d grid_sum_ = Eigen::Vector2d::Zero();
  int grid_anchors_ = 0;
  int num_grid_edges_ = 0;
  int num_cross_floor_ = 0;
  int cross_floor_since_opt_ = 0;
};

}  // namespace mfslam
