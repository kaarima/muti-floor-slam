#include "mfslam/floor_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mfslam {

double barometricAltitude(double pressure_pa, double reference_pa) {
  return 44330.0 * (1.0 - std::pow(pressure_pa / reference_pa, 1.0 / 5.255));
}

FloorTracker::FloorTracker(const FloorTrackerParams& p)
    : p_(p), slope_window_(p.slope_window), calm_window_(p.calm_window) {
  levels_.push_back({0, 0.0, 1});
}

void FloorTracker::adaptWindows() {
  if (diffs_.size() < 20) return;
  std::vector<double> d, dt;
  d.reserve(diffs_.size());
  dt.reserve(diffs_.size());
  for (const auto& x : diffs_) {
    d.push_back(x.dz);
    dt.push_back(x.dt);
  }
  const auto mid = d.size() / 2;
  std::nth_element(d.begin(), d.begin() + mid, d.end());
  std::nth_element(dt.begin(), dt.begin() + mid, dt.end());
  // |z_k - z_{k-1}| of white noise sigma has median 0.6745 * sqrt(2) * sigma.
  noise_std_ = d[mid] / (0.6745 * std::sqrt(2.0));
  if (dt[mid] <= 0) return;
  rate_ = 1.0 / dt[mid];  // the gaps of transitions do not count
  if (!p_.adaptive_windows) return;
  // Window T for which sigma * sqrt(12 / (rate T^3)) = v / noise_margin.
  auto window = [&](double v, double lo, double hi) {
    const double target = v / p_.noise_margin;
    const double t = std::cbrt(12.0 * noise_std_ * noise_std_ / (rate_ * target * target));
    return std::clamp(t, lo, std::max(lo, hi));
  };
  slope_window_ = window(p_.v_start, p_.slope_window, p_.max_slope_window);
  calm_window_ = window(p_.v_end, p_.calm_window, p_.max_calm_window);
}

double FloorTracker::slope(double t_from) const {
  // Least-squares slope of z(t) over samples with t >= t_from. Times are
  // taken relative to the newest sample: with absolute stamps (Unix time,
  // ~1.3e9 s) the sums of t^2 lose every digit the slope needs.
  if (buf_.empty()) return 0.0;
  const double t_ref = buf_.back().t;
  double st = 0, sz = 0, stt = 0, stz = 0;
  int n = 0;
  for (auto it = buf_.rbegin(); it != buf_.rend() && it->t >= t_from; ++it) {
    const double t = it->t - t_ref;
    st += t;
    sz += it->z;
    stt += t * t;
    stz += t * it->z;
    ++n;
  }
  if (n < 3) return 0.0;
  const double den = n * stt - st * st;
  return den > 0 ? (n * stz - st * sz) / den : 0.0;
}

double FloorTracker::levelSlope(double t_to) const {
  double st = 0, sz = 0, stt = 0, stz = 0, t_first = 1e300, t_last = -1e300;
  int n = 0;
  const double t_ref = level_hist_.empty() ? 0.0 : level_hist_.back().first;
  for (const auto& [ts, z] : level_hist_) {
    if (ts > t_to) break;
    const double t = ts - t_ref;
    st += t;
    sz += z;
    stt += t * t;
    stz += t * z;
    ++n;
    t_first = std::min(t_first, ts);
    t_last = std::max(t_last, ts);
  }
  if (n < 10 || t_last - t_first < p_.min_drift_span) return 0.0;
  const double den = n * stt - st * st;
  return den > 0 ? (n * stz - st * sz) / den : 0.0;
}

double FloorTracker::meanAltitude(double t_from, double t_to) const {
  double s = 0;
  int n = 0;
  for (const auto& x : buf_)
    if (x.t >= t_from && x.t <= t_to) {
      s += x.z;
      ++n;
    }
  return n > 0 ? s / n : (buf_.empty() ? 0.0 : buf_.back().z);
}

int FloorTracker::rank(int floor_id) const {
  const auto it = std::find_if(levels_.begin(), levels_.end(), [&](const FloorLevel& l) { return l.id == floor_id; });
  if (it == levels_.end()) throw std::out_of_range("unknown floor id");
  int r = 0;
  for (const auto& l : levels_) r += l.height < it->height ? 1 : 0;
  return r;
}

void FloorTracker::restore(const std::vector<FloorLevel>& levels, int current_floor) {
  levels_ = levels;
  if (std::none_of(levels_.begin(), levels_.end(), [&](const FloorLevel& l) { return l.id == current_floor; }))
    levels_.push_back({current_floor, 0.0, 1});
  floor_ = current_floor;
  state_ = State::Level;
  buf_.clear();
  vz_ = 0.0;
}

int FloorTracker::matchOrCreateLevel(double height, bool& created) {
  const FloorLevel* best = nullptr;
  for (const auto& l : levels_)
    if (!best || std::abs(l.height - height) < std::abs(best->height - height)) best = &l;
  if (best && std::abs(best->height - height) <= p_.level_tolerance) {
    created = false;
    FloorLevel& l = *std::find_if(levels_.begin(), levels_.end(), [&](const FloorLevel& x) { return x.id == best->id; });
    // Refine the level with a running mean of its (relative) observations.
    l.height = (l.height * l.visits + height) / (l.visits + 1);
    ++l.visits;
    return l.id;
  }
  created = true;
  int id = 0;
  if (height > 0) {
    for (const auto& l : levels_) id = std::max(id, l.id);
    ++id;
  } else {
    for (const auto& l : levels_) id = std::min(id, l.id);
    --id;
  }
  levels_.push_back({id, height, 1});
  return id;
}

std::optional<Point2> FloorTracker::planarAt(double t) const {
  std::optional<Point2> best;
  double best_dt = 1e300;
  for (const auto& x : buf_)
    if (x.xy && std::abs(x.t - t) < best_dt) {
      best_dt = std::abs(x.t - t);
      best = x.xy;
    }
  return best;
}

double FloorTracker::heightChangeSoFar() const {
  if (state_ != State::Transition || buf_.empty()) return 0.0;
  const double t = buf_.back().t;
  return meanAltitude(t - 0.5, t) - z_before_;
}

std::optional<FloorEvent> FloorTracker::update(double t, double z, const std::optional<Point2>& planar) {
  if (!buf_.empty() && t <= buf_.back().t) return std::nullopt;  // ignore out-of-order samples
  // Noise of the level signal, from consecutive samples (not across a
  // transition, where the height really changes).
  if (state_ == State::Level && !buf_.empty() && t - buf_.back().t < 1.0) {
    diffs_.push_back({t, std::abs(z - buf_.back().z), t - buf_.back().t});
    while (diffs_.front().t < t - p_.noise_window) diffs_.pop_front();
    if (++since_adapt_ >= 20) {
      since_adapt_ = 0;
      adaptWindows();
    }
  }
  buf_.push_back({t, z, planar});
  if (state_ == State::Level && p_.drift_compensation) {
    level_hist_.emplace_back(t, z);
    while (level_hist_.front().first < t - p_.drift_window) level_hist_.pop_front();
  }
  // Keep enough history for the level average before a long transition.
  const double keep = p_.level_window + std::max(slope_window_, calm_window_) + 1.0;
  if (state_ == State::Level)
    while (!buf_.empty() && buf_.front().t < t - keep) buf_.pop_front();

  vz_ = slope(t - slope_window_);
  if (buf_.front().t > t - slope_window_) return std::nullopt;  // not enough data yet

  if (state_ == State::Level) {
    if (std::abs(vz_) > p_.v_start) {
      state_ = State::Transition;
      // The slope window lags: the motion began about half a window to a
      // window ago; the level before is averaged ending there.
      t_start_ = t - slope_window_;
      z_before_ = meanAltitude(t_start_ - p_.level_window, t_start_);
      calm_since_ = -1.0;
      drift_rate_ = p_.drift_compensation ? levelSlope(t_start_) : 0.0;
    }
    return std::nullopt;
  }

  // In transition. Cancel if the height is not really changing.
  const double z_now = meanAltitude(t - 1.0, t);
  if (t - t_start_ > p_.max_rise_time && std::abs(z_now - z_before_) < 0.5 * p_.min_floor_dz) {
    state_ = State::Level;
    return std::nullopt;
  }
  // Wait for a calm period, judged on a longer (less noisy) window.
  if (std::abs(slope(t - calm_window_)) < p_.v_end) {
    if (calm_since_ < 0) calm_since_ = t;
  } else {
    calm_since_ = -1.0;
  }
  if (calm_since_ < 0) return std::nullopt;
  // On stairs (planar motion while climbing) the robot is level on each
  // landing for a while, so wait longer before closing.
  // A transition that has not changed height by half a floor is not on a
  // landing: it is noise (a slope that crossed v_start) and closes as one.
  double needed = p_.settle_time;
  if (t - calm_since_ < p_.landing_time && std::abs(z_now - z_before_) >= 0.5 * p_.min_floor_dz) {
    const auto xy0 = planarAt(t_start_), xy1 = planarAt(calm_since_);
    if (xy0 && xy1 && (*xy1 - *xy0).norm() > p_.elevator_max_planar) needed = p_.landing_time;
  }
  if (t - calm_since_ < needed) return std::nullopt;

  // Settled: the robot is level again.
  state_ = State::Level;
  const double after_window = std::min(p_.level_window, t - calm_since_ + p_.settle_time);
  const double z_after = meanAltitude(t - after_window, t);
  // Drift between the middles of the two averaging windows.
  const double drift = drift_rate_ * ((t - 0.5 * after_window) - (t_start_ - 0.5 * p_.level_window));
  const double dz = z_after - z_before_ - drift;
  if (std::abs(dz) < p_.min_floor_dz) return std::nullopt;  // ramp or noise
  // A new floor: its own drift history starts now (the height offset differs).
  level_hist_.clear();

  // Refine start and end on the altitude smoothed over 1 s: the transition
  // runs from the last time it was near the old level to the first time it
  // was near the new one (margin: 15 % of dz, at least 0.3 m).
  const double margin = std::max(0.3, 0.15 * std::abs(dz));
  double t0 = t_start_, t1 = calm_since_;
  bool left = false;
  for (const auto& x : buf_) {
    if (x.t < t_start_ - p_.level_window) continue;
    const double zs = meanAltitude(x.t - 0.5, x.t + 0.5);
    if (!left && std::abs(zs - z_before_) < margin) t0 = x.t;
    if (std::abs(zs - z_before_) >= margin) left = true;
    if (left && std::abs(zs - z_after) < margin) {
      t1 = x.t;
      break;
    }
  }

  FloorEvent ev;
  ev.t_start = t0;
  ev.t_end = t1;
  ev.dz = dz;
  ev.from_floor = floor_;
  const auto xy0 = planarAt(t0), xy1 = planarAt(t1);
  ev.planar_distance = (xy0 && xy1) ? (*xy1 - *xy0).norm() : 0.0;
  ev.type = ev.planar_distance <= p_.elevator_max_planar ? TransitionType::Elevator : TransitionType::Stairs;
  const auto cur = std::find_if(levels_.begin(), levels_.end(), [&](const FloorLevel& l) { return l.id == floor_; });
  ev.to_floor = matchOrCreateLevel(cur->height + dz, ev.new_floor);
  floor_ = ev.to_floor;
  // Drop the transition from the buffer.
  while (!buf_.empty() && buf_.front().t < t - p_.level_window - slope_window_) buf_.pop_front();
  return ev;
}

}  // namespace mfslam
