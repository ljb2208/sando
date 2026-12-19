/* ----------------------------------------------------------------------------
 * Copyright 2026, Kota Kondo, Aerospace Controls Laboratory
 * Massachusetts Institute of Technology
 * All Rights Reserved
 * Authors: Kota Kondo, et al.
 * See LICENSE file for the license information
 * -------------------------------------------------------------------------- */

#include "sando/sando.hpp"
#include <chrono>
#include <condition_variable>
#include <deque>
#include <unordered_set>
#include <fstream>
#include <iomanip>
#include <sstream>

using namespace sando;
using namespace termcolor;

namespace {

// Ackermann: a constant-steering arc from (x0, y0, yaw0), driven with a trapezoidal speed profile
// that ends at rest (evasion and back-out moves)
struct ArcMove {
  double x0, y0, yaw0, acc, v_peak_max;
  struct Profile {
    double t_acc, t_cruise, v_peak, T;
  };

  // Pose after driving arc length s (signed by dir) with curvature kappa
  void poseAt(double s, int dir, double kappa, double& x, double& y, double& yaw) const {
    const double d = dir * s;
    if (std::fabs(kappa) < 1e-9) {
      x = x0 + d * std::cos(yaw0);
      y = y0 + d * std::sin(yaw0);
      yaw = yaw0;
    } else {
      yaw = yaw0 + d * kappa;
      x = x0 + (std::sin(yaw) - std::sin(yaw0)) / kappa;
      y = y0 + (std::cos(yaw0) - std::cos(yaw)) / kappa;
    }
  }
  Profile profile(double S) const {
    Profile p;
    p.v_peak = std::min(v_peak_max, std::sqrt(acc * S));
    p.t_acc = p.v_peak / acc;
    p.t_cruise = std::max(0.0, (S - p.v_peak * p.t_acc) / p.v_peak);
    p.T = 2.0 * p.t_acc + p.t_cruise;
    return p;
  }
  // Distance, speed and acceleration at time t
  void profileAt(const Profile& p, double t, double& s, double& v, double& a) const {
    if (t <= p.t_acc) {
      v = acc * t, a = acc, s = 0.5 * acc * t * t;
    } else if (t <= p.t_acc + p.t_cruise) {
      v = p.v_peak, a = 0.0, s = 0.5 * p.v_peak * p.t_acc + p.v_peak * (t - p.t_acc);
    } else {
      const double td = std::min(t, p.T) - p.t_acc - p.t_cruise;
      v = std::max(0.0, p.v_peak - acc * td), a = (t < p.T) ? -acc : 0.0;
      s = 0.5 * p.v_peak * p.t_acc + p.v_peak * p.t_cruise + p.v_peak * td - 0.5 * acc * td * td;
    }
  }
};

// Moves start from the vehicle's state, at moderate acceleration and speed
ArcMove arcMoveFrom(const RobotState& st, double a_max, double v_max) {
  return ArcMove{st.pos[0], st.pos[1], st.yaw, std::min(a_max, 2.0), std::min(v_max, 1.5)};
}

}  // namespace

// Ackermann plan check: the obstacle points of the planning band in 2-D (duplicates over the
// band's heights merged), bucketed for footprint queries. Immutable once built, so a check can
// keep pointers to its points.
struct PlanObstacleGrid {
  static constexpr double kBucket = 0.5;  // [m]
  std::unordered_map<int64_t, std::vector<Eigen::Vector2d>> buckets;
  uint64_t stamp = 0;  // the cloud's (pcl: microseconds)

  static int64_t key(int64_t ix, int64_t iy) { return (ix << 32) ^ (iy & 0xffffffff); }
  static int64_t cell(double v, double res) { return static_cast<int64_t>(std::floor(v / res)); }

  // Calls f on every point within the square of half-size r about (x, y); stops when f returns true
  template <class F>
  void forEachNear(double x, double y, double r, F f) const {
    for (int64_t ix = cell(x - r, kBucket); ix <= cell(x + r, kBucket); ++ix)
      for (int64_t iy = cell(y - r, kBucket); iy <= cell(y + r, kBucket); ++iy) {
        const auto it = buckets.find(key(ix, iy));
        if (it == buckets.end()) continue;
        for (const auto& p : it->second)
          if (f(p)) return;
      }
  }
};

namespace {

// The first point of g inside the rectangle of half-sizes hl x hw centred at (x, y) along yaw, not
// in ignore (nullptr if none); with all set, every such point is added to ignore instead
const Eigen::Vector2d* footprintHit(
    const PlanObstacleGrid& g,
    double x,
    double y,
    double yaw,
    double hl,
    double hw,
    std::unordered_set<const Eigen::Vector2d*>& ignore,
    bool all = false) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  const Eigen::Vector2d* hit = nullptr;
  g.forEachNear(x, y, std::hypot(hl, hw), [&](const Eigen::Vector2d& p) {
    const double dx = p.x() - x, dy = p.y() - y;
    if (std::fabs(c * dx + s * dy) > hl || std::fabs(-s * dx + c * dy) > hw) return false;
    if (all) {
      ignore.insert(&p);
      return false;
    }
    if (ignore.count(&p)) return false;
    hit = &p;
    return true;
  });
  return hit;
}

// The first pose of a plan (setpoints with the Ackermann heading in yaw) whose footprint holds an
// obstacle point, sampled every `step` of path length; points inside the footprint at the plan's
// first pose are ignored (the vehicle already touches them: moving away from them is allowed)
struct PlanConflict {
  bool found = false;
  double s = 0.0;  // [m] path length from the plan's first pose
  Eigen::Vector2d at = Eigen::Vector2d::Zero();
};

template <class Plan>
PlanConflict findPlanConflict(
    const Plan& plan, const PlanObstacleGrid& g, double hl, double hw, double step) {
  PlanConflict c;
  if (plan.empty() || g.buckets.empty()) return c;
  std::unordered_set<const Eigen::Vector2d*> ignore;
  const auto& p0 = plan.front();
  footprintHit(g, p0.pos.x(), p0.pos.y(), p0.yaw, hl, hw, ignore, true);
  double s = 0.0, s_sampled = 0.0;
  Eigen::Vector2d prev = p0.pos.template head<2>();
  for (size_t i = 1; i < plan.size(); ++i) {
    const Eigen::Vector2d p = plan[i].pos.template head<2>();
    s += (p - prev).norm();
    prev = p;
    if (s - s_sampled < step && i + 1 < plan.size()) continue;
    s_sampled = s;
    if (const auto* hit = footprintHit(g, p.x(), p.y(), plan[i].yaw, hl, hw, ignore)) {
      c.found = true;
      c.s = s;
      c.at = *hit;
      return c;
    }
  }
  return c;
}

}  // namespace

typedef timer::Timer MyTimer;

// ----------------------------------------------------------------------------

SANDO::SANDO(Parameters par) : par_(par) {
  // Set up hgp_manager
  hgp_manager_.setParameters(par_);

  // Compute factors_ for time allocation
  if (par_.use_dynamic_factor) {
    // Dynamic factor search
    num_dynamic_factors_ =
        static_cast<int>((2 * par_.dynamic_factor_k_radius) / par_.factor_constant_step_size) + 1;
    factors_.reserve(num_dynamic_factors_);
    for (int i = 0; i < num_dynamic_factors_; i++) {
      double factor = par_.dynamic_factor_initial_mean - par_.dynamic_factor_k_radius +
                      i * par_.factor_constant_step_size;
      if (factor >= par_.factor_initial && factor <= par_.factor_final) factors_.push_back(factor);
    }
  } else {
    // Constant factor search
    num_dynamic_factors_ =
        static_cast<int>(
            (par_.factor_final - par_.factor_initial) / par_.factor_constant_step_size) +
        1;
    factors_.reserve(num_dynamic_factors_);
    for (int i = 0; i < num_dynamic_factors_; i++) {
      double factor = par_.factor_initial + i * par_.factor_constant_step_size;
      factors_.push_back(factor);
    }
  }

  // Set up optimization solver for whole trajectory.
  // Hybrid threading: distribute CPU cores across external factor threads
  // so each Gurobi instance gets multiple internal threads rather than
  // all threads competing for all cores.
  const int num_cores = static_cast<int>(std::thread::hardware_concurrency());
  const int grb_threads_per_solver = std::max(1, num_cores / std::max(1, num_dynamic_factors_));
  std::string built_solvers;
  for (const auto& name : availableTrajSolvers())
    built_solvers += (built_solvers.empty() ? "" : ", ") + name;
  std::cout << bold << "Trajectory solver: " << resolveTrajSolverName(par_.solver)
            << " (requested: " << par_.solver << ", built: " << built_solvers << ")" << reset
            << std::endl;
  grb_threads_per_solver_ = grb_threads_per_solver;
  whole_traj_solver_ptrs_.reserve(num_dynamic_factors_);
  for (int i = 0; i < num_dynamic_factors_; i++) {
    auto solver = createTrajSolver(par_.solver);
    solver->setGurobiThreads(grb_threads_per_solver);
    solver->initializeSolver(par_);
    whole_traj_solver_ptrs_.push_back(solver);
  }

  // Set up decomp ellip workers for each thread
  ellip_workers_.resize(whole_traj_solver_ptrs_.size());

  // Pre-compute the worst initial_dt * par_.num_N (this is the worst case time allocated for the
  // whole trajectory)
  auto tmp_traj_solver_ptr = createTrajSolver(par_.solver);
  tmp_traj_solver_ptr->initializeSolver(par_);
  tmp_traj_solver_ptr->resetToNominalState();
  RobotState tmp_start_state, tmp_end_state;
  tmp_end_state.setPos(par_.num_P * par_.max_dist_vertexes, 0.0, 0.0);
  tmp_traj_solver_ptr->setX0(tmp_start_state);
  tmp_traj_solver_ptr->setXf(tmp_end_state);
  worst_traj_time_ = tmp_traj_solver_ptr->getInitialDt() * par_.num_N;

  // Set up basis converter
  BasisConverter basis_converter;
  A_rest_pos_basis_ = basis_converter.getArestMinvo();  // Use Minvo basis
  A_rest_pos_basis_inverse_ = A_rest_pos_basis_.inverse();

  // Parameters
  v_max_3d_ = Eigen::Vector3d(par_.v_max, par_.v_max, par_.v_max);
  v_max_ = par_.v_max;
  a_max_3d_ = Eigen::Vector3d(par_.a_max, par_.a_max, par_.a_max);
  j_max_3d_ = Eigen::Vector3d(par_.j_max, par_.j_max, par_.j_max);

  // Initialize the state
  changeDroneStatus(DroneStatus::GOAL_REACHED);

  // Initialize the map size
  wdx_ = par_.initial_wdx;
  wdy_ = par_.initial_wdy;
  wdz_ = par_.initial_wdz;

  // Map resolution
  map_res_ = par_.res;
}

// ----------------------------------------------------------------------------

void SANDO::updateLiveParameters(const Parameters& par) {
  // The solvers read these when they are initialized; the other live parameters (horizon, goal
  // radii, w_max_yawing, visual_level) are only used outside them
  const bool solver_inputs_changed =
      par.v_max != par_.v_max || par.a_max != par_.a_max || par.j_max != par_.j_max ||
      par.w_max != par_.w_max || par.jerk_smooth_weight != par_.jerk_smooth_weight ||
      par.max_gurobi_comp_time_sec != par_.max_gurobi_comp_time_sec ||
      par.debug_verbose != par_.debug_verbose;

  // Scalars only: other threads (goal timer, state callback) read par_ concurrently
  par_.v_max = par.v_max;
  par_.a_max = par.a_max;
  par_.j_max = par.j_max;
  par_.horizon = par.horizon;
  par_.goal_radius = par.goal_radius;
  par_.goal_seen_radius = par.goal_seen_radius;
  par_.w_max = par.w_max;
  par_.w_max_yawing = par.w_max_yawing;
  par_.jerk_smooth_weight = par.jerk_smooth_weight;
  par_.max_gurobi_comp_time_sec = par.max_gurobi_comp_time_sec;
  par_.debug_verbose = par.debug_verbose;

  v_max_3d_ = Eigen::Vector3d(par_.v_max, par_.v_max, par_.v_max);
  v_max_ = par_.v_max;
  a_max_3d_ = Eigen::Vector3d(par_.a_max, par_.a_max, par_.a_max);
  j_max_3d_ = Eigen::Vector3d(par_.j_max, par_.j_max, par_.j_max);

  // The solvers take the limits and weights when they are initialized, so rebuild them (as
  // after a solver error) when one of those changed. Same count, so ellip_workers_ still matches.
  if (!solver_inputs_changed) return;
  for (auto& solver : whole_traj_solver_ptrs_) {
    solver = createTrajSolver(par_.solver);
    solver->setGurobiThreads(grb_threads_per_solver_);
    solver->initializeSolver(par_);
  }
}

// ----------------------------------------------------------------------------

void SANDO::startAdaptKValue() {
  // Compute the average computation time
  const size_t num_samples = store_computation_times_.size();
  for (const auto& comp_time : store_computation_times_) {
    est_comp_time_ += comp_time;
  }
  est_comp_time_ = est_comp_time_ / num_samples;

  // Start k_value adaptation
  use_adapt_k_value_ = true;
}

// ----------------------------------------------------------------------------

void SANDO::computeG(const RobotState& A, const RobotState& G_term, double horizon) {
  // Initialize the result
  RobotState local_G;

  // Compute pos for G
  local_G.pos = sando_utils::projectPointToSphere(A.pos, G_term.pos, horizon);

  // Compute yaw for G
  Eigen::Vector3d dir = (G_term.pos - local_G.pos).normalized();
  local_G.yaw = atan2(dir[1], dir[0]);

  // Set G
  setG(local_G);
}

// ----------------------------------------------------------------------------

bool SANDO::needReplan(
    const RobotState& local_state,
    const RobotState& local_G_term,
    const RobotState& last_plan_state) {
  // Compute the distance to the terminal goal
  double dist_to_term_G = (local_state.pos - local_G_term.pos).norm();
  double dist_from_last_plan_state_to_term_G = (last_plan_state.pos - local_G_term.pos).norm();

  // Check velocity magnitude to ensure drone is moving slowly enough
  double vel_magnitude = local_state.vel.norm();
  const double max_goal_velocity = 0.1;  // [m/s] Maximum velocity when reaching goal

  // Hover avoidance: allow replanning when GOAL_REACHED or HOVER_AVOIDING
  // Must be checked before the GOAL_REACHED early return so the drone can
  // detect nearby obstacles while hovering at the goal.
  if (par_.hover_avoidance_enabled && (drone_status_ == DroneStatus::GOAL_REACHED ||
                                       drone_status_ == DroneStatus::HOVER_AVOIDING)) {
    return true;
  }

  if (dist_to_term_G < par_.goal_radius && vel_magnitude < max_goal_velocity) {
    if (par_.hover_avoidance_enabled) {
      p_hover_ = local_G_term.pos;
      changeDroneStatus(DroneStatus::HOVER_AVOIDING);
      return true;  // allow replan loop to run checkHoverAvoidance
    } else {
      changeDroneStatus(DroneStatus::GOAL_REACHED);
      p_hover_ = local_G_term.pos;
      return false;
    }
  }

  // Don't plan if drone is not traveling
  // IMPORTANT: this must come BEFORE the GOAL_SEEN check below, otherwise
  // the GOAL_SEEN distance check would overwrite YAWING status and trigger
  // replanning (causing the drone to move instead of yawing in place).
  if (drone_status_ == DroneStatus::GOAL_REACHED || drone_status_ == DroneStatus::YAWING)
    return false;

  if (dist_to_term_G < par_.goal_seen_radius) {
    changeDroneStatus(
        DroneStatus::GOAL_SEEN);  // This triggers to use the hard final state constraint
  }

  // (unless the plan check found an obstacle on the plan, which only replanning avoids)
  if (drone_status_ == DroneStatus::GOAL_SEEN &&
      dist_from_last_plan_state_to_term_G < par_.goal_radius && !plan_conflict_)
    return false;

  return true;
}

// ----------------------------------------------------------------------------

bool SANDO::findAandAtime(
    RobotState& A, double& A_time, double current_time, double last_replaning_computation_time) {
  mtx_plan_.lock();
  int plan_size = plan_.size();
  mtx_plan_.unlock();

  if (plan_size == 0) {
    std::cout << bold << red << "plan_size == 0" << reset << std::endl;
    return false;
  }

  if (par_.use_state_update) {
    // Change k_value dynamically
    // To get stable results, we will use a default value of k_value until we have enough
    // computation time
    if (!use_adapt_k_value_) {
      // Use default k_value
      k_value_ = std::max((int)plan_size - par_.default_k_value, 0);

      // Store computation times
      if (num_replanning_ != 1)  // Don't store the very first computation time (because we don't
                                 // have a previous computation time)
        store_computation_times_.push_back(last_replaning_computation_time);
    } else {
      // Computation time filtering
      est_comp_time_ = par_.alpha_k_value_filtering * last_replaning_computation_time +
                       (1 - par_.alpha_k_value_filtering) * est_comp_time_;

      // Get state number based on est_comp_time_ and dc
      k_value_ =
          std::max((int)plan_size - (int)(par_.k_value_factor * est_comp_time_ / par_.dc), 0);
    }

    // Check if k_value_ is valid
    if (plan_size - 1 - k_value_ < 0 || plan_size - 1 - k_value_ >= plan_size) {
      k_value_ =
          plan_size - 1;  // If k_value_ is larger than the plan size, we set it to the last state
    }

    // Get A
    mtx_plan_.lock();
    plan_size = plan_.size();  // (the goal timer may have taken setpoints since)
    if (plan_size == 0) {
      mtx_plan_.unlock();
      return false;
    }
    if (k_value_ > plan_size - 1) k_value_ = plan_size - 1;
    plan_gen_at_A_ = plan_gen_;
    A = plan_[plan_size - 1 - k_value_];
    if (par_.isAckermann()) A.yaw = headingAtPlanIndex(plan_size - 1 - k_value_);
    mtx_plan_.unlock();

    // Get A_time
    A_time = current_time +
             (plan_size - 1 - k_value_) *
                 par_.dc;  // time to A from current_pos is (plan_size - 1 - k_value_) * par_.dc;
  } else  // If we don't update state - this is for global planner benchmarking purposes
  {
    // Get state
    getState(A);
    A_time = current_time;
    std::lock_guard<std::mutex> lk(mtx_plan_);
    plan_gen_at_A_ = plan_gen_;
  }

  // Check if A is within the map (especially for z)
  if ((A.pos[2] < par_.z_min || A.pos[2] > par_.z_max) ||
      (A.pos[0] < par_.x_min || A.pos[0] > par_.x_max) ||
      (A.pos[1] < par_.y_min || A.pos[1] > par_.y_max)) {
    printf("A (%f, %f, %f) is out of the map\n", A.pos[0], A.pos[1], A.pos[2]);
    return false;
  }

  return true;
}

// ----------------------------------------------------------------------------

bool SANDO::checkIfPointOccupied(const Vec3f& point) {
  // Check if the point is free
  return hgp_manager_.checkIfPointOccupied(point);
}

// ----------------------------------------------------------------------------

bool SANDO::checkIfPointFree(const Vec3f& point) {
  // Check if the point is free
  return hgp_manager_.checkIfPointFree(point);
}

// ----------------------------------------------------------------------------

void SANDO::findSafeSubGoal(vec_Vecf<3>& global_path) {
  // Keep the original global path
  vec_Vecf<3> original_global_path = global_path;

  // Reset goal path
  global_path.clear();

  if (original_global_path.empty()) return;

  // Initialize it with the start point
  global_path.push_back(original_global_path[0]);

  // Kd-tree search parameters
  const int k = 1;  // nearest neighbor
  std::vector<int> pointIdxNKNSearch(k);
  std::vector<float> pointNKNSquaredDistance(k);

  // Sampling parameters (TODO: make these parameters configurable)
  const double sample_dist = 0.1;  // [m] distance between two samples along the trajectory

  // Inflation radius for unknown space (max extent)
  // Unknown space may hide obstacles moving at obst_max_vel, hence the inflation. A ground vehicle
  // in an environment assumed static skips it: its slow trajectories make it several metres, so
  // the subgoal would stay at the start whenever any unknown space (occluded, out of view) is near
  const bool static_ground = par_.isAckermann() && par_.environment_assumption == "static";
  const double r_inflate = static_ground ? 0.0 : par_.obst_max_vel * traj_max_time_;  // [m]
  const double thr_orig = par_.drone_radius;                    // [m]
  const double thr_infl = par_.drone_radius + r_inflate;        // [m]
  const double thr_orig2 = thr_orig * thr_orig;
  const double thr_infl2 = thr_infl * thr_infl;

  // Mutex lock (KD-tree shared)
  std::lock_guard<std::mutex> lk(mtx_kdtree_unk_);

  // Helper: returns true if pt is within (unknown KD-tree distance) <= threshold^2.
  auto isWithinUnknown = [&](const Eigen::Vector3d& pt, double thr2) -> bool {
    pcl::PointXYZ searchPoint(pt(0), pt(1), pt(2));
    if (kdtree_unk_.nearestKSearch(searchPoint, k, pointIdxNKNSearch, pointNKNSquaredDistance) >
        0) {
      return static_cast<double>(pointNKNSquaredDistance[0]) < thr2;
    }
    return false;
  };

  // Helper: backtrack from a hit location (segment i, arc-length s_hit along that segment)
  // until outside inflated unknown. Returns the backtracked safe point.
  auto backtrackToOutsideInflated = [&](int seg_i, double s_hit) -> Eigen::Vector3d {
    // We will walk backward in steps of sample_dist along the polyline.
    int i = seg_i;
    if (i < 0) i = 0;
    if (i >= static_cast<int>(original_global_path.size()) - 1)
      i = static_cast<int>(original_global_path.size()) - 2;

    Eigen::Vector3d A = original_global_path[i];
    Eigen::Vector3d B = original_global_path[i + 1];

    Eigen::Vector3d d = B - A;
    double L = d.norm();
    if (L < 1e-9) return A;  // degenerate segment

    Eigen::Vector3d dir = d / L;

    // Clamp s to [0, L]
    double s = std::min(std::max(0.0, s_hit), L);

    // Start from the hit point
    Eigen::Vector3d pt = A + dir * s;

    // If we're already outside inflated unknown, keep it (shouldn't happen in your described flow)
    if (!isWithinUnknown(pt, thr_infl2)) return pt;

    // Walk backward until outside inflated unknown or we reach the start.
    // This can cross segment boundaries if inflation is large.
    while (true) {
      // Step backward on current segment
      s -= sample_dist;

      if (s >= 0.0) {
        pt = A + dir * s;
      } else {
        // Need to go to previous segment
        i -= 1;
        if (i < 0) {
          // We reached the very beginning; return the start point (best we can do)
          return original_global_path.front();
        }

        // New segment [i, i+1]
        A = original_global_path[i];
        B = original_global_path[i + 1];
        d = B - A;
        L = d.norm();
        if (L < 1e-9) {
          // Skip degenerate segment
          s = 0.0;
          pt = A;
          continue;
        }
        dir = d / L;

        // We crossed into previous segment: set s at its end (B) plus leftover negative s
        // Example: if s was -0.03, we start at L - 0.03 on the previous segment.
        s = L + s;  // s is negative here
        if (s < 0.0) s = 0.0;
        if (s > L) s = L;

        pt = A + dir * s;
      }

      // Check inflated condition
      if (!isWithinUnknown(pt, thr_infl2)) return pt;
    }
  };

  // Loop through the global path and check for intersection with original unknown (NOT inflated)
  const int M = static_cast<int>(original_global_path.size());
  for (int i = 0; i < M - 1; i++) {
    Eigen::Vector3d current_gp = original_global_path[i];
    Eigen::Vector3d next_gp = original_global_path[i + 1];

    Eigen::Vector3d dir = next_gp - current_gp;
    double dist = dir.norm();
    if (dist < 1e-9) {
      // Degenerate; just continue
      continue;
    }
    dir /= dist;

    // Sample points along the line segment
    const int num_samples = static_cast<int>(dist / sample_dist);

    for (int j = 0; j <= num_samples; j++) {
      Eigen::Vector3d sample_point = current_gp + dir * (sample_dist * j);

      // Detect intersection with original unknown (same as before, but squared distance)
      if (isWithinUnknown(sample_point, thr_orig2)) {
        // Found first contact with original unknown -> now backtrack until outside inflated unknown
        const double s_hit = sample_dist * j;
        Eigen::Vector3d safe_pt = backtrackToOutsideInflated(i, s_hit);

        // Ensure we don't add duplicates
        if ((safe_pt - global_path.back()).norm() > 1e-6) global_path.push_back(safe_pt);

        return;  // Stop: this is the new last global path point
      }
    }

    // No unknown intersection on this segment; keep the next waypoint
    global_path.push_back(next_gp);
  }
}

// ----------------------------------------------------------------------------

void SANDO::computeMapSize(const Eigen::Vector3d& min_pos, const Eigen::Vector3d& max_pos) {
  // Get local_A
  RobotState local_A;
  getA(local_A);

  // Increase the effective buffer size based on the number of HGP failures.
  double dynamic_buffer = par_.map_buffer;

  // Increase the effective buffer size based on velocity.
  double dynamic_buffer_x = dynamic_buffer;
  double dynamic_buffer_y = dynamic_buffer;
  double dynamic_buffer_z = dynamic_buffer;

  // Compute the distance to the terminal goal for each axis.
  double dist_x = std::abs(min_pos[0] - max_pos[0]);
  double dist_y = std::abs(min_pos[1] - max_pos[1]);
  double dist_z = std::abs(min_pos[2] - max_pos[2]);

  // Update the map size based on the min and max positions.
  wdx_ = std::max(dist_x + 2 * dynamic_buffer_x, par_.min_wdx);
  wdy_ = std::max(dist_y + 2 * dynamic_buffer_y, par_.min_wdy);
  wdz_ = std::max(dist_z + 2 * dynamic_buffer_z, par_.min_wdz);

  // Compute the base map center as the midpoint between the min and max positions.
  map_center_ = (min_pos + max_pos) / 2.0;
}

// ----------------------------------------------------------------------------

bool SANDO::checkPointWithinMap(const Eigen::Vector3d& point) const {
  // Check if the point is within the map boundaries for each axis
  return (std::abs(point[0] - map_center_[0]) <= wdx_ / 2.0) &&
         (std::abs(point[1] - map_center_[1]) <= wdy_ / 2.0) &&
         (std::abs(point[2] - map_center_[2]) <= wdz_ / 2.0);
}

// ----------------------------------------------------------------------------

void SANDO::getStaticPushPoints(vec_Vecf<3>& static_push_points) {
  static_push_points = static_push_points_;
}

// ----------------------------------------------------------------------------

void SANDO::getLocalGlobalPath(
    vec_Vecf<3>& local_global_path, vec_Vecf<3>& local_global_path_after_push) {
  local_global_path = local_global_path_;
  local_global_path_after_push = local_global_path_after_push_;
}

// ----------------------------------------------------------------------------

void SANDO::getGlobalPath(vec_Vecf<3>& global_path) {
  mtx_global_path_.lock();
  global_path = global_path_;
  mtx_global_path_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getOriginalGlobalPath(vec_Vecf<3>& original_global_path) {
  mtx_original_global_path_.lock();
  original_global_path = original_global_path_;
  mtx_original_global_path_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getFreeGlobalPath(vec_Vecf<3>& free_global_path) {
  free_global_path = free_global_path_;
}

// ----------------------------------------------------------------------------

void SANDO::resetData() {
  final_g_ = 0.0;
  global_planning_time_ = 0.0;
  hgp_static_jps_time_ = 0.0;
  hgp_check_path_time_ = 0.0;
  hgp_dynamic_astar_time_ = 0.0;
  hgp_recover_path_time_ = 0.0;
  cvx_decomp_time_ = 0.0;
  local_traj_computation_time_ = 0.0;
  safe_paths_time_ = 0.0;
  safety_check_time_ = 0.0;
  yaw_sequence_time_ = 0.0;
  yaw_fitting_time_ = 0.0;

  poly_out_whole_.clear();
  poly_out_safe_.clear();
  goal_setpoints_.clear();
  pwp_to_share_.clear();
  optimal_yaw_sequence_.clear();
  yaw_control_points_.clear();
  yaw_knots_.clear();
  cps_.clear();
}

// ----------------------------------------------------------------------------

void SANDO::retrieveData(
    double& final_g,
    double& global_planning_time,
    double& hgp_static_jps_time,
    double& hgp_check_path_time,
    double& hgp_dynamic_astar_time,
    double& hgp_recover_path_time,
    double& cvx_decomp_time,
    double& local_traj_computatoin_time,
    double& safety_check_time,
    double& safe_paths_time,
    double& yaw_sequence_time,
    double& yaw_fitting_time,
    double& successful_factor) {
  final_g = final_g_;
  global_planning_time = global_planning_time_;
  hgp_static_jps_time = hgp_static_jps_time_;
  hgp_check_path_time = hgp_check_path_time_;
  hgp_dynamic_astar_time = hgp_dynamic_astar_time_;
  hgp_recover_path_time = hgp_recover_path_time_;
  cvx_decomp_time = cvx_decomp_time_;
  local_traj_computatoin_time = local_traj_computation_time_;
  safe_paths_time = safe_paths_time_;
  safety_check_time = safety_check_time_;
  yaw_sequence_time = yaw_sequence_time_;
  yaw_fitting_time = yaw_fitting_time_;
  successful_factor = successful_factor_;
}

// ----------------------------------------------------------------------------

void SANDO::retrievePolytopes(
    vec_E<Polyhedron<3>>& poly_out_whole, vec_E<Polyhedron<3>>& poly_out_safe) {
  poly_out_whole = poly_out_whole_;
  poly_out_safe = poly_out_safe_;
}

// ----------------------------------------------------------------------------

void SANDO::retrieveGoalSetpoints(std::vector<RobotState>& goal_setpoints) {
  goal_setpoints = goal_setpoints_;
}

// ----------------------------------------------------------------------------

void SANDO::retrieveListSubOptGoalSetpoints(
    std::vector<std::vector<RobotState>>& list_subopt_goal_setpoints) {
  list_subopt_goal_setpoints = list_subopt_goal_setpoints_;
}

// ----------------------------------------------------------------------------

void SANDO::retrieveCPs(std::vector<Eigen::Matrix<double, 3, 4>>& cps) { cps = cps_; }

// ----------------------------------------------------------------------------

std::tuple<bool, bool> SANDO::replan(double last_replaning_computation_time, double current_time) {
  /* -------------------- Housekeeping -------------------- */

  MyTimer timer_housekeeping(true);

  // Reset Data
  resetData();
  last_replan_attempted_ = false;

  // The world frame moved under the plan: start again from the state (done here, between replans,
  // so no plan in the old frame is appended afterwards)
  if (frame_reset_requested_.exchange(false)) {
    applyFrameReset();
    return std::make_tuple(false, false);
  }

  // Ackermann evasion: while an escape move is driven, do not replan; when it is done, resume
  // (heading back to the goal if the rover was parked there)
  // A back-out move (requested by a mission manager when the vehicle is stuck) is driven the same
  // way, also with evasion off
  if (par_.isAckermann() && state_initialized_) {
    processBackoutRequest(current_time);
    if (evasion_active_) {
      size_t remaining;
      {
        std::lock_guard<std::mutex> lk(mtx_plan_);
        remaining = plan_.size();
      }
      if (remaining > 1) return std::make_tuple(false, false);
      evasion_active_ = false;
      if (backout_active_) {
        backout_active_ = false;
        // (cut short when the plan check stopped it for an obstacle on the move)
        setBackoutStatus(
            plan_check_stops_ != stops_at_move_start_ ? "BACKOUT STOPPED: obstacle on the move"
                                                      : "BACKOUT DONE");
      }
      RobotState st, g_term;
      getState(st);
      getGterm(g_term);
      if (drone_status_ == DroneStatus::GOAL_REACHED && terminal_goal_initialized_ &&
          (st.pos - g_term.pos).head<2>().norm() > par_.goal_radius)
        changeDroneStatus(DroneStatus::TRAVELING);
    }
    if (par_.ackermann_evasion_enabled && checkGroundEvasion(current_time))
      return std::make_tuple(false, false);
  }

  // Check if we need to replan
  if (!checkReadyToReplan()) {
    // (no goal, e.g. after a frame reset, is not worth a message every 10 ms)
    if (terminal_goal_initialized_)
      std::cout << bold << red << "Planner is not ready to replan" << reset << std::endl;
    return std::make_tuple(false, false);
  }

  // Get states we need
  RobotState local_state, local_G_term, last_plan_state;
  getState(local_state);
  getGterm(local_G_term);
  getLastPlanState(last_plan_state);

  // Check if we need to replan based on the distance to the terminal goal
  if (!needReplan(local_state, local_G_term, last_plan_state)) return std::make_tuple(false, false);

  // Hover avoidance: check obstacles and potentially set evasion goal
  if (par_.hover_avoidance_enabled && (drone_status_ == DroneStatus::GOAL_REACHED ||
                                       drone_status_ == DroneStatus::HOVER_AVOIDING)) {
    if (!checkHoverAvoidance(current_time))
      return std::make_tuple(false, false);  // no avoidance needed, stay hovering
  }

  if (par_.debug_verbose)
    std::cout << "Housekeeping: " << timer_housekeeping.getElapsedMicros() / 1000.0 << " ms"
              << std::endl;

  /* -------------------- Global Planning -------------------- */

  last_replan_attempted_ = true;
  MyTimer timer_global(true);
  vec_Vecf<3> global_path;
  if (!generateGlobalPath(global_path, current_time, last_replaning_computation_time)) {
    if (par_.debug_verbose)
      std::cout << "Global Planning: " << timer_global.getElapsedMicros() / 1000.0 << " ms"
                << std::endl;
    return std::make_tuple(false, false);
  }
  if (par_.debug_verbose)
    std::cout << "Global Planning: " << timer_global.getElapsedMicros() / 1000.0 << " ms"
              << std::endl;

  /* -------------------- Local Trajectory Optimization -------------------- */

  MyTimer timer_local(true);
  if (!planLocalTrajectory(global_path, last_replaning_computation_time)) {
    if (par_.debug_verbose)
      std::cout << "Local Trajectory Optimization: " << timer_local.getElapsedMicros() / 1000.0
                << " ms" << std::endl;
    return std::make_tuple(false, true);
  }
  if (par_.debug_verbose)
    std::cout << "Local Trajectory Optimization: " << timer_local.getElapsedMicros() / 1000.0
              << " ms" << std::endl;

  /* -------------------- Append to Plan -------------------- */

  MyTimer timer_append(true);
  if (!appendToPlan()) {
    if (par_.debug_verbose)
      std::cout << "Append to Plan: " << timer_append.getElapsedMicros() / 1000.0 << " ms"
                << std::endl;
    return std::make_tuple(false, true);
  }
  if (par_.debug_verbose)
    std::cout << "Append to Plan: " << timer_append.getElapsedMicros() / 1000.0 << " ms"
              << std::endl;

  /* -------------------- Final Housekeeping -------------------- */

  MyTimer timer_final(true);

  if (par_.debug_verbose)
    printf("\033[1;32mReplanning succeeded (factor=%.2f)\033[0m\n", successful_factor_);

  // Reset the replanning failure count
  replanning_failure_count_ = 0;
  if (par_.debug_verbose)
    std::cout << "Final Housekeeping: " << timer_final.getElapsedMicros() / 1000.0 << " ms"
              << std::endl;

  return std::make_tuple(true, true);
}

// ----------------------------------------------------------------------------

bool SANDO::generateGlobalPath(
    vec_Vecf<3>& global_path, double current_time, double last_replaning_computation_time) {
  // Get G and G_term
  RobotState local_G, local_G_term;
  getG(local_G);
  getGterm(local_G_term);

  // Declare local variables
  RobotState local_A;
  double A_time;

  // Find A and A_time
  if (!findAandAtime(local_A, A_time, current_time, last_replaning_computation_time)) {
    replanning_failure_count_++;
    return false;
  }

  // Set A and A_time
  setA(local_A);
  setA_time(A_time);

  // Compute G
  computeG(local_A, local_G_term, par_.horizon);

  // Update Map
  if (par_.sim_env == "fake_sim" || par_.sim_env == "rviz_only") {
    updateOccupancyMap(current_time);
  } else {
    updateMap(current_time);
  }

  // Set up the HGP planner (since updateVmax() needs to be called after setupHGPPlanner, we use
  // v_max_ from the last replan)
  hgp_manager_.setupHGPPlanner(
      par_.global_planner, par_.global_planner_verbose, map_res_, v_max_, par_.a_max, par_.j_max,
      par_.hgp_timeout_duration_ms, par_.max_num_expansion, par_.w_unknown, par_.w_align,
      par_.decay_len_cells, par_.w_side, par_.los_cells, par_.min_len, par_.min_turn);

  // Free start and goal if necessary
  if (par_.use_free_start) hgp_manager_.freeStart(local_A.pos, par_.free_start_factor);
  if (par_.use_free_goal) hgp_manager_.freeGoal(local_G.pos, par_.free_goal_factor);

  // Debug
  if (par_.debug_verbose) std::cout << "Solving HGP" << std::endl;

  // if using ground robot, we fix the z
  if (par_.vehicle_type != "uav") {
    local_A.pos[2] = par_.ground_plane_z;
    local_G.pos[2] = par_.ground_plane_z;
  }

  // 1) Build a direction hint from the *previous* global path
  vec_Vecf<3> prev_global;
  getGlobalPath(prev_global);  // last successful global path

  Eigen::Vector3d dir_hint = (local_G.pos - local_A.pos).normalized();
  if (prev_global.size() >= 2) {
    Eigen::Vector3d s0 = prev_global[0];
    Eigen::Vector3d s1 = prev_global[1];
    Eigen::Vector3d seg = s1 - s0;
    if (seg.norm() > 1e-8) {
      dir_hint = seg.normalized();
    }
  } else {
    dir_hint = local_G.pos - local_A.pos;
    if (dir_hint.norm() > 1e-8) dir_hint.normalize();
  }

  // Keep ground robots planar
  if (par_.vehicle_type != "uav") dir_hint[2] = 0.0;

  // 2) Use this as the "start_vel" argument (magnitude doesn't matter; we use the direction)
  Vec3f start_dir_hint(dir_hint.x(), dir_hint.y(), dir_hint.z());

  // Solve HGP
  vec_Vecf<3> raw_global_path;
  const bool use_hybrid_astar =
      par_.isAckermann() && par_.ackermann_global_planner == "hybrid_astar";
  ackermann_leg_.clear();
  ackermann_leg_reverse_ = false;
  if (use_hybrid_astar) {
    if (!planHybridAStar(local_A, local_G, global_path)) {
      hgp_failure_count_++;
      replanning_failure_count_++;
      return false;
    }
    raw_global_path = global_path;
  } else if (!hgp_manager_.solveHGP(
          local_A.pos, start_dir_hint, local_G.pos, final_g_, par_.global_planner_heuristic_weight,
          A_time, global_path, raw_global_path)) {
    if (par_.debug_verbose)
      std::cout << bold << red << "HGP did not find a solution" << reset << std::endl;
    hgp_failure_count_++;
    replanning_failure_count_++;
    return false;
  }

  // Log replan details to file (only when debug_verbose is enabled)
  if (par_.debug_verbose) {
    static const std::string path = "/tmp/sando_goal_log.txt";
    std::ofstream f(path, std::ios::app);
    if (f.is_open()) {
      static auto t0 = std::chrono::steady_clock::now();
      double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      f << std::fixed << std::setprecision(3) << "[" << t << "s] REPLAN #" << num_replanning_
        << "\n"
        << "  A:          (" << local_A.pos.x() << ", " << local_A.pos.y() << ", "
        << local_A.pos.z() << ")\n"
        << "  G:          (" << local_G.pos.x() << ", " << local_G.pos.y() << ", "
        << local_G.pos.z() << ")\n"
        << "  G_term:     (" << local_G_term.pos.x() << ", " << local_G_term.pos.y() << ", "
        << local_G_term.pos.z() << ")\n"
        << "  dir_hint:   (" << dir_hint.x() << ", " << dir_hint.y() << ", " << dir_hint.z()
        << ")\n"
        << "  global_path (" << global_path.size() << " pts):";
      for (size_t i = 0; i < std::min(global_path.size(), (size_t)5); i++)
        f << " (" << global_path[i][0] << "," << global_path[i][1] << "," << global_path[i][2]
          << ")";
      if (global_path.size() > 5) f << " ...";
      f << "\n\n";
      f.close();
    }
  }

  // use this for map resizing
  mtx_global_path_.lock();
  global_path_ = global_path;
  mtx_global_path_.unlock();

  // For visualization
  mtx_original_global_path_.lock();
  original_global_path_ = raw_global_path;
  mtx_original_global_path_.unlock();

  // Make sure global path does not exceed (num_P + 1)
  if (global_path.size() > par_.num_P + 1) {
    // Trim the global path
    global_path.resize(par_.num_P + 1);
  }

  // Find global path with safe sub goal
  findSafeSubGoal(global_path);

  // Debug
  if (par_.debug_verbose) std::cout << "global_path.size(): " << global_path.size() << std::endl;

  // Get computation time
  hgp_manager_.getComputationTime(
      global_planning_time_, hgp_static_jps_time_, hgp_check_path_time_, hgp_dynamic_astar_time_,
      hgp_recover_path_time_);
  if (use_hybrid_astar) global_planning_time_ = hybrid_astar_time_ms_;

  return true;
}

// ----------------------------------------------------------------------------

bool SANDO::planLocalTrajectory(vec_Vecf<3>& global_path, double last_replaning_computation_time) {
  // Get local_A, local_G and A_time
  RobotState local_A, local_G, local_E;
  double A_time;
  getA(local_A);
  getG(local_G);
  getA_time(A_time);

  // If the global path has exactly 2 points, subdivide the longest segment
  // by inserting midpoints until we reach at least 3 points.
  while (global_path.size() == 2) {
    // Find the midpoint of the single segment
    Eigen::Vector3d mid = (global_path[0] + global_path[1]) / 2.0;
    global_path.insert(global_path.begin() + 1, mid);
  }

  // If the global path's size is still < 3, we cannot proceed
  if (global_path.empty() || global_path.size() < 3) {
    replanning_failure_count_++;
    return false;
  }

  // Initialize flag
  bool optimization_succeeded = false;

  // Set local_E
  if (drone_status_ == DroneStatus::GOAL_REACHED || drone_status_ == DroneStatus::GOAL_SEEN ||
      drone_status_ == DroneStatus::HOVER_AVOIDING)
    local_E = local_G;
  else
    local_E.pos = global_path.back();

  // if using ground robot, we fix the z
  if (par_.vehicle_type != "uav") {
    local_A.pos[2] = par_.ground_plane_z;
    local_E.pos[2] = par_.ground_plane_z;
  }

  // Ackermann: planar initial/final states (the solver keeps z at the plane) and the heading of
  // each segment for the heading-cone constraints
  if (par_.isAckermann()) {
    local_A.vel[2] = local_A.accel[2] = local_A.jerk[2] = 0.0;
    // A plan-check stop can brake harder than a_max; the solvers fix A's acceleration and bound
    // it by a_max, so from such an A every attempt would fail: start within the bound
    Eigen::Vector3d& a0 = local_A.accel;
    const double am = par_.a_max;
    if (par_.dynamic_constraint_type == "L2") {
      if (a0.norm() > am) a0 *= am / a0.norm();
    } else if (par_.dynamic_constraint_type == "L1") {
      if (a0.lpNorm<1>() > am) a0 *= am / a0.lpNorm<1>();
    } else {
      for (int i = 0; i < 3; ++i) a0[i] = std::clamp(a0[i], -am, am);
    }
    local_E.vel[2] = local_E.accel[2] = local_E.jerk[2] = 0.0;
    heading_refs_ = computeHeadingReferences(local_A, global_path);
    planned_leg_reverse_ = ackermann_leg_reverse_;
    planned_leg_start_yaw_ = local_A.yaw;
  }

  /*
   * Parallelized Local Trajectory Optimization
   */

  // Reset whole trajectory planners to nominal state
  for (auto& solver : whole_traj_solver_ptrs_) solver->resetToNominalState();

  // Get the base map vector
  vec_Vec3f base_map;
  if (par_.sim_env == "gazebo" || par_.sim_env == "hardware") {
    hgp_manager_.getVecUnknownOccupied(base_map);
  } else if (par_.sim_env == "fake_sim") {
    hgp_manager_.getVecOccupied(base_map);
  }

  // Filter out floor voxels at z_min from base_map before corridor decomposition.
  // The floor is already enforced by the solver's z_min constraint and the
  // ellipsoid decomp's set_z_min_and_max(). Including floor voxels in the obstacle
  // set causes the ellipsoid to shrink in all axes (ellipsoidal coupling), producing
  // unnecessarily skinny corridors.
  {
    const float z_floor_thresh = static_cast<float>(par_.z_min) + static_cast<float>(par_.res);
    const size_t before = base_map.size();
    base_map.erase(
        std::remove_if(
            base_map.begin(), base_map.end(),
            [z_floor_thresh](const Vec3f& pt) { return pt.z() <= z_floor_thresh; }),
        base_map.end());
    if (par_.debug_verbose && base_map.size() != before)
      std::cout << "[replan] Filtered " << (before - base_map.size())
                << " floor voxels (z<=" << z_floor_thresh << ") from base_map" << std::endl;
  }

  // Get obst_pos and obst_bbox
  vec_Vecf<3> obst_pos;
  vec_Vecf<3> obst_bbox;
  {
    std::lock_guard<std::mutex> lk(mtx_obst_pos_);
    obst_pos = obst_pos_;
    obst_bbox = obst_bbox_;
  }
  // Compute an initial dt for the local trajectory optimization
  whole_traj_solver_ptrs_[0]->setX0(local_A);
  whole_traj_solver_ptrs_[0]->setXf(local_E);
  double initial_dt = whole_traj_solver_ptrs_[0]->getInitialDt();

  // Compute sub goal vector once
  std::vector<double> sub_goal;
  sub_goal.push_back(local_G.pos[0]);
  sub_goal.push_back(local_G.pos[1]);
  sub_goal.push_back(local_G.pos[2]);

  // Unknown space boundary of base_map: the same for every decomposition of this replan
  const auto unknown_boundary = hgp_manager_.extractUnknownBoundary(base_map);

  // Pre-compute convex decomposition if environment is static or dynamic_worst_case
  std::vector<LinearConstraint3D> shared_spatial_constraints;
  vec_E<Polyhedron<3>> shared_spatial_poly_out;
  bool use_precomputed_constraints =
      (par_.environment_assumption == "static" ||
       par_.environment_assumption == "dynamic_worst_case");

  if (use_precomputed_constraints) {
    const size_t P = (global_path.size() >= 2) ? (global_path.size() - 1) : 0;

    std::vector<double> seg_end_times;
    if (par_.environment_assumption == "dynamic_worst_case") {
      // Worst-case inflation: set ALL segment end times to the maximum possible time horizon
      // across all factor threads. This inflates every obstacle by obst_max_vel * max_time,
      // producing the most conservative corridors (ablation baseline).
      const double max_time_horizon =
          static_cast<double>(par_.num_N) * initial_dt * factors_.back();
      seg_end_times.assign(P, max_time_horizon);
    } else {
      // Static environment: compute seg_end_times based on worst-case trajectory time per spatial
      // segment
      seg_end_times = computeWorstSegEndTimesPoly(initial_dt, factors_[0], P);
    }

    // Run spatial convex decomposition once before threading
    if (!hgp_manager_.cvxEllipsoidDecomp(
            ellip_workers_[0], global_path, base_map, obst_pos, obst_bbox, seg_end_times,
            shared_spatial_constraints, shared_spatial_poly_out, unknown_boundary)) {
      std::cout << bold << red
                << "Precomputed spatial convex decomposition failed for static environment" << reset
                << std::endl;
      return false;
    }

    // Save the whole polytopes for visualization (available even if local traj optimization fails)
    poly_out_whole_ = shared_spatial_poly_out;
  }

  // Shared flag: when one attempt succeeds, the others abort at their next check
  auto any_thread_succeeded = std::make_shared<std::atomic<bool>>(false);

  using AttemptResult = std::tuple<bool, double, double, double, vec_E<Polyhedron<3>>>;
  const size_t num_factors = factors_.size();

  // Completion record of this replan's attempts: the pool threads report into it and this thread
  // sleeps on the condition variable until the next attempt finishes (no polling)
  struct Round {
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<AttemptResult> results;
    std::deque<size_t> finished;  // attempt indices in completion order, not yet handled
    size_t num_done = 0;
  };
  auto round = std::make_shared<Round>();
  round->results.resize(num_factors);

  // Persistent threads, one per attempt up to the number of physical cores: attempts sharing a
  // core through hyperthreading slow each other down more than queueing the extra ones does
  // (6-core i7, medium dynamic demos: replans 14 vs 15.4 ms for the drone, 11.6-14.7 vs
  // 15.9-22.6 ms for the rover with 6 threads instead of 9)
  if (!attempt_pool_) {
    attempt_pool_ = std::make_unique<sando::WorkerPool>(
        std::min<size_t>(sando::physicalCoreCount(), std::max<size_t>(num_factors, 1)));
    std::cout << "Trajectory attempts: " << num_factors << " per replan on "
              << attempt_pool_->size() << " threads" << std::endl;
  }

  // Start order: from the middle of the factor window (around the last successful factor)
  // outward, so when there are more attempts than threads the likeliest start first
  std::vector<size_t> order;
  order.reserve(num_factors);
  for (size_t k = 0; k < num_factors; ++k) {
    const size_t mid = num_factors / 2;
    const size_t off = (k + 1) / 2;
    const size_t idx = (k % 2 == 1) ? mid - off : mid + off;
    if (idx < num_factors) order.push_back(idx);
  }
  for (size_t idx = 0; idx < num_factors; ++idx)  // indices the alternation ran past
    if (std::find(order.begin(), order.end(), idx) == order.end()) order.push_back(idx);

  // Time the parallel optimization section
  auto parallel_opt_start = std::chrono::steady_clock::now();

  for (const size_t i : order) {
    const double factor = factors_[i];  // corresponding factor for solver i

    // The attempts reference this stack frame (paths, maps, obstacles): every submitted attempt
    // is waited for below before returning
    attempt_pool_->submit([this, i, factor, &global_path, local_A, local_E, sub_goal, A_time,
                           initial_dt, &obst_pos, &obst_bbox, &base_map, &unknown_boundary,
                           use_precomputed_constraints, &shared_spatial_constraints,
                           &shared_spatial_poly_out, any_thread_succeeded, round]() {
      AttemptResult res{false, 0.0, 0.0, factor, vec_E<Polyhedron<3>>{}};
      try {
        // Skip when another attempt already found a solution
        if (!any_thread_succeeded->load(std::memory_order_relaxed)) {
          double thread_gurobi_time = 0.0;
          double thread_convx_decomp_time = 0.0;
          vec_E<Polyhedron<3>> thread_poly_out_safe;

          // Per-worker decomp util (no sharing across worker index)
          EllipsoidDecomp3D& ellip = this->ellip_workers_[i];

          const bool result = generateLocalTrajectory(
              ellip, global_path, local_A, local_E, sub_goal, A_time, thread_gurobi_time,
              thread_convx_decomp_time, whole_traj_solver_ptrs_[i], factor, initial_dt, obst_pos,
              obst_bbox,
              base_map,  // base_uo snapshot
              thread_poly_out_safe,
              use_precomputed_constraints ? &shared_spatial_constraints : nullptr,
              use_precomputed_constraints ? &shared_spatial_poly_out : nullptr, unknown_boundary,
              any_thread_succeeded.get());

          // Signal other attempts to stop
          if (result) any_thread_succeeded->store(true, std::memory_order_relaxed);

          res = AttemptResult{
              result, thread_gurobi_time, thread_convx_decomp_time, factor,
              std::move(thread_poly_out_safe)};
        }
      } catch (const std::exception& ex) {
        std::cerr << "Exception in trajectory attempt with factor " << factor << ": " << ex.what()
                  << std::endl;
      } catch (...) {
        std::cerr << "Unknown exception in trajectory attempt with factor " << factor
                  << std::endl;
      }

      {
        std::lock_guard<std::mutex> lk(round->mtx);
        round->results[i] = std::move(res);
        round->finished.push_back(i);
        ++round->num_done;
      }
      round->cv.notify_one();
    });
  }

  // Handle the attempts as they finish: the first success stops the others
  std::vector<bool> vec_optimization_succeeded;
  std::vector<std::vector<RobotState>> vec_goal_setpoints;
  std::vector<PieceWisePol> vec_pwp_to_share;
  std::vector<std::vector<Eigen::Matrix<double, 3, 4>>> vec_cps;
  std::vector<double> vec_gurobi_times;
  std::vector<double> vec_convx_decomp_times;
  std::vector<vec_E<Polyhedron<3>>> vec_poly_out_safe;

  vec_optimization_succeeded.resize(num_factors, false);
  vec_goal_setpoints.resize(num_factors);
  vec_pwp_to_share.resize(num_factors);
  vec_cps.resize(num_factors);
  vec_gurobi_times.resize(num_factors, 0.0);
  vec_convx_decomp_times.resize(num_factors, 0.0);
  vec_poly_out_safe.resize(num_factors);

  int winner_index = -1;
  size_t num_handled = 0;

  while (num_handled < num_factors && winner_index < 0) {
    size_t i;
    {
      std::unique_lock<std::mutex> lk(round->mtx);
      round->cv.wait(lk, [&] { return !round->finished.empty(); });
      i = round->finished.front();
      round->finished.pop_front();
    }
    ++num_handled;

    auto& [result, thread_gurobi_time, thread_convx_decomp_time, thread_factor,
           thread_poly_out_safe] = round->results[i];

    // Save polytopes for visualization even if the optimizer failed
    if (poly_out_safe_.empty() && !thread_poly_out_safe.empty())
      poly_out_safe_ = thread_poly_out_safe;

    if (!result) continue;

    // First success: stop all other solvers
    for (size_t j = 0; j < num_factors; ++j) {
      if (j == i) continue;
      try {
        whole_traj_solver_ptrs_[j]->stopExecution();
      } catch (const std::exception& e) {
        std::cout << "it's likely that the solver has gurobi error and already released the "
                     "gurobi environment"
                  << std::endl;
        std::cerr << e.what() << '\n';
      }
    }

    // Get results from the successful solver
    whole_traj_solver_ptrs_[i]->fillGoalSetPoints();
    whole_traj_solver_ptrs_[i]->getGoalSetpoints(vec_goal_setpoints[i]);
    whole_traj_solver_ptrs_[i]->getPieceWisePol(vec_pwp_to_share[i]);
    whole_traj_solver_ptrs_[i]->getControlPoints(vec_cps[i]);  // Bezier control points
    vec_gurobi_times[i] = thread_gurobi_time;
    vec_convx_decomp_times[i] = thread_convx_decomp_time;
    vec_poly_out_safe[i] = thread_poly_out_safe;
    vec_optimization_succeeded[i] = true;
    winner_index = static_cast<int>(i);
  }

  // Wait for the attempts still running (they stop at their next check) before their solvers and
  // this frame's data are reused
  {
    std::unique_lock<std::mutex> lk(round->mtx);
    round->cv.wait(lk, [&] { return round->num_done == num_factors; });
  }

  // Measure wall-clock time for the parallel optimization only
  auto parallel_opt_end = std::chrono::steady_clock::now();
  double parallel_opt_ms =
      std::chrono::duration<double, std::milli>(parallel_opt_end - parallel_opt_start).count();

  // Find the first successful optimization
  int successful_index = -1;
  for (size_t i = 0; i < vec_optimization_succeeded.size(); ++i) {
    if (vec_optimization_succeeded[i]) {
      optimization_succeeded = true;
      goal_setpoints_ = vec_goal_setpoints[i];
      pwp_to_share_ = vec_pwp_to_share[i];
      cps_ = vec_cps[i];
      local_traj_computation_time_ = parallel_opt_ms;
      cvx_decomp_time_ = vec_convx_decomp_times[i];
      successful_factor_ = factors_[i];
      poly_out_safe_ = vec_poly_out_safe[i];
      successful_index = i;
      break;  // Exit the loop after the first success
    }
  }

  if (optimization_succeeded) {
    // update list_subopt_goal_setpoints_ (vec_goal_setpoints without the successful one)
    list_subopt_goal_setpoints_.clear();
    list_subopt_goal_setpoints_.reserve(vec_goal_setpoints.size() - 1);
    for (size_t i = 0; i < vec_goal_setpoints.size(); ++i) {
      if (i != successful_index && !vec_goal_setpoints[i].empty()) {
        list_subopt_goal_setpoints_.push_back(std::move(vec_goal_setpoints[i]));
      }
    }

    // update the factors_ vector
    if (par_.use_dynamic_factor) {
      // Save the successful factor BEFORE clearing
      double successful_factor = factors_[successful_index];

      // clear factors_ first
      factors_.clear();
      factors_.reserve(num_dynamic_factors_);

      // Set the successful factor to be the mean of k-radius factors
      for (int i = 0; i < num_dynamic_factors_; i++) {
        double factor =
            successful_factor - par_.dynamic_factor_k_radius + i * par_.factor_constant_step_size;
        if (factor >= par_.factor_initial && factor <= par_.factor_final)
          factors_.push_back(factor);
      }

      if (!dynamic_factor_inital_sucess_) dynamic_factor_inital_sucess_ = true;
    }
  } else {
    // if the optimization failed, we increase the factors_ for next replanning
    if (par_.use_dynamic_factor) {
      // compute current mean of the factor window
      double current_mean = 0.0;
      for (size_t i = 0; i < factors_.size(); i++) current_mean += factors_[i];
      current_mean /= static_cast<double>(factors_.size());

      if (current_mean + par_.factor_constant_step_size > par_.factor_final) {
        // reset factors back to the initial window
        factors_.clear();
        factors_.reserve(num_dynamic_factors_);
        for (int i = 0; i < num_dynamic_factors_; i++) {
          double factor = par_.dynamic_factor_initial_mean - par_.dynamic_factor_k_radius +
                          i * par_.factor_constant_step_size;
          if (factor >= par_.factor_initial && factor <= par_.factor_final)
            factors_.push_back(factor);
        }
      } else {
        // shift all the factors in factors_ by factor_constant_step_size
        for (size_t i = 0; i < factors_.size(); i++) {
          factors_[i] = factors_[i] + par_.factor_constant_step_size;
        }
        // remove any factors that exceed factor_final
        factors_.erase(
            std::remove_if(
                factors_.begin(), factors_.end(),
                [this](double f) { return f > par_.factor_final; }),
            factors_.end());
      }
    }
  }

  return optimization_succeeded;
}

// ----------------------------------------------------------------------------

void SANDO::getPieceWisePol(PieceWisePol& pwp) { pwp = pwp_to_share_; }

// ----------------------------------------------------------------------------

std::vector<double> SANDO::computeWorstSegEndTimesPoly(
    double initial_dt, double factor, size_t num_seg) {
  std::vector<double> seg_end_times;
  seg_end_times.reserve(num_seg);

  if (num_seg == 0) return seg_end_times;

  const int P = std::max(0, par_.num_P);
  if (P <= 0) {
    // Fallback: still produce valid per-segment times
    const double dt = initial_dt * factor;
    double t_acc = 0.0;
    for (size_t i = 0; i < num_seg; ++i) {
      t_acc += dt;
      seg_end_times.push_back(t_acc);
    }
    return seg_end_times;
  }

  // Assign segments to polytopes under your rule, but using num_seg (NOT par_.num_N-1).
  // Number of last polytopes that can be guaranteed 1 segment:
  const int max_last_ones = P - 1;
  const int min_one = std::min<int>(max_last_ones, static_cast<int>(num_seg));

  std::vector<int> segments_per_poly(P, 0);

  // Last min_one polytopes get 1 segment each
  for (int k = 0; k < min_one; ++k) {
    const int p = (P - 1) - k;
    segments_per_poly[p] = 1;
  }

  // First polytope gets the remainder
  const int assigned_to_last = min_one;
  const int first_segments = static_cast<int>(num_seg) - assigned_to_last;
  if (first_segments > 0) segments_per_poly[0] += first_segments;

  // Convert to per-segment cumulative end times
  const double dt = initial_dt * factor;
  double t_acc = 0.0;

  size_t produced = 0;
  for (int p = 0; p < P && produced < num_seg; ++p) {
    const int k = segments_per_poly[p];
    for (int s = 0; s < k && produced < num_seg; ++s) {
      t_acc += dt;
      seg_end_times.push_back(t_acc);
      ++produced;
    }
  }

  // Safety fallback: if anything went odd, pad to length num_seg
  while (seg_end_times.size() < num_seg) {
    t_acc += dt;
    seg_end_times.push_back(t_acc);
  }

  return seg_end_times;
}

// ----------------------------------------------------------------------------

bool SANDO::generateLocalTrajectory(
    EllipsoidDecomp3D& ellip,
    const vec_Vecf<3>& global_path,
    const RobotState& local_A,
    const RobotState& local_E,
    const std::vector<double>& sub_goal,
    double A_time,
    double& gurobi_computation_time,
    double& cvx_decomp_time,
    std::shared_ptr<SandoSolver>& whole_traj_solver_ptr,
    double factor,
    double initial_dt,
    const vec_Vecf<3>& obst_pos,
    const vec_Vecf<3>& obst_bbox,
    const vec_Vec3f& base_uo,
    vec_E<Polyhedron<3>>& poly_out_safe,
    const std::vector<LinearConstraint3D>* precomputed_spatial_constraints,
    const vec_E<Polyhedron<3>>* precomputed_spatial_poly_out,
    std::shared_ptr<const HGPManager::UnknownBoundary> unknown_boundary,
    const std::atomic<bool>* cancel) {
  // P: spatial corridor pieces (global segments)
  const size_t P = (global_path.size() >= 2) ? (global_path.size() - 1) : 0;
  if (P == 0) return false;

  // N: local trajectory segments (time layers)
  const size_t N = static_cast<size_t>(par_.num_N);
  if (N == 0) return false;

  // Local time layers: end time of local segment n
  // NOTE: this matches your solver's uniform dt assumption (dt = initial_dt * factor).
  const double dt_layer = initial_dt * factor;
  std::vector<double> time_end_times;
  time_end_times.reserve(N);
  for (size_t n = 0; n < N; ++n)
    time_end_times.push_back((static_cast<double>(n) + 1.0) * dt_layer);

  // Timer for computing the safe corridor
  MyTimer cvx_decomp_timer(true);

  // Check if we have precomputed spatial constraints (static environment)
  bool use_spatial_only =
      (precomputed_spatial_constraints != nullptr && precomputed_spatial_poly_out != nullptr);

  // Declare constraints outside if block so they're available for solver setup
  std::vector<std::vector<LinearConstraint3D>> l_constraints_by_time;
  std::vector<vec_E<Polyhedron<3>>> poly_out_by_time;  // [N][P]

  if (use_spatial_only) {
    // Static environment: use precomputed spatial-only constraints
    // Copy the spatial polytopes for visualization
    poly_out_safe = *precomputed_spatial_poly_out;
    cvx_decomp_time = 0.0;  // No decomposition time since we're using precomputed
  } else {
    // Dynamic environment: compute time-layered constraints for this thread
    if (!hgp_manager_.cvxEllipsoidDecompTimeLayered(
            ellip, global_path, base_uo, obst_pos, obst_bbox, time_end_times, l_constraints_by_time,
            poly_out_by_time, unknown_boundary, cancel)) {
      poly_out_safe.clear();
      return false;
    }

    cvx_decomp_time = cvx_decomp_timer.getElapsedMicros() / 1000.0;

    // Build poly_out_safe from all time layers for visualization
    poly_out_safe.clear();
    poly_out_safe.reserve(N * P);
    for (size_t n = 0; n < N; ++n) {
      for (size_t p = 0; p < P; ++p) {
        poly_out_safe.emplace_back(poly_out_by_time[n][p]);
      }
    }
  }

  // Another attempt already succeeded during the decomposition
  if (cancel && cancel->load(std::memory_order_relaxed)) return false;

  // Initialize the solver.
  whole_traj_solver_ptr->setX0(local_A);  // Initial condition
  whole_traj_solver_ptr->setXf(local_E);  // Final condition

  // Set polytopes based on environment type
  if (use_spatial_only) {
    // Static environment: use spatial-only polytopes
    whole_traj_solver_ptr->setPolytopes(*precomputed_spatial_constraints);
  } else {
    // Dynamic environment: use time-layered polytopes
    whole_traj_solver_ptr->setPolytopesTimeLayered(l_constraints_by_time);
  }
  whole_traj_solver_ptr->setT0(A_time);             // Initial time (kept as-is)
  whole_traj_solver_ptr->setInitialDt(initial_dt);  // Initial dt
  if (par_.isAckermann()) whole_traj_solver_ptr->setHeadingReference(heading_refs_);

  // Solve the optimization problem.
  bool gurobi_error_detected = false;
  bool gurobi_result = whole_traj_solver_ptr->generateNewTrajectory(
      gurobi_error_detected, gurobi_computation_time, factor);

  // If a Gurobi error occurred, reset the solver and return.
  if (gurobi_error_detected) {
    whole_traj_solver_ptr = createTrajSolver(par_.solver);
    whole_traj_solver_ptr->initializeSolver(par_);
    return false;
  }

  // If no solution is found, return.
  if (!gurobi_result) {
    return false;
  }

  // Ackermann: the heading cone and lateral acceleration bound the curvature only conservatively
  // at speed; reject trajectories that turn tighter than the steering allows
  if (par_.isAckermann() && !trajectoryCurvatureFeasible(whole_traj_solver_ptr)) return false;

  return true;
}

// ----------------------------------------------------------------------------

pcl::PointCloud<pcl::PointXYZ>::ConstPtr SANDO::toPlanningBand(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud) const {
  if (!par_.isAckermann() || !cloud) return cloud;
  const double res = par_.res;
  const int layers = std::max(1, static_cast<int>(std::ceil((par_.z_max - par_.z_min) / res)));
  pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>());
  out->header = cloud->header;
  std::unordered_set<int64_t> cells;  // one column per map cell
  for (const auto& pt : cloud->points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || pt.z < par_.z_min || pt.z > par_.z_max)
      continue;
    const int64_t ix = static_cast<int64_t>(std::floor(pt.x / res));
    const int64_t iy = static_cast<int64_t>(std::floor(pt.y / res));
    if (!cells.insert((ix << 32) ^ (iy & 0xffffffff)).second) continue;
    for (int l = 0; l < layers; ++l)
      out->points.emplace_back(pt.x, pt.y, static_cast<float>(par_.z_min + (l + 0.5) * res));
  }
  out->width = out->points.size();
  out->height = 1;
  out->is_dense = true;
  return out;
}

bool SANDO::obstacleToPlanningBand(Eigen::Vector3d& pos, Eigen::Vector3d& bbox) const {
  // Reaches the band when its vertical extent overlaps it (with a margin)
  if (pos.z() - bbox.z() / 2.0 > par_.z_max + 0.25 || pos.z() + bbox.z() / 2.0 < par_.z_min - 0.25)
    return false;
  pos.z() = par_.ground_plane_z;
  bbox.z() = std::max(bbox.z(), par_.z_max - par_.z_min);
  return true;
}

double SANDO::headingAtPlanIndex(int idx) const {
  if (plan_.empty()) return previous_yaw_;
  return plan_[std::clamp(idx, 0, static_cast<int>(plan_.size()) - 1)].yaw;
}

void SANDO::annotateAckermannHeadings(std::vector<RobotState>& setpoints) const {
  double heading = planned_leg_start_yaw_;
  for (auto& sp : setpoints) {
    const double vx = sp.vel[0], vy = sp.vel[1], v2 = vx * vx + vy * vy;
    if (v2 > 0.05 * 0.05) {
      heading = std::atan2(vy, vx) + (planned_leg_reverse_ ? M_PI : 0.0);
      sando_utils::angle_wrap(heading);
      sp.dyaw = (vx * sp.accel[1] - vy * sp.accel[0]) / v2;
    } else {
      sp.dyaw = 0.0;
    }
    sp.yaw = heading;
  }
}

sando::HybridAStarMap SANDO::makePlanarMap(const std::shared_ptr<sando::VoxelMapUtil>& mu) const {
  sando::HybridAStarMap map;
  const double z = par_.ground_plane_z;
  const Vecf<3> origin = mu->getOrigin();
  const Veci<3> dim = mu->getDim();
  map.x_min = origin.x();
  map.y_min = origin.y();
  map.res = mu->getRes();
  map.nx = dim.x();
  map.ny = dim.y();
  map.occupied = [mu, z](double x, double y) { return mu->isOccupied(Vecf<3>(x, y, z)); };
  map.unknown = [mu, z](double x, double y) { return mu->isUnknown(Vecf<3>(x, y, z)); };
  return map;
}

double SANDO::evasionClearance(
    double x, double y, double t_abs, const std::vector<std::shared_ptr<DynTraj>>& trajs) const {
  const double r = 0.5 * std::hypot(par_.ackermann_footprint[0], par_.ackermann_footprint[1]);
  double best = 1e9;
  for (const auto& tr : trajs) {
    if (!tr) continue;
    Eigen::Vector3d q = tr->eval(t_abs), b = tr->bbox;
    if (!std::isfinite(q.x()) || !std::isfinite(q.y()) || !std::isfinite(q.z())) continue;
    if (!obstacleToPlanningBand(q, b)) continue;  // passes above or below the rover
    const double dx = std::max(std::fabs(x - q.x()) - tr->bbox.x() / 2.0, 0.0);
    const double dy = std::max(std::fabs(y - q.y()) - tr->bbox.y() / 2.0, 0.0);
    best = std::min(best, std::hypot(dx, dy) - r);
  }
  return best;
}

bool SANDO::checkGroundEvasion(double current_time) {
  RobotState st, front;
  getState(st);
  {
    std::lock_guard<std::mutex> lk(mtx_plan_);
    if (plan_.empty()) return false;
    front = plan_.front();
  }
  // Only when stopped or slow: moving, the regular replanning handles obstacles
  if (std::hypot(st.vel[0], st.vel[1]) > 0.3 || std::hypot(front.vel[0], front.vel[1]) > 0.3)
    return false;
  std::vector<std::shared_ptr<DynTraj>> trajs;
  getTrajs(trajs);
  if (trajs.empty()) return false;

  const double H = par_.ackermann_evasion_horizon, dt = 0.1;
  double stay = 1e9;
  for (double t = 0.0; t <= H + 1e-9; t += dt)
    stay = std::min(stay, evasionClearance(st.pos[0], st.pos[1], current_time + t, trajs));
  if (stay >= par_.ackermann_evasion_margin) return false;

  auto mu = hgp_manager_.getPlanningMapUtil();
  if (!mu) mu = hgp_manager_.getMapUtilSharedPtr();
  if (!mu) return false;
  const sando::HybridAStarMap map = makePlanarMap(mu);
  sando::HybridAStarConfig cfg;
  cfg.wheelbase = par_.ackermann_wheelbase;
  cfg.max_steer = par_.ackermann_max_steering_deg * M_PI / 180.0;
  cfg.length = par_.ackermann_footprint[0];
  cfg.width = par_.ackermann_footprint[1];
  const sando::HybridAStar checker(cfg);

  const double L = par_.ackermann_wheelbase;
  const ArcMove arc = arcMoveFrom(st, par_.a_max, par_.v_max);
  double best_score = stay + 0.15;  // must clearly beat staying
  int best_dir = 0;
  double best_kappa = 0.0, best_S = 0.0;
  const double max_kappa = std::tan(cfg.max_steer) / L;
  for (int dir : {1, -1}) {
    if (dir < 0 && !par_.ackermann_allow_reverse) continue;
    for (double f : {0.0, 0.5, -0.5, 1.0, -1.0}) {
      const double kappa = f * max_kappa;
      for (double S : {1.5, 3.0}) {
        // Static obstacles: footprint along the move
        bool free = true;
        for (double s = 0.1; s <= S + 1e-9 && free; s += 0.1) {
          double x, y, yaw;
          arc.poseAt(s, dir, kappa, x, y, yaw);
          free = checker.footprintFree(map, x, y, yaw);
        }
        if (!free) continue;
        // Moving obstacles: predicted clearance while driving it and after stopping
        const ArcMove::Profile prof = arc.profile(S);
        double clearance = 1e9;
        for (double t = 0.0; t <= std::max(H, prof.T + 1.0) + 1e-9; t += dt) {
          double s, v, a, x, y, yaw;
          arc.profileAt(prof, t, s, v, a);
          arc.poseAt(s, dir, kappa, x, y, yaw);
          clearance = std::min(clearance, evasionClearance(x, y, current_time + t, trajs));
        }
        // Prefer forward and shorter moves when about equal
        const double score = clearance - (dir < 0 ? 0.05 : 0.0) - 0.02 * S;
        if (score > best_score) best_score = score, best_dir = dir, best_kappa = kappa, best_S = S;
      }
    }
  }
  if (best_dir == 0) {
    if (par_.debug_verbose)
      std::cout << "[evasion] threatened (clearance " << stay << " m) but no better move"
                << std::endl;
    return false;
  }

  startArcMove(st, best_dir, best_kappa, best_S);
  ++evasion_count_;
  std::cout << bold << yellow << "[evasion] #" << evasion_count_ << ": obstacle predicted within "
            << stay << " m; driving " << (best_dir > 0 ? "forward" : "in reverse") << " " << best_S
            << " m (steer " << std::atan(best_kappa * par_.ackermann_wheelbase) * 180.0 / M_PI
            << " deg), predicted clearance " << best_score << " m" << reset << std::endl;
  return true;
}

// Ackermann plan check ---------------------------------------------------------------------------

void SANDO::updatePlanCheckGrid(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud) {
  if (!par_.isAckermann() || !par_.ackermann_plan_check || !cloud) return;
  auto g = std::make_shared<PlanObstacleGrid>();
  g->stamp = cloud->header.stamp;
  // Points at their cells' lower corners (the voxel mapper's): to the cells' centres
  const float shift =
      static_cast<float>(0.5 * std::max(0.0, par_.ackermann_plan_check_corner_cells));
  std::unordered_set<int64_t> columns;  // one point per 5 cm column (the cloud repeats heights)
  for (const auto& pt : cloud->points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || pt.z < par_.z_min || pt.z > par_.z_max)
      continue;
    const float x = pt.x + shift, y = pt.y + shift;
    const int64_t col =
        PlanObstacleGrid::key(PlanObstacleGrid::cell(x, 0.05), PlanObstacleGrid::cell(y, 0.05));
    if (!columns.insert(col).second) continue;
    g->buckets[PlanObstacleGrid::key(
                   PlanObstacleGrid::cell(x, PlanObstacleGrid::kBucket),
                   PlanObstacleGrid::cell(y, PlanObstacleGrid::kBucket))]
        .emplace_back(x, y);
  }
  std::lock_guard<std::mutex> lk(mtx_plan_check_grid_);
  // (map callbacks can run in parallel: never replace a newer cloud by one up to 1 s older; a
  // bigger step back is the clock stepping, and the new cloud is taken)
  if (plan_check_grid_ && g->stamp != 0 && g->stamp < plan_check_grid_->stamp &&
      g->stamp + 1000000 > plan_check_grid_->stamp)
    return;
  plan_check_grid_ = std::move(g);
}

namespace {
constexpr double kPlanCheckStep = 0.1;  // [m] path length between the poses checked

// Where to stop for a conflict found at path length s: ackermann_stop_clearance before the body's
// front reaches the point. The point is found when it is margin inside the grown footprint (or
// -margin inside the body), up to a check step after it entered it
double stopBefore(const Parameters& par, double s) {
  return s - par.ackermann_stop_clearance + par.ackermann_plan_check_margin - kPlanCheckStep;
}

// Path length within which an obstacle on the plan makes the vehicle stop now: braking at a_max
// from speed v to the point above, plus lead seconds at v
double stopReach(const Parameters& par, double v) {
  return v * v / (2.0 * std::max(par.a_max, 0.1)) + v * par.ackermann_plan_check_lead +
         (0.0 - stopBefore(par, 0.0));
}
}  // namespace

bool SANDO::checkPlanAgainstMap() {
  if (!par_.isAckermann() || !par_.ackermann_plan_check || !state_initialized_ || frame_hold_)
    return false;
  const auto now = std::chrono::steady_clock::now();

  std::shared_ptr<const PlanObstacleGrid> grid;
  {
    std::lock_guard<std::mutex> lk(mtx_plan_check_grid_);
    grid = plan_check_grid_;
  }
  std::deque<RobotState> plan;
  uint64_t gen;
  {
    std::lock_guard<std::mutex> lk(mtx_plan_);
    plan = plan_;
    gen = plan_gen_;
  }
  if (plan.size() < 2 || !grid) {
    plan_conflict_ = false;
    if (!grid && plan.size() >= 2 && now - last_plan_check_log_ > std::chrono::seconds(10)) {
      last_plan_check_log_ = now;
      std::cout << bold << red << "[plan check] no obstacles received yet"
                << (par_.ackermann_plan_check_topic.empty()
                        ? std::string(" (occupancy_grid)")
                        : " on " + par_.ackermann_plan_check_topic)
                << ": the plan is not checked" << reset << std::endl;
    }
    return false;
  }

  const double m = par_.ackermann_plan_check_margin;
  const double hl = 0.5 * par_.ackermann_footprint[0] + m,
               hw = 0.5 * par_.ackermann_footprint[1] + m;
  const PlanConflict c = findPlanConflict(plan, *grid, hl, hw, kPlanCheckStep);
  plan_conflict_ = false;
  if (!c.found) return false;

  RobotState st;
  getState(st);
  const double v0 = std::max(plan.front().vel.head<2>().norm(), st.vel.head<2>().norm());
  const bool log_now = now - last_plan_check_log_ > std::chrono::seconds(2);
  if (c.s > stopReach(par_, v0)) {
    // Far enough for a new plan to go around it
    plan_conflict_ = true;
    if (log_now) {
      last_plan_check_log_ = now;
      std::cout << yellow << std::fixed << std::setprecision(2)
                << "[plan check] obstacle on the plan " << c.s << " m ahead at (" << c.at.x()
                << ", " << c.at.y() << "): replanning" << reset << std::defaultfloat << std::endl;
    }
    return false;
  }
  // Already stopping as hard as allowed: nothing better to do
  if (stop_plan_active_ && stop_plan_decel_ >= par_.ackermann_stop_decel_max - 1e-6) return false;

  double decel = 0.0;
  std::deque<RobotState> stop =
      stopAlongPlan(plan, std::max(0.0, stopBefore(par_, c.s)), v0, decel);
  {
    std::lock_guard<std::mutex> lk(mtx_plan_);
    // Replaced since the copy (a new trajectory, a new goal): check that one instead, next time
    if (plan_gen_ != gen || plan_.size() > plan.size() || stop.empty()) return false;
    // getNextGoal may have sent setpoints since the copy (it only takes them off the front)
    const size_t sent = plan.size() - plan_.size();
    for (size_t k = 0; k < sent && stop.size() > 1; ++k) stop.pop_front();
    plan_ = std::move(stop);
    ++plan_gen_;
    stop_plan_active_ = true;
    ++plan_check_stops_;  // (with the plan: a back-out started after it does not count it)
  }
  stop_plan_decel_ = decel;
  last_plan_check_log_ = now;
  std::cout << bold << yellow << std::fixed << std::setprecision(2) << "[plan check] #"
            << plan_check_stops_.load() << ": obstacle on the plan " << c.s << " m ahead at ("
            << c.at.x() << ", " << c.at.y() << ") at " << v0 << " m/s: stopping (braking " << decel
            << " m/s^2)" << reset << std::defaultfloat << std::endl;
  return true;
}

bool SANDO::newPlanBlocked() {
  if (!par_.isAckermann() || !par_.ackermann_plan_check || goal_setpoints_.size() < 2) return false;
  std::shared_ptr<const PlanObstacleGrid> grid;
  {
    std::lock_guard<std::mutex> lk(mtx_plan_check_grid_);
    grid = plan_check_grid_;
  }
  if (!grid) return false;
  const double m = par_.ackermann_plan_check_margin;
  const double hl = 0.5 * par_.ackermann_footprint[0] + m,
               hw = 0.5 * par_.ackermann_footprint[1] + m;
  const PlanConflict c = findPlanConflict(goal_setpoints_, *grid, hl, hw, kPlanCheckStep);
  if (!c.found) return false;
  // The fastest it would drive before the obstacle
  double v = 0.0, s = 0.0;
  for (size_t i = 0; i < goal_setpoints_.size(); ++i) {
    if (i > 0) s += (goal_setpoints_[i].pos - goal_setpoints_[i - 1].pos).head<2>().norm();
    if (s > c.s) break;
    v = std::max(v, goal_setpoints_[i].vel.head<2>().norm());
  }
  if (c.s > stopReach(par_, v)) {
    plan_conflict_ = true;  // accepted for now, replanned before it gets there
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - last_new_plan_log_ > std::chrono::seconds(2)) {
    last_new_plan_log_ = now;
    std::cout << yellow << std::fixed << std::setprecision(2)
              << "[plan check] new trajectory reaches an obstacle " << c.s
              << " m from its start at (" << c.at.x() << ", " << c.at.y() << "): rejected" << reset
              << std::defaultfloat << std::endl;
  }
  return true;
}

std::deque<RobotState> SANDO::stopAlongPlan(
    const std::deque<RobotState>& plan, double s_stop, double v0, double& decel) const {
  std::deque<RobotState> out;
  const size_t n = plan.size();
  RobotState rest = plan.front();
  rest.vel.setZero();
  rest.accel.setZero();
  rest.jerk.setZero();
  rest.dyaw = 0.0;
  decel = 0.0;
  if (n < 2 || v0 < 0.05) {
    out.push_back(rest);
    return out;
  }

  // Path length at each setpoint; stop no later than where the plan reverses (it stops there):
  // where its velocity turns against the previous one, past the near-zero speeds of the cusp
  std::vector<double> S(n, 0.0);
  for (size_t i = 1; i < n; ++i) S[i] = S[i - 1] + (plan[i].pos - plan[i - 1].pos).head<2>().norm();
  double s_end = std::min(s_stop, S.back());
  Eigen::Vector2d prev_dir = Eigen::Vector2d::Zero();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d v = plan[i].vel.head<2>();
    if (v.norm() < 0.05) continue;
    if (!prev_dir.isZero() && v.dot(prev_dir) < 0.0) {
      s_end = std::min(s_end, S[i]);
      break;
    }
    prev_dir = v.normalized();
  }

  // Speed over path length on a fine grid: braking from v0 at the constant deceleration that
  // stops at s_end (at most ackermann_stop_decel_max), never faster than the path's curvature
  // allows (that limit approached braking at a_max), and never braking harder than the maximum
  const double d_max = par_.ackermann_stop_decel_max;
  const double d_stop = std::min(d_max, v0 * v0 / (2.0 * std::max(s_end, 1e-3)));
  decel = d_stop;
  const double s_max = std::min(v0 * v0 / (2.0 * d_stop), S.back());
  const double a_lat = std::max(par_.ackermann_max_lateral_accel, 0.1);
  const double ds = 0.01;
  const int m = std::max(1, static_cast<int>(std::ceil(s_max / ds)));
  std::vector<double> sg(m + 1), cap(m + 1), v(m + 1);
  // Setpoint index whose segment holds path length s (searching on from j)
  auto segment = [&](double s, size_t j) {
    while (j + 2 < n && S[j + 1] < s) ++j;
    return j;
  };
  size_t j = 0;
  for (int i = 0; i <= m; ++i) {
    sg[i] = std::min(i * ds, s_max);
    j = segment(sg[i], j);
    const double vp = plan[j].vel.head<2>().norm();
    const double kappa = vp > 0.2 ? std::fabs(plan[j].dyaw) / vp : 0.0;  // dyaw = kappa * v
    cap[i] = kappa > 1e-3 ? std::sqrt(a_lat / kappa) : 1e9;
  }
  const double a_cap = std::max(par_.a_max, 0.1);
  for (int i = m - 1; i >= 0; --i)
    cap[i] =
        std::min(cap[i], std::sqrt(cap[i + 1] * cap[i + 1] + 2.0 * a_cap * (sg[i + 1] - sg[i])));
  v[0] = v0;
  for (int i = 1; i <= m; ++i) {
    const double brake = std::sqrt(std::max(v0 * v0 - 2.0 * d_stop * sg[i], 0.0));
    const double hardest =
        std::sqrt(std::max(v[i - 1] * v[i - 1] - 2.0 * d_max * (sg[i] - sg[i - 1]), 0.0));
    v[i] = std::max(std::min({brake, cap[i], v[i - 1]}), hardest);
  }
  v[m] = 0.0;  // (at the end of the plan when it is shorter than the braking distance)

  // A setpoint at path length s, speed vs and tangential acceleration at (negative: braking),
  // with the yaw rate and normal acceleration of the path's curvature at that speed
  Eigen::Vector2d tangent =
      prev_dir.isZero() ? Eigen::Vector2d(std::cos(plan.front().yaw), std::sin(plan.front().yaw))
                        : Eigen::Vector2d(plan.front().vel.head<2>().normalized());
  if (plan.front().vel.head<2>().norm() < 0.05 && !prev_dir.isZero()) {
    for (size_t i = 0; i < n; ++i)
      if (plan[i].vel.head<2>().norm() >= 0.05) {
        tangent = plan[i].vel.head<2>().normalized();
        break;
      }
  }
  j = 0;
  auto setpoint = [&](double s, double vs, double at) {
    j = segment(s, j);
    RobotState sp = plan[j];
    const double seg = S[j + 1] - S[j];
    if (seg > 1e-6) {
      const double f = std::clamp((s - S[j]) / seg, 0.0, 1.0);
      sp.pos = plan[j].pos + f * (plan[j + 1].pos - plan[j].pos);
      tangent = (plan[j + 1].pos - plan[j].pos).head<2>() / seg;
    }
    const Eigen::Vector2d normal(-tangent.y(), tangent.x());
    const double vp = plan[j].vel.head<2>().norm();
    sp.dyaw = vp > 0.05 ? plan[j].dyaw * vs / vp : 0.0;
    const Eigen::Vector2d acc = at * tangent + sp.dyaw * vs * normal;
    sp.vel << vs * tangent.x(), vs * tangent.y(), 0.0;
    sp.accel << acc.x(), acc.y(), 0.0;
    sp.jerk.setZero();
    return sp;
  };

  // Setpoints every dc: within each grid step the acceleration is constant
  double t_cell = 0.0, t_next = 0.0;
  for (int i = 0; i < m; ++i) {
    const double dsi = sg[i + 1] - sg[i];
    if (dsi <= 0.0) continue;
    const double va = v[i], vb = v[i + 1];
    const double a = (vb * vb - va * va) / (2.0 * dsi);
    if (va + vb < 1e-9) break;
    const double dt = 2.0 * dsi / (va + vb);
    while (t_next < t_cell + dt) {
      const double tau = t_next - t_cell;
      out.push_back(setpoint(sg[i] + va * tau + 0.5 * a * tau * tau, va + a * tau, a));
      t_next += par_.dc;
    }
    t_cell += dt;
  }
  RobotState last = setpoint(s_max, 0.0, 0.0);
  last.dyaw = 0.0;
  out.push_back(last);
  return out;
}

void SANDO::startArcMove(const RobotState& st, int dir, double kappa, double S, double v_peak) {
  ArcMove arc = arcMoveFrom(st, par_.a_max, par_.v_max);
  if (v_peak > 0.0) arc.v_peak_max = std::min(arc.v_peak_max, v_peak);
  // Setpoints every dc along the arc, ending at rest
  const ArcMove::Profile prof = arc.profile(S);
  std::deque<RobotState> moves;
  for (double t = 0.0;; t += par_.dc) {
    const bool last = t >= prof.T;
    double s, v, a, x, y, yaw;
    arc.profileAt(prof, std::min(t, prof.T), s, v, a);
    arc.poseAt(s, dir, kappa, x, y, yaw);
    RobotState sp;
    sp.setPos(x, y, par_.ground_plane_z);
    const Eigen::Vector3d t_hat(std::cos(yaw), std::sin(yaw), 0.0);
    const Eigen::Vector3d n_hat(-std::sin(yaw), std::cos(yaw), 0.0);
    sp.vel = dir * v * t_hat;
    sp.accel = dir * a * t_hat + kappa * v * v * n_hat;
    sp.yaw = yaw;
    sp.dyaw = dir * kappa * v;
    if (last) sp.vel.setZero(), sp.accel.setZero(), sp.dyaw = 0.0;
    moves.push_back(sp);
    if (last) break;
  }
  {
    std::lock_guard<std::mutex> lk(mtx_plan_);
    plan_ = moves;
    ++plan_gen_;
    stop_plan_active_ = false;
    stops_at_move_start_ = plan_check_stops_;
  }
  evasion_active_ = true;
}

void SANDO::requestBackout(double distance) {
  std::lock_guard<std::mutex> lk(mtx_backout_);
  backout_request_ = distance;
  backout_pending_ = true;
  // A new request: a new number, so a requester never takes the previous result for its answer
  if (distance > 0.0) {
    ++backout_seq_;
    backout_status_ = "BACKOUT REQUESTED";
  }
}

void SANDO::refuseBackout(const std::string& why) {
  std::lock_guard<std::mutex> lk(mtx_backout_);
  ++backout_seq_;
  backout_status_ = "BACKOUT REFUSED: " + why;
}

void SANDO::holdForFrameReset() { frame_hold_ = true; }

void SANDO::requestFrameReset() {
  std::lock_guard<std::mutex> lk(mtx_goal_reset_);
  reset_goal_seq_ = goal_seq_;
  frame_reset_requested_ = true;
}

void SANDO::applyFrameReset() {
  std::lock_guard<std::mutex> lk_goal(mtx_goal_reset_);
  // A goal received after the new-frame state is in the new frame: kept
  const bool keep_goal = goal_seq_ != reset_goal_seq_ && terminal_goal_initialized_;
  RobotState new_goal;
  getGterm(new_goal);
  RobotState st;
  getState(st);
  RobotState stop;
  stop.setZero();
  stop.pos = st.pos;
  stop.yaw = st.yaw;
  {
    std::lock_guard<std::mutex> lk(mtx_plan_);
    plan_.clear();
    plan_.push_back(stop);
    ++plan_gen_;
  }
  setA(stop);
  setG(stop);
  setGterm(stop);
  p_hover_ = stop.pos;
  terminal_goal_initialized_ = false;  // a goal in the old frame: wait for the new one
  replanning_failure_count_ = 0;
  {
    std::lock_guard<std::mutex> lk(mtx_backout_);
    if (backout_active_) {
      backout_status_ = "BACKOUT CANCELLED";
    } else if (backout_pending_ && backout_request_ > 0.0) {
      backout_status_ = "BACKOUT REFUSED: world frame reset";
    }
    backout_pending_ = false;
  }
  evasion_active_ = backout_active_ = false;
  stop_plan_active_ = plan_conflict_ = false;
  changeDroneStatus(DroneStatus::GOAL_REACHED);
  frame_hold_ = false;
  std::cout << bold << yellow << "[frame] New world-frame origin: plan dropped, stopped at ("
            << stop.pos.x() << ", " << stop.pos.y() << ")"
            << (keep_goal ? "; planning again to the goal received since" : " until a new goal")
            << reset << std::endl;
  if (keep_goal) setTerminalGoalLocked(new_goal);  // from the state (GOAL_REACHED: full init)
}

std::string SANDO::getBackoutStatus() {
  std::lock_guard<std::mutex> lk(mtx_backout_);
  return backout_status_ + " #" + std::to_string(backout_seq_);
}

void SANDO::setBackoutStatus(const std::string& s) {
  {
    std::lock_guard<std::mutex> lk(mtx_backout_);
    backout_status_ = s;
  }
  std::cout << bold << yellow << "[backout] " << s << reset << std::endl;
}

void SANDO::processBackoutRequest(double current_time) {
  double distance;
  {
    std::lock_guard<std::mutex> lk(mtx_backout_);
    if (!backout_pending_) return;
    backout_pending_ = false;
    distance = backout_request_;
  }
  RobotState st;
  getState(st);

  // Cancel (distance <= 0): stop where the vehicle is, then replan as usual
  if (!(distance > 0.0)) {
    if (backout_active_) {
      RobotState stop = st;
      stop.vel.setZero(), stop.accel.setZero(), stop.dyaw = 0.0;
      {
        std::lock_guard<std::mutex> lk(mtx_plan_);
        plan_.clear();
        plan_.push_back(stop);
        ++plan_gen_;
      }
      evasion_active_ = backout_active_ = false;
      setBackoutStatus("BACKOUT CANCELLED");
    }
    return;
  }

  auto refuse = [&](const std::string& why) { setBackoutStatus("BACKOUT REFUSED: " + why); };
  if (!par_.ackermann_allow_reverse) return refuse("ackermann_allow_reverse is off");
  if (evasion_active_) return refuse(backout_active_ ? "already backing out" : "evasion move running");
  if (std::hypot(st.vel[0], st.vel[1]) > 0.3) return refuse("vehicle moving");
  // rviz_only: no obstacle source at all (e.g. state from the AutoRally estimator, no lidar map),
  // so nothing behind could be seen
  if (par_.sim_env == "rviz_only" && !par_.ackermann_backout_without_map)
    return refuse("no obstacle map (sim_env rviz_only; ackermann_backout_without_map allows it)");
  // The latest map, not the last global plan's snapshot: a stuck vehicle may not have planned for
  // a while (and the replan loop only updates the map when it plans)
  if (!hgp_manager_.isMapInitialized()) return refuse("no map");
  updateMap(current_time);
  auto mu = hgp_manager_.getMapUtilSharedPtr();
  if (!mu) return refuse("no map");

  const sando::HybridAStarMap map = makePlanarMap(mu);
  const ArcMove arc = arcMoveFrom(st, par_.a_max, par_.v_max);
  const double max_kappa =
      std::tan(par_.ackermann_max_steering_deg * M_PI / 180.0) / par_.ackermann_wheelbase;

  // Footprint samples (body frame, about the vehicle position), at most a cell apart. A stuck
  // vehicle is usually inside an obstacle's margin already (at its front, or at its sides in a
  // narrow lane), so a sample blocked at the start may stay blocked: a pose counts as free when no
  // other sample is blocked, i.e. the move takes no part of the vehicle into an obstacle it was not
  // already touching. Blocked means a mapped obstacle (with its margin) or outside the map, as for
  // the forward plans (the voxel map does not keep observed free space). The footprint is grown by
  // ackermann_backout_clearance on every side: the map's own margin can be as small as a cell.
  const double clr = std::max(0.0, par_.ackermann_backout_clearance);
  const double len = par_.ackermann_footprint[0] + 2.0 * clr, wid = par_.ackermann_footprint[1] + 2.0 * clr;
  const int nu = std::max(2, static_cast<int>(std::ceil(len / map.res)) + 1);
  const int nv = std::max(2, static_cast<int>(std::ceil(wid / map.res)) + 1);
  std::vector<std::pair<double, double>> samples;
  for (int i = 0; i < nu; ++i)
    for (int j = 0; j < nv; ++j)
      samples.emplace_back(-len / 2 + len * i / (nu - 1), -wid / 2 + wid * j / (nv - 1));
  const double x_max = map.x_min + map.nx * map.res, y_max = map.y_min + map.ny * map.res;
  auto sample_blocked = [&](double x, double y, double yaw, size_t k, bool& outside) {
    const auto& [u, v] = samples[k];
    const double px = x + u * std::cos(yaw) - v * std::sin(yaw);
    const double py = y + u * std::sin(yaw) + v * std::cos(yaw);
    outside = px < map.x_min || py < map.y_min || px >= x_max || py >= y_max;
    return outside || map.occupied(px, py);
  };
  std::vector<char> blocked0(samples.size());
  for (size_t k = 0; k < samples.size(); ++k) {
    bool outside;
    blocked0[k] = sample_blocked(st.pos[0], st.pos[1], st.yaw, k, outside);
  }
  // "" if the pose is free in that sense, else why not
  auto check_pose = [&](double x, double y, double yaw) -> std::string {
    for (size_t k = 0; k < samples.size(); ++k) {
      bool outside;
      if (blocked0[k] || !sample_blocked(x, y, yaw, k, outside)) continue;
      if (outside) return "outside the map";
      return samples[k].first > 0.0 ? "front swings into an obstacle" : "blocked";
    }
    return "";
  };

  // Straight back first, then gentle and full arcs; a shorter move if the full one is not free
  std::string straight_why;  // why straight back (the first candidate) is not possible
  for (double S : {distance, 0.5 * distance}) {
    if (S < 0.3) continue;
    for (double f : {0.0, 0.5, -0.5, 1.0, -1.0}) {
      const double kappa = f * max_kappa;
      std::string why;
      for (double s = 0.1; s <= S + 1e-9 && why.empty(); s += 0.1) {
        double x, y, yaw;
        arc.poseAt(s, -1, kappa, x, y, yaw);
        why = check_pose(x, y, yaw);
        if (!why.empty()) {
          std::ostringstream ss;
          ss.precision(1);
          ss << std::fixed << why << " " << s << " m back";
          why = ss.str();
        }
      }
      if (straight_why.empty()) straight_why = why;
      if (!why.empty()) continue;
      startArcMove(st, -1, kappa, S, par_.ackermann_backout_speed);
      backout_active_ = true;
      std::ostringstream ss;
      ss.precision(2);
      ss << "BACKING OUT " << S << " m (steer " << std::atan(kappa * par_.ackermann_wheelbase) * 180.0 / M_PI
         << " deg)";
      setBackoutStatus(ss.str());
      return;
    }
  }
  refuse("no free space behind the vehicle (straight: " + straight_why + ")");
}

bool SANDO::planHybridAStar(const RobotState& A, const RobotState& G, vec_Vecf<3>& global_path) {
  MyTimer timer(true);
  auto mu = hgp_manager_.getPlanningMapUtil();
  if (!mu) return false;
  const double z = par_.ground_plane_z;

  const sando::HybridAStarMap map = makePlanarMap(mu);

  sando::HybridAStarConfig cfg;
  cfg.wheelbase = par_.ackermann_wheelbase;
  cfg.max_steer = par_.ackermann_max_steering_deg * M_PI / 180.0;
  cfg.step = par_.hybrid_astar_step;
  cfg.allow_reverse = par_.ackermann_allow_reverse;
  cfg.reverse_penalty = par_.hybrid_astar_reverse_penalty;
  cfg.switch_penalty = par_.hybrid_astar_switch_penalty;
  cfg.max_expansions = par_.hybrid_astar_max_expansions;
  cfg.goal_tolerance = std::max(0.5, 2.0 * map.res);
  cfg.length = par_.ackermann_footprint[0];
  cfg.width = par_.ackermann_footprint[1];

  // A vehicle already moving keeps its direction until it stops
  int start_dir = 0;
  const double speed = std::hypot(A.vel[0], A.vel[1]);
  if (speed > 0.05) start_dir = std::cos(std::atan2(A.vel[1], A.vel[0]) - A.yaw) >= 0.0 ? 1 : -1;

  sando::HybridAStar planner(cfg);
  std::vector<sando::HybridAStarPose> poses;
  bool reached = false;
  std::string info;
  const bool ok =
      planner.plan(map, A.pos[0], A.pos[1], A.yaw, start_dir, G.pos[0], G.pos[1], poses, reached, info);
  hybrid_astar_time_ms_ = timer.getElapsedMicros() / 1000.0;
  if (par_.debug_verbose)
    std::cout << "[hybrid_astar] " << (ok ? "ok" : "failed") << " in " << hybrid_astar_time_ms_
              << " ms: " << info << std::endl;
  if (!ok || poses.size() < 2) return false;

  // First leg: up to the first forward/reverse change (the local plan stops there)
  const bool rev = poses[1].reverse;
  std::vector<sando::HybridAStarPose> leg{poses[0]};
  for (size_t i = 1; i < poses.size() && poses[i].reverse == rev; ++i) leg.push_back(poses[i]);

  // Moving, with the path changing direction within the stopping distance: keep the current plan
  // (it ends at rest) so the vehicle stops, and plan the new direction from rest. Planning this
  // short leg instead would start every replan still moving, extending the leg forever.
  if (start_dir != 0 && leg.size() < poses.size()) {
    double leg_len = 0.0;
    for (size_t i = 1; i < leg.size(); ++i)
      leg_len += std::hypot(leg[i].x - leg[i - 1].x, leg[i].y - leg[i - 1].y);
    const double stop_dist = 1.0 + speed * speed / (2.0 * std::max(par_.a_max, 0.1));
    if (leg_len < stop_dist) {
      if (par_.debug_verbose)
        std::cout << "[hybrid_astar] direction change in " << leg_len
                  << " m: stopping with the current plan" << std::endl;
      return false;
    }
  }

  // ...and at most as much turning as the heading-cone chain can follow comfortably (half of the
  // num_N - 1 cone steps): a tight turn is then done over several replans instead of asking one
  // local plan (which ends at rest) for e.g. a whole U-turn
  const double max_turn = 0.5 * (par_.num_N - 1) * par_.ackermann_heading_cone_deg * M_PI / 180.0;
  double turned = 0.0;
  for (size_t i = 1; i < leg.size(); ++i) {
    double d = leg[i].yaw - leg[i - 1].yaw;
    sando_utils::angle_wrap(d);
    turned += std::fabs(d);
    if (turned > max_turn) {
      leg.resize(std::max<size_t>(i, 2));
      break;
    }
  }
  ackermann_leg_ = leg;
  ackermann_leg_reverse_ = rev;

  // Polyline for the corridors: vertices at most max_dist_vertexes apart (by arc length) whose
  // straight segments stay free
  auto segment_free = [&](const sando::HybridAStarPose& a, const sando::HybridAStarPose& b) {
    const double d = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(d / (0.5 * map.res))));
    for (int k = 1; k < n; ++k) {
      const double r = static_cast<double>(k) / n;
      if (map.occupied(a.x + r * (b.x - a.x), a.y + r * (b.y - a.y))) return false;
    }
    return true;
  };
  global_path.clear();
  global_path.push_back(Vecf<3>(leg[0].x, leg[0].y, z));
  size_t last = 0;
  double arc = 0.0;
  for (size_t i = 1; i < leg.size(); ++i) {
    arc += std::hypot(leg[i].x - leg[i - 1].x, leg[i].y - leg[i - 1].y);
    const bool last_pose = (i + 1 == leg.size());
    if (last_pose || arc > par_.max_dist_vertexes || !segment_free(leg[last], leg[i + 1])) {
      global_path.push_back(Vecf<3>(leg[i].x, leg[i].y, z));
      last = i;
      arc = 0.0;
    }
  }
  return global_path.size() >= 2;
}

std::vector<double> SANDO::computeHeadingReferences(
    const RobotState& A, const vec_Vecf<3>& path) const {
  const int N = par_.num_N;
  const double max_step = par_.ackermann_heading_cone_deg * M_PI / 180.0;
  std::vector<double> refs;
  refs.reserve(N);
  // Velocity direction: the vehicle heading, flipped on a reverse leg
  const bool rev = !ackermann_leg_.empty() && ackermann_leg_reverse_;
  double psi = A.yaw + (rev ? M_PI : 0.0);
  sando_utils::angle_wrap(psi);
  refs.push_back(psi);

  if (!ackermann_leg_.empty() && !path.empty()) {
    // Headings of the Hybrid A* leg, at the arc-length fraction each segment roughly covers (up
    // to the leg pose nearest the path end, where the local plan ends)
    const auto& leg = ackermann_leg_;
    std::vector<double> cum{0.0};
    size_t end = 0;
    double best = 1e18;
    for (size_t i = 0; i < leg.size(); ++i) {
      if (i > 0) cum.push_back(cum.back() + std::hypot(leg[i].x - leg[i - 1].x, leg[i].y - leg[i - 1].y));
      const double d = std::hypot(leg[i].x - path.back()[0], leg[i].y - path.back()[1]);
      if (d < best) best = d, end = i;
    }
    for (int s = 1; s < N; ++s) {
      const double target_arc = (s + 0.5) / N * cum[end];
      size_t i = 0;
      while (i < end && cum[i] < target_arc) ++i;
      double target = leg[i].yaw + (rev ? M_PI : 0.0);
      double step = target - psi;
      sando_utils::angle_wrap(step);
      psi += std::clamp(step, -max_step, max_step);
      refs.push_back(psi);
    }
    return refs;
  }

  // Arc length along the (planar) global path
  std::vector<double> cum{0.0};
  for (size_t i = 1; i < path.size(); ++i)
    cum.push_back(cum.back() + (path[i] - path[i - 1]).head<2>().norm());
  const double L = cum.back();
  auto point_at = [&](double s) -> Eigen::Vector2d {
    s = std::clamp(s, 0.0, L);
    size_t i = std::upper_bound(cum.begin(), cum.end(), s) - cum.begin();
    if (i >= path.size()) return path.back().head<2>().cast<double>();
    if (i == 0) return path.front().head<2>().cast<double>();
    const double seg = cum[i] - cum[i - 1];
    const double r = seg > 1e-9 ? (s - cum[i - 1]) / seg : 0.0;
    return ((1.0 - r) * path[i - 1].head<2>() + r * path[i].head<2>()).cast<double>();
  };

  for (int s = 1; s < N; ++s) {
    double target = psi;
    if (L > 1e-3) {
      // Path direction around the arc-length fraction this segment roughly covers
      const double mid = (s + 0.5) / N * L;
      const double d = std::max(0.25, 0.1 * L);
      const Eigen::Vector2d dir = point_at(mid + d) - point_at(mid - d);
      if (dir.norm() > 1e-6) target = std::atan2(dir.y(), dir.x());
    }
    double step = target - psi;
    sando_utils::angle_wrap(step);
    psi += std::clamp(step, -max_step, max_step);
    refs.push_back(psi);
  }
  return refs;
}

bool SANDO::trajectoryCurvatureFeasible(const std::shared_ptr<SandoSolver>& solver) const {
  const double kappa_max =
      std::tan(par_.ackermann_max_steering_deg * M_PI / 180.0) / par_.ackermann_wheelbase;
  const double limit = kappa_max * (1.0 + par_.ackermann_curvature_tolerance);
  std::vector<RobotState> sps;
  solver->fillGoalSetPoints();
  solver->getGoalSetpoints(sps);
  for (const auto& sp : sps) {
    const double speed = std::hypot(sp.vel[0], sp.vel[1]);
    if (speed < par_.ackermann_curvature_check_speed) continue;
    const double kappa =
        std::fabs(sp.vel[0] * sp.accel[1] - sp.vel[1] * sp.accel[0]) / (speed * speed * speed);
    if (kappa > limit) {
      if (par_.debug_verbose)
        std::cout << "[ackermann] rejected: curvature " << kappa << " > " << limit << " at "
                  << speed << " m/s" << std::endl;
      return false;
    }
  }
  return true;
}

// ----------------------------------------------------------------------------

bool SANDO::appendToPlan() {
  if (par_.debug_verbose)
    std::cout << "goal_setpoints_.size(): " << goal_setpoints_.size() << std::endl;

  // Ackermann: headings on the new setpoints, and the plan check (a trajectory that would run
  // into an obstacle the vehicle could only stop for is not driven)
  if (par_.isAckermann()) {
    annotateAckermannHeadings(goal_setpoints_);
    if (newPlanBlocked()) return false;
  }

  // mutex lock
  mtx_plan_.lock();

  // Ackermann: the plan was replaced since A was taken from it (a plan-check stop, a back-out, a
  // new goal): this trajectory starts from a state that is no longer on it
  if (par_.isAckermann() && plan_gen_ != plan_gen_at_A_) {
    mtx_plan_.unlock();
    return false;
  }

  // get the size of the plan and plan_safe_paths
  int plan_size = plan_.size();

  // If the plan size is less than k_value_, which means we already passed point A, we cannot use
  // this plan
  if (plan_size < k_value_) {
    if (par_.debug_verbose)
      std::cout << bold << red << "(plan_size - k_value_) = " << (plan_size - k_value_) << " < 0"
                << reset << std::endl;
    k_value_ = std::max(1, plan_size - 1);  // Decrease k_value_ to plan_size - 1 but at least 1
  } else  // If the plan size is greater than k_value_, which means we haven't passed point A yet,
          // we can use this plan
  {
    plan_.erase(plan_.end() - k_value_, plan_.end());
    plan_.insert(plan_.end(), goal_setpoints_.begin(), goal_setpoints_.end());
    ++plan_gen_;
    stop_plan_active_ = false;
  }

  // mutex unlock
  mtx_plan_.unlock();

  // k_value adaptation initialization
  if (!got_enough_replanning_) {
    if (store_computation_times_.size() < par_.num_replanning_before_adapt) {
      num_replanning_++;
    } else {
      startAdaptKValue();
      got_enough_replanning_ = true;
    }
  }

  return true;
}

// ----------------------------------------------------------------------------

void SANDO::getGterm(RobotState& G_term) {
  mtx_G_term_.lock();
  G_term = G_term_;
  mtx_G_term_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::setGterm(const RobotState& G_term) {
  mtx_G_term_.lock();
  G_term_ = G_term;
  mtx_G_term_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getG(RobotState& G) {
  mtx_G_.lock();
  G = G_;
  mtx_G_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getE(RobotState& E) {
  mtx_E_.lock();
  E = E_;
  mtx_E_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::setG(const RobotState& G) {
  mtx_G_.lock();
  G_ = G;
  mtx_G_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getA(RobotState& A) {
  mtx_A_.lock();
  A = A_;
  mtx_A_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::setA(const RobotState& A) {
  mtx_A_.lock();
  A_ = A;
  mtx_A_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getA_time(double& A_time) {
  mtx_A_time_.lock();
  A_time = A_time_;
  mtx_A_time_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::setA_time(double A_time) {
  mtx_A_time_.lock();
  A_time_ = A_time;
  mtx_A_time_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getState(RobotState& state) {
  mtx_state_.lock();
  state = state_;
  mtx_state_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getLastPlanState(RobotState& state) {
  mtx_plan_.lock();
  if (plan_.empty()) {
    mtx_plan_.unlock();
    getState(state);  // fallback to current state when no plan exists
    return;
  }
  state = plan_.back();
  mtx_plan_.unlock();
}

// ----------------------------------------------------------------------------

void SANDO::getTrajs(std::vector<std::shared_ptr<DynTraj>>& out) {
  std::lock_guard<std::mutex> lock(mtx_trajs_);
  out = trajs_;  // copies shared_ptr only, not expressions
}

// ----------------------------------------------------------------------------

void SANDO::cleanUpOldTrajs(double current_time) {
  std::lock_guard<std::mutex> lock(mtx_trajs_);

  // remove_if moves all “expired” to the end, then erase() chops them off
  trajs_.erase(
      std::remove_if(
          trajs_.begin(), trajs_.end(),
          [&](const std::shared_ptr<DynTraj>& t) {
            return (current_time - t->time_received) > par_.traj_lifetime;
          }),
      trajs_.end());
}

// ----------------------------------------------------------------------------

void SANDO::addTraj(std::shared_ptr<DynTraj> new_traj, double current_time) {
  // Always update existing trajectories (to keep time_received fresh and data current).
  // Only apply map/horizon filtering when adding a brand-new trajectory.
  {
    std::lock_guard<std::mutex> lock(mtx_trajs_);
    auto it = std::find_if(trajs_.begin(), trajs_.end(), [&](const std::shared_ptr<DynTraj>& t) {
      return t && t->id == new_traj->id;
    });

    if (it != trajs_.end()) {
      *it = new_traj;  // always update existing trajectory
      return;
    }
  }

  // New trajectory: only add if currently within map and horizon
  Eigen::Vector3d p = new_traj->eval(current_time);
  if (!checkPointWithinMap(p)) return;
  if ((p - state_.pos).norm() > par_.horizon) return;

  {
    std::lock_guard<std::mutex> lock(mtx_trajs_);
    trajs_.push_back(new_traj);
  }
}

// ----------------------------------------------------------------------------

void SANDO::updateState(RobotState data) {
  // Ground vehicles plan in the plane at ground_plane_z (the middle of the planning band), not at
  // their body height
  if (par_.isAckermann()) {
    data.pos[2] = par_.ground_plane_z;
    data.vel[2] = 0.0;
  }

  // If we are doing hardware and provide goal in global frame (e.g. vicon), we need to transform
  // the goal to the local frame

  if (par_.use_hardware && par_.provide_goal_in_global_frame &&
      !par_.state_already_in_global_frame) {
    // Apply transformation to position
    Eigen::Vector4d homo_pos(data.pos[0], data.pos[1], data.pos[2], 1.0);
    Eigen::Vector4d global_pos = init_pose_transform_ * homo_pos;
    data.pos = Eigen::Vector3d(global_pos[0], global_pos[1], global_pos[2]);

    // Apply rotation to velocity
    data.vel = init_pose_transform_rotation_ * data.vel;

    // Apply rotation to accel
    data.accel = init_pose_transform_rotation_ * data.accel;

    // Apply rotation to jerk
    data.jerk = init_pose_transform_rotation_ * data.jerk;

    // Apply yaw
    data.yaw += yaw_init_offset_;
  }

  mtx_state_.lock();
  state_ = data;
  mtx_state_.unlock();

  if (state_initialized_ == false || drone_status_ == DroneStatus::YAWING) {
    // create temporary state
    RobotState tmp;
    if (drone_status_ == DroneStatus::YAWING) {
      // During YAWING, command the FIXED start position so PX4 actively
      // pulls the drone back if it drifts. Using the drifting current
      // position would let the drone wander and change desired_yaw.
      tmp.pos = yaw_start_pos_;
    } else {
      tmp.pos = data.pos;
    }
    tmp.yaw = data.yaw;

    // Only seed previous_yaw_ on first-ever state.
    // During YAWING, previous_yaw_ is seeded once by setTerminalGoal() and
    // then driven forward by yaw() each goal tick.  Resetting it here every
    // state callback would collapse the step to a tiny w_max*dc delta that
    // PX4 ignores, so the drone never starts rotating.
    if (!state_initialized_) previous_yaw_ = data.yaw;

    // Push the state to the plan
    mtx_plan_.lock();
    plan_.clear();
    plan_.push_back(tmp);
    ++plan_gen_;
    mtx_plan_.unlock();

    // Update Point A
    setA(tmp);

    // Update Point G
    setG(tmp);

    // Update the flag
    state_initialized_ = true;
  }
}

// ----------------------------------------------------------------------------

bool SANDO::getNextGoal(RobotState& next_goal) {
  // The world frame moved (new origin): the plan is in the old frame, so hold where the vehicle
  // is until the frame reset
  if (frame_hold_) {
    if (!state_initialized_) return false;
    RobotState st;
    getState(st);
    next_goal.setZero();
    next_goal.pos = st.pos;
    next_goal.yaw = st.yaw;
    previous_yaw_ = st.yaw;
    globalGoalToLocal(next_goal);
    return true;
  }

  // Check if the planner is initialized.
  // During YAWING we only need state + terminal goal (no map required — just rotating in place).
  if (drone_status_ == DroneStatus::YAWING) {
    if (!state_initialized_ || !terminal_goal_initialized_) return false;
  } else if (!checkReadyToReplan()) {
    return false;
  }

  // Pop the front of the plan
  next_goal.setZero();

  // Take the front, and pop it if there's more than one goal setpoint, in one critical section
  // (another thread may replace the plan meanwhile: the Ackermann plan check, a back-out); if the
  // plan is empty, return false
  std::deque<RobotState> local_plan;
  {
    std::lock_guard<std::mutex> lk(mtx_plan_);
    if (plan_.empty()) return false;
    local_plan = plan_;
    if (plan_.size() > 1) plan_.pop_front();
  }

  // Get the next goal
  next_goal = local_plan.front();

  // ---- Yaw computation (BEFORE frame transform — everything in global frame) ----
  if (par_.isAckermann()) {
    // The heading follows the direction of travel (no yawing in place); appendToPlan stored it
    // with the yaw rate on every setpoint (flipped when reversing)
    previous_yaw_ = next_goal.yaw;
  } else if (!(drone_status_ == DroneStatus::GOAL_REACHED)) {
    // Get the desired yaw
    // If the planner keeps failing, just keep spinning
    if (replanning_failure_count_ > par_.yaw_spinning_threshold &&
        drone_status_ != DroneStatus::HOVER_AVOIDING) {
      next_goal.yaw = previous_yaw_ + par_.yaw_spinning_dyaw * par_.dc;
      next_goal.dyaw = par_.yaw_spinning_dyaw;
      previous_yaw_ = next_goal.yaw;
    } else {
      // If the local_plan is small just use the previous yaw with no dyaw
      // Exception: during YAWING we always need to call getDesiredYaw (plan is
      // intentionally kept at 1 entry by updateState)
      if (local_plan.size() < 5 && drone_status_ != DroneStatus::YAWING &&
          drone_status_ != DroneStatus::HOVER_AVOIDING) {
        next_goal.yaw = previous_yaw_;
        next_goal.dyaw = 0.0;
      } else {
        // next_goal.vel is still in GLOBAL frame here, matching previous_yaw_
        getDesiredYaw(next_goal);
      }
    }

    next_goal.dyaw = std::clamp(next_goal.dyaw, -par_.w_max, par_.w_max);
  } else {
    next_goal.yaw = previous_yaw_;
    next_goal.dyaw = 0.0;
  }

  globalGoalToLocal(next_goal);

  return true;
}

// ----------------------------------------------------------------------------

void SANDO::globalGoalToLocal(RobotState& next_goal) const {
  // ---- Frame transform (global → local for MAVROS) ----
  if (par_.use_hardware && par_.provide_goal_in_global_frame && init_pose_set_) {
    // Convert position from global to local frame
    Eigen::Vector4d homo_pos(next_goal.pos[0], next_goal.pos[1], next_goal.pos[2], 1.0);
    Eigen::Vector4d local_pos = init_pose_transform_inv_ * homo_pos;

    // Apply inverse rotation to velocity, accel, jerk
    Eigen::Vector3d local_vel = init_pose_transform_rotation_inv_ * next_goal.vel;
    Eigen::Vector3d local_accel = init_pose_transform_rotation_inv_ * next_goal.accel;
    Eigen::Vector3d local_jerk = init_pose_transform_rotation_inv_ * next_goal.jerk;

    next_goal.pos = Eigen::Vector3d(local_pos[0], local_pos[1], local_pos[2]);
    next_goal.vel = local_vel;
    next_goal.accel = local_accel;
    next_goal.jerk = local_jerk;

    // Convert yaw from global to local frame and wrap to [-pi, pi]
    next_goal.yaw -= yaw_init_offset_;
    sando_utils::angle_wrap(next_goal.yaw);
  }
}

// ----------------------------------------------------------------------------

void SANDO::getDesiredYaw(RobotState& next_goal) {
  // YAWING/HOVER_AVOIDING: closed-loop diff from actual drone yaw (state_.yaw).
  // TRAVELING/GOAL_SEEN: open-loop diff from commanded reference (previous_yaw_).

  double desired_yaw = 0.0;

  switch (drone_status_) {
    case DroneStatus::YAWING: {
      mtx_G_term_.lock();
      RobotState G_term = G_term_;
      mtx_G_term_.unlock();
      // Use the fixed yaw-start position (not the potentially drifted
      // next_goal.pos) so that desired_yaw stays stable during rotation.
      desired_yaw = atan2(G_term.pos[1] - yaw_start_pos_[1], G_term.pos[0] - yaw_start_pos_[0]);
      break;
    }
    case DroneStatus::HOVER_AVOIDING: {
      // Face toward the hover position (p_hover_), unless too close (atan2 unstable)
      double dx = p_hover_.x() - next_goal.pos[0];
      double dy = p_hover_.y() - next_goal.pos[1];
      double dist_xy = std::sqrt(dx * dx + dy * dy);
      if (dist_xy < 0.3) {
        // Too close — hold current yaw
        next_goal.yaw = previous_yaw_;
        next_goal.dyaw = 0.0;
        return;
      }
      desired_yaw = atan2(dy, dx);
      break;
    }
    case DroneStatus::TRAVELING:
    case DroneStatus::GOAL_SEEN: {
      double speed_xy =
          std::sqrt(next_goal.vel[0] * next_goal.vel[0] + next_goal.vel[1] * next_goal.vel[1]);
      if (speed_xy < 0.01) {
        next_goal.yaw = previous_yaw_;
        next_goal.dyaw = 0.0;
        return;
      }
      desired_yaw = atan2(next_goal.vel[1], next_goal.vel[0]);
      break;
    }
    case DroneStatus::GOAL_REACHED:
      next_goal.dyaw = 0.0;
      next_goal.yaw = previous_yaw_;
      return;
  }

  if (drone_status_ == DroneStatus::YAWING) {
    // Closed-loop yaw from actual drone heading.
    RobotState local_state;
    getState(local_state);
    double diff = desired_yaw - local_state.yaw;
    sando_utils::angle_wrap(diff);

    // Convergence check: transition when within ~17 deg of target
    if (std::fabs(diff) < 0.3) {
      changeDroneStatus(DroneStatus::TRAVELING);
    }

    // Timeout: if yawing for > 5 seconds and roughly facing the right way, transition
    double yaw_elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - yaw_start_time_).count();
    if (yaw_elapsed > 10.0 && std::fabs(diff) < 1.0) {
      changeDroneStatus(DroneStatus::TRAVELING);
    }

    // Step from previous_yaw_ (commanded reference) toward desired_yaw.
    // Using previous_yaw_ instead of local_state.yaw ensures the quaternion
    // marches steadily toward the target — PX4 tracks the quaternion position,
    // not the dyaw feedforward, so the commanded yaw must lead the drone.
    double diff_cmd = desired_yaw - previous_yaw_;
    sando_utils::angle_wrap(diff_cmd);
    double max_step = par_.w_max_yawing * par_.dc;
    double step = std::clamp(diff_cmd, -max_step, max_step);
    next_goal.yaw = previous_yaw_ + step;
    next_goal.dyaw = step / par_.dc;
    previous_yaw_ = next_goal.yaw;
  } else if (drone_status_ == DroneStatus::HOVER_AVOIDING) {
    // Open-loop yaw toward hover position (same pattern as YAWING).
    double diff_cmd = desired_yaw - previous_yaw_;
    sando_utils::angle_wrap(diff_cmd);
    double max_step = par_.w_max_yawing * par_.dc;
    double step = std::clamp(diff_cmd, -max_step, max_step);
    next_goal.yaw = previous_yaw_ + step;
    next_goal.dyaw = step / par_.dc;
    previous_yaw_ = next_goal.yaw;
  } else {
    // TRAVELING/GOAL_SEEN: open-loop from commanded reference (previous_yaw_)
    // for smooth convergence without overshoot.
    double diff = desired_yaw - previous_yaw_;
    sando_utils::angle_wrap(diff);
    yaw(diff, next_goal);
  }
}

// ----------------------------------------------------------------------------

void SANDO::yaw(double diff, RobotState& next_goal) {
  // Filter the yaw ANGLE directly instead of the rate.
  // Each step covers a fraction of the remaining error → exponential
  // convergence with zero overshoot. PX4's attitude controller handles
  // the actual rate tracking (just like RC controller yaw).
  double step = (1.0 - par_.alpha_filter_dyaw) * diff;

  // Clamp step size to enforce max yaw rate
  double max_step = par_.w_max * par_.dc;
  step = std::clamp(step, -max_step, max_step);

  next_goal.yaw = previous_yaw_ + step;
  next_goal.dyaw = step / par_.dc;  // feedforward rate for PX4
  previous_yaw_ = next_goal.yaw;
}

// ----------------------------------------------------------------------------

void SANDO::logGoalEvent(
    const std::string& event,
    const RobotState& drone,
    const RobotState& goal,
    const Eigen::Vector3d& G_projected) {
  if (!par_.debug_verbose) return;
  static const std::string path = "/tmp/sando_goal_log.txt";
  std::ofstream f(path, std::ios::app);
  if (!f.is_open()) return;

  auto now = std::chrono::steady_clock::now();
  static auto t0 = now;
  double t = std::chrono::duration<double>(now - t0).count();

  f << std::fixed << std::setprecision(3) << "[" << t << "s] " << event << "\n"
    << "  drone_pos:  (" << drone.pos.x() << ", " << drone.pos.y() << ", " << drone.pos.z() << ")\n"
    << "  drone_vel:  (" << drone.vel.x() << ", " << drone.vel.y() << ", " << drone.vel.z() << ")\n"
    << "  drone_yaw:  " << drone.yaw << "\n"
    << "  term_goal:  (" << goal.pos.x() << ", " << goal.pos.y() << ", " << goal.pos.z() << ")\n"
    << "  G_project:  (" << G_projected.x() << ", " << G_projected.y() << ", " << G_projected.z()
    << ")\n"
    << "  status:     " << static_cast<int>(drone_status_)
    << " (0=YAWING,1=TRAVELING,2=GOAL_SEEN,3=GOAL_REACHED)\n"
    << "\n";
  f.close();
}

void SANDO::setTerminalGoal(const RobotState& term_goal) {
  std::lock_guard<std::mutex> lk(mtx_goal_reset_);
  ++goal_seq_;
  setTerminalGoalLocked(term_goal);
}

void SANDO::setTerminalGoalLocked(const RobotState& term_goal) {
  // Get the state
  RobotState local_state;
  getState(local_state);

  // Ignore duplicate goals — the goal_sender re-publishes every 2s for reliability,
  // but re-triggering YAWING clears the plan and stops the drone mid-flight. A duplicate is
  // accepted when the plan has ended (GOAL_REACHED) with the vehicle still short of the goal: a
  // ground vehicle that stalled or slipped is then planned again from where it is.
  if (terminal_goal_initialized_) {
    RobotState current_gterm;
    getGterm(current_gterm);
    const bool stopped_short =
        drone_status_ == DroneStatus::GOAL_REACHED &&
        (local_state.pos - term_goal.pos).head<2>().norm() > par_.goal_radius;
    if ((current_gterm.pos - term_goal.pos).norm() < 0.1 && !stopped_short) return;  // same goal, skip
    if (stopped_short) logGoalEvent("RESEND (stopped short)", local_state, term_goal, term_goal.pos);
  }

  // If the drone is already in TRAVELING or GOAL_SEEN state (i.e. mid-flight),
  // smoothly update the terminal goal without stopping.  The replanning timer
  // will pick up the new goal on the next cycle and replan toward it.
  if (terminal_goal_initialized_ &&
      (drone_status_ == DroneStatus::TRAVELING || drone_status_ == DroneStatus::GOAL_SEEN)) {
    setGterm(term_goal);
    p_hover_ = term_goal.pos;

    // Project the terminal goal to the sphere for the next replan
    mtx_G_.lock();
    G_.pos = sando_utils::projectPointToSphere(local_state.pos, term_goal.pos, par_.horizon);
    mtx_G_.unlock();

    logGoalEvent("SMOOTH_UPDATE (mid-flight)", local_state, term_goal, G_.pos);

    // Go back to TRAVELING if we were in GOAL_SEEN (since we have a new goal now)
    if (drone_status_ == DroneStatus::GOAL_SEEN) changeDroneStatus(DroneStatus::TRAVELING);

    return;
  }

  // First goal or drone is in YAWING/GOAL_REACHED: full initialization
  // Re-initialize plan from current state so that the first replan's
  // A point reflects the actual drone position (not the stale position
  // from when state_initialized_ was first set, e.g. z=0 on the ground).
  {
    RobotState tmp;
    tmp.pos = local_state.pos;
    tmp.vel = local_state.vel;
    tmp.accel = local_state.accel;
    tmp.yaw = local_state.yaw;

    mtx_plan_.lock();
    plan_.clear();
    plan_.push_back(tmp);
    ++plan_gen_;
    mtx_plan_.unlock();

    setA(tmp);
    setG(tmp);
  }

  // Set the terminal goal
  setGterm(term_goal);
  p_hover_ = term_goal.pos;

  // Reset previous_yaw_ to actual drone yaw so the first getDesiredYaw
  // during YAWING computes diff from the correct reference
  previous_yaw_ = local_state.yaw;

  // Reset replanning failure count so YAWING uses getDesiredYaw (not spinning mode)
  replanning_failure_count_ = 0;

  // Project the terminal goal to the sphere
  mtx_G_.lock();
  G_.pos = sando_utils::projectPointToSphere(local_state.pos, term_goal.pos, par_.horizon);
  mtx_G_.unlock();

  // Store the position and time where yawing starts so the drone holds this
  // point (not the continuously-drifting state) during rotation.
  yaw_start_pos_ = local_state.pos;
  yaw_start_time_ = std::chrono::steady_clock::now();

  // Start with YAWING: rotate to face terminal goal before planning
  // In interactive/sim mode, skip YAWING and go directly to TRAVELING
  if (par_.skip_initial_yawing) {
    changeDroneStatus(DroneStatus::TRAVELING);
    logGoalEvent("FULL_INIT (TRAVELING, skip_yaw)", local_state, term_goal, G_.pos);
  } else {
    changeDroneStatus(DroneStatus::YAWING);
    logGoalEvent("FULL_INIT (YAWING)", local_state, term_goal, G_.pos);
  }

  if (!terminal_goal_initialized_) terminal_goal_initialized_ = true;
}

// ----------------------------------------------------------------------------

void SANDO::changeDroneStatus(int new_status) {
  if (new_status == drone_status_) return;

  std::cout << "Changing DroneStatus from ";

  switch (drone_status_) {
    case DroneStatus::YAWING:
      std::cout << bold << "status_=YAWING" << reset;
      break;
    case DroneStatus::TRAVELING:
      std::cout << bold << "status_=TRAVELING" << reset;
      break;
    case DroneStatus::GOAL_SEEN:
      std::cout << bold << "status_=GOAL_SEEN" << reset;
      break;
    case DroneStatus::GOAL_REACHED:
      std::cout << bold << "status_=GOAL_REACHED" << reset;
      break;
    case DroneStatus::HOVER_AVOIDING:
      std::cout << bold << "status_=HOVER_AVOIDING" << reset;
      break;
  }

  std::cout << " to ";

  switch (new_status) {
    case DroneStatus::YAWING:
      std::cout << bold << "status_=YAWING" << reset;
      break;
    case DroneStatus::TRAVELING:
      std::cout << bold << "status_=TRAVELING" << reset;
      break;
    case DroneStatus::GOAL_SEEN:
      std::cout << bold << "status_=GOAL_SEEN" << reset;
      break;
    case DroneStatus::GOAL_REACHED:
      std::cout << bold << "status_=GOAL_REACHED" << reset;
      break;
    case DroneStatus::HOVER_AVOIDING:
      std::cout << bold << "status_=HOVER_AVOIDING" << reset;
      break;
  }

  std::cout << std::endl;

  drone_status_ = new_status;
}

// ----------------------------------------------------------------------------

bool SANDO::checkReadyToReplan() {
  bool map_init = hgp_manager_.isMapInitialized();
  bool kdtree_ok = !par_.use_hardware || kdtree_map_initialized_;

  return state_initialized_ && terminal_goal_initialized_ && map_init && kdtree_ok;
}

// ----------------------------------------------------------------------------

void SANDO::updateMapPtr(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& pclptr_map_in,
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& pclptr_unk_in) {
  const auto pclptr_map = toPlanningBand(pclptr_map_in);
  const auto pclptr_unk = toPlanningBand(pclptr_unk_in);
  if (par_.ackermann_plan_check_topic.empty()) updatePlanCheckGrid(pclptr_map_in);

  // 1) Atomically store the incoming clouds
  {
    std::lock_guard<std::mutex> lk(mtx_pclptr_map_);
    pclptr_map_ = pclptr_map;
  }
  {
    std::lock_guard<std::mutex> lk(mtx_pclptr_unk_);
    pclptr_unk_ = pclptr_unk;
  }

  // Build the KD-tree from the incoming occupied cloud so that
  // kdtree_map_initialized_ becomes true even before the first replan.
  // Without this, checkReadyToReplan() would block forever on hardware
  // because updateMap() (which also builds the kdtree) only runs inside
  // the replan loop — a chicken-and-egg problem.
  if (pclptr_map && !pclptr_map->points.empty() && !kdtree_map_initialized_) {
    std::lock_guard<std::mutex> lk(mtx_kdtree_map_);
    kdtree_map_.setInputCloud(pclptr_map);
    kdtree_map_initialized_ = true;
  }

  if (!hgp_manager_.isMapInitialized()) {
    updateMap(0.0);
  }
}

// ----------------------------------------------------------------------------

void SANDO::updateMap(double current_time) {
  // Update the map size
  RobotState local_state, local_G;
  getState(local_state);
  getG(local_G);
  computeMapSize(local_state.pos, local_G.pos);

  // Get dynamic obstacles' positions, bboxes, and traj_max_time
  vec_Vecf<3> obst_pos;
  vec_Vecf<3> obst_bbox;
  std::vector<vec_Vecf<3>> pred_samples;
  std::vector<float> pred_times;

  traj_max_time_ = computeObstPosAndTrajMaxTimeForMapUpdate(
      obst_pos, obst_bbox, pred_samples, pred_times, current_time);

  hgp_manager_.setDynamicPredictedSamples(pred_samples, pred_times);

  // time the map update
  MyTimer timer_map(true);

  // 2) map update
  {
    std::lock_guard<std::mutex> lk(mtx_pclptr_map_);
    std::lock_guard<std::mutex> lk2(mtx_pclptr_unk_);

    hgp_manager_.updateMap(
        wdx_, wdy_, wdz_, map_center_, pclptr_map_, pclptr_unk_, obst_pos, obst_bbox,
        traj_max_time_);

    if (par_.debug_verbose)
      std::cout << "Map update time: " << timer_map.getElapsedMicros() / 1000.0 << " ms"
                << std::endl;

    // 3) Known‐space KD‐tree
    if (pclptr_map_ && !pclptr_map_->points.empty()) {
      std::lock_guard<std::mutex> lk(mtx_kdtree_map_);
      kdtree_map_.setInputCloud(pclptr_map_);
      kdtree_map_initialized_ = true;
      hgp_manager_.updateVecOccupied(pclptr_to_vec(pclptr_map_));
    } else if (pclptr_map_) {
      // An empty map (nothing occupied, or the mapper was cleared): forget the old obstacles,
      // which the corridors would otherwise keep using. A fresh KD-tree finds no neighbours
      // (setInputCloud refuses an empty cloud, with an error message)
      std::lock_guard<std::mutex> lk(mtx_kdtree_map_);
      kdtree_map_ = pcl::KdTreeFLANN<pcl::PointXYZ>();
      hgp_manager_.updateVecOccupied(vec_Vec3f());
    } else {
      RCLCPP_WARN(
          rclcpp::get_logger("sando"),
          "updateMap: member pclptr_map_ was null; skipping KD-tree update");
    }
  }

  // 4) Unknown‐space KD‐tree
  {
    std::lock_guard<std::mutex> lk(mtx_pclptr_unk_);
    if (pclptr_unk_ && !pclptr_unk_->points.empty()) {
      std::lock_guard<std::mutex> lk(mtx_kdtree_unk_);
      kdtree_unk_.setInputCloud(pclptr_unk_);
      kdtree_unk_initialized_ = true;
      // merge known into unknown vector
      hgp_manager_.updateVecUnknownOccupied(pclptr_to_vec(pclptr_unk_));
      hgp_manager_.insertVecOccupiedToVecUnknownOccupied();
    } else if (pclptr_unk_) {
      // No unknown space: the unknown + occupied vector is just the occupied one, and a fresh
      // KD-tree finds no unknown neighbours
      std::lock_guard<std::mutex> lk(mtx_kdtree_unk_);
      kdtree_unk_ = pcl::KdTreeFLANN<pcl::PointXYZ>();
      hgp_manager_.updateVecUnknownOccupied(vec_Vec3f());
      hgp_manager_.insertVecOccupiedToVecUnknownOccupied();
    } else {
      RCLCPP_WARN(
          rclcpp::get_logger("sando"),
          "updateMap: member pclptr_unk_ was null; skipping KD‐tree update");
    }
  }
}

// ----------------------------------------------------------------------------

void SANDO::updateOccupancyMapPtr(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& pclptr_map) {
  // store the incoming clouds
  {
    std::lock_guard<std::mutex> lk(mtx_pclptr_map_);
    pclptr_map_ = toPlanningBand(pclptr_map);
  }
  if (par_.ackermann_plan_check_topic.empty()) updatePlanCheckGrid(pclptr_map);

  if (!hgp_manager_.isMapInitialized()) {
    updateOccupancyMap(0.0);
  }
}

// ----------------------------------------------------------------------------

void SANDO::updateOccupancyMap(double current_time) {
  // Update the map size
  RobotState local_state, local_G;
  getState(local_state);
  getG(local_G);
  computeMapSize(local_state.pos, local_G.pos);

  // Get dynamic obstacles' positions, bboxes, and traj_max_time
  vec_Vecf<3> obst_pos;
  vec_Vecf<3> obst_bbox;
  std::vector<vec_Vecf<3>> pred_samples;
  std::vector<float> pred_times;

  traj_max_time_ = computeObstPosAndTrajMaxTimeForMapUpdate(
      obst_pos, obst_bbox, pred_samples, pred_times, current_time);

  hgp_manager_.setDynamicPredictedSamples(pred_samples, pred_times);

  // 2) map update (unlocked)
  {
    std::lock_guard<std::mutex> lk(mtx_pclptr_map_);

    pcl::PointCloud<pcl::PointXYZ>::Ptr empty_pclptr_unk(new pcl::PointCloud<pcl::PointXYZ>());

    hgp_manager_.updateMap(
        wdx_, wdy_, wdz_, map_center_, pclptr_map_, empty_pclptr_unk, obst_pos, obst_bbox,
        traj_max_time_);

    // 3) Known‐space KD‐tree
    if (pclptr_map_ && !pclptr_map_->points.empty()) {
      std::lock_guard<std::mutex> lk(mtx_kdtree_map_);
      kdtree_map_.setInputCloud(pclptr_map_);
      kdtree_map_initialized_ = true;
      hgp_manager_.updateVecOccupied(pclptr_to_vec(pclptr_map_));
    } else if (pclptr_map_) {
      // An empty map (nothing occupied, or the mapper was cleared): forget the old obstacles,
      // which the corridors would otherwise keep using. A fresh KD-tree finds no neighbours
      // (setInputCloud refuses an empty cloud, with an error message)
      std::lock_guard<std::mutex> lk(mtx_kdtree_map_);
      kdtree_map_ = pcl::KdTreeFLANN<pcl::PointXYZ>();
      hgp_manager_.updateVecOccupied(vec_Vec3f());
    } else {
      RCLCPP_WARN(
          rclcpp::get_logger("sando"),
          "updateMap: member pclptr_map_ was null; skipping KD-tree update");
    }
  }
}

// ----------------------------------------------------------------------------

double SANDO::computeObstPosAndTrajMaxTimeForMapUpdate(
    vec_Vecf<3>& obst_pos,
    vec_Vecf<3>& obst_bbox,                  // bbox of each obstacle
    std::vector<vec_Vecf<3>>& pred_samples,  // [K][M]
    std::vector<float>& pred_times,          // [M], relative times from now
    double current_time) {
  obst_pos.clear();
  obst_bbox.clear();
  pred_samples.clear();
  pred_times.clear();

  std::vector<std::shared_ptr<DynTraj>> local_trajs;
  getTrajs(local_trajs);

  // 1) Filter obstacles and build obst_pos and obst_bbox in a consistent order
  std::vector<std::shared_ptr<DynTraj>> selected_trajs;
  selected_trajs.reserve(local_trajs.size());

  for (const auto& traj : local_trajs) {
    Eigen::Vector3d p = traj->eval(current_time);
    bool in_map = checkPointWithinMap(p);
    double dist = (p - state_.pos).norm();
    bool in_horizon = dist <= par_.horizon;
    if (!in_map || !in_horizon) {
      continue;
    }

    Eigen::Vector3d bbox = traj->bbox;  // Extract bbox from DynTraj
    if (par_.isAckermann()) {
      // Keep it if it reaches the planning band at any time within the planning horizon (an
      // obstacle moving vertically can enter the band after being below or above it now)
      const double Th = worst_traj_time_ * factors_.back();
      bool reaches = false;
      for (double dt = 0.0; dt <= Th + 1e-6 && !reaches; dt += 0.25) {
        Eigen::Vector3d q = traj->eval(current_time + dt), b = bbox;
        reaches = std::isfinite(q.z()) && obstacleToPlanningBand(q, b);
      }
      if (!reaches) continue;
      // Column on the plane
      p.z() = par_.ground_plane_z;
      bbox.z() = std::max(bbox.z(), par_.z_max - par_.z_min);
    }

    obst_pos.push_back(p);
    obst_bbox.push_back(bbox);
    selected_trajs.push_back(traj);
  }

  // Update obst_pos_ and obst_bbox_
  {
    std::lock_guard<std::mutex> lock(mtx_obst_pos_);
    obst_pos_ = obst_pos;
    obst_bbox_ = obst_bbox;
  }

  // 2) Horizon for map update (your existing “worst possible”)
  const double Th = worst_traj_time_ * factors_.back();  // [s]
  if (!(Th > 0.0) || selected_trajs.empty()) return Th;

  // 3) Build time samples between [0, Th]
  const double dt = 0.5;  // [s]
  int M = static_cast<int>(std::ceil(Th / dt)) + 1;
  // keep it bounded for cost (heat-map build is O(#voxels * K * M))
  M = std::max(5, std::min(M, 10));

  pred_times.resize(M);
  for (int j = 0; j < M; ++j) {
    const double a = (M == 1) ? 0.0 : (double)j / (double)(M - 1);
    pred_times[j] = static_cast<float>(a * Th);  // relative time from now
  }

  // 4) Sample each obstacle trajectory at (current_time + pred_times[j])
  pred_samples.resize(selected_trajs.size());
  for (size_t k = 0; k < selected_trajs.size(); ++k) {
    pred_samples[k].resize(M);
    for (int j = 0; j < M; ++j) {
      const double t_abs = current_time + (double)pred_times[j];
      Eigen::Vector3d pk = selected_trajs[k]->eval(t_abs);

      // NOTE: We do NOT drop samples outside the map, because the heat map
      // will simply have no effect there. But we must avoid NaNs.
      if (!std::isfinite(pk.x()) || !std::isfinite(pk.y()) || !std::isfinite(pk.z())) {
        // fallback: use current position (safe default)
        pk = selected_trajs[k]->eval(current_time);
      }

      if (par_.isAckermann()) pk.z() = par_.ground_plane_z;
      pred_samples[k][j] = pk;
    }
  }

  return Th;
}

// ----------------------------------------------------------------------------

std::shared_ptr<sando::VoxelMapUtil> SANDO::getMapUtilSharedPtr() {
  return hgp_manager_.getMapUtilSharedPtr();
}

// ----------------------------------------------------------------------------

void SANDO::setInitialPose(const geometry_msgs::msg::TransformStamped& init_pose) {
  init_pose_ = init_pose;

  // Extract and normalize quaternion
  Eigen::Quaterniond q(
      init_pose_.transform.rotation.w, init_pose_.transform.rotation.x,
      init_pose_.transform.rotation.y, init_pose_.transform.rotation.z);
  q.normalize();

  Eigen::Vector3d t(
      init_pose_.transform.translation.x, init_pose_.transform.translation.y,
      init_pose_.transform.translation.z);

  // Rotation matrix and its transpose (= inverse for orthogonal matrices)
  Eigen::Matrix3d R = q.toRotationMatrix();
  Eigen::Matrix3d R_T = R.transpose();

  // Forward transform: local → global  [R | t; 0 0 0 1]
  init_pose_transform_ = Eigen::Matrix4d::Identity();
  init_pose_transform_.block<3, 3>(0, 0) = R;
  init_pose_transform_.block<3, 1>(0, 3) = t;

  // Inverse transform: global → local  [R^T | -R^T * t; 0 0 0 1]
  // Using the analytic SE(3) inverse instead of general matrix inverse
  init_pose_transform_inv_ = Eigen::Matrix4d::Identity();
  init_pose_transform_inv_.block<3, 3>(0, 0) = R_T;
  init_pose_transform_inv_.block<3, 1>(0, 3) = -R_T * t;

  // Store rotation matrices
  init_pose_transform_rotation_ = R;
  init_pose_transform_rotation_inv_ = R_T;

  // Yaw offset
  yaw_init_offset_ = std::atan2(R(1, 0), R(0, 0));

  // Sanity check: M_inv * init_pos should give (0,0,0) in local frame
  Eigen::Vector4d t_homo(t.x(), t.y(), t.z(), 1.0);
  Eigen::Vector4d local_origin = init_pose_transform_inv_ * t_homo;
  double sanity_err = local_origin.head<3>().norm();
  if (sanity_err < 0.1) {
    std::cout << bold << green << "****** [SANDO] READY TO FLY ******" << reset << std::endl;
  } else {
    std::cout << "\033[1;31m"
              << "****** [SANDO] TRANSFORM SANITY CHECK FAILED ******"
              << "\033[0m" << std::endl;
    std::cout << "\033[1;31m"
              << "inv * init_pos = (" << local_origin[0] << ", " << local_origin[1] << ", "
              << local_origin[2] << ") [should be ~(0,0,0), err=" << sanity_err << "]"
              << "\033[0m" << std::endl;
  }

  init_pose_set_ = true;
}

// ----------------------------------------------------------------------------

// Apply the initial pose transformation to the pwp
void SANDO::applyInitiPoseTransform(PieceWisePol& pwp) {
  // Loop thru the intervals
  for (int i = 0; i < pwp.coeff_x.size(); i++) {
    // Loop thru a, b, c, and d
    for (int j = 0; j < 4; j++) {
      Eigen::Vector4d coeff;
      coeff[0] = pwp.coeff_x[i][j];
      coeff[1] = pwp.coeff_y[i][j];
      coeff[2] = pwp.coeff_z[i][j];
      coeff[3] = 1.0;

      // Apply multiplication
      coeff = init_pose_transform_ * coeff;

      // cout agent frame pose
      pwp.coeff_x[i][j] = coeff[0];
      pwp.coeff_y[i][j] = coeff[1];
      pwp.coeff_z[i][j] = coeff[2];
    }
  }
}

// ----------------------------------------------------------------------------

// Apply the inverse of initial pose transformation to the pwp
void SANDO::applyInitiPoseInverseTransform(PieceWisePol& pwp) {
  // Loop thru the intervals
  for (int i = 0; i < pwp.coeff_x.size(); i++) {
    // Loop thru a, b, c, and d
    for (int j = 0; j < 4; j++) {
      Eigen::Vector4d coeff;
      coeff[0] = pwp.coeff_x[i][j];
      coeff[1] = pwp.coeff_y[i][j];
      coeff[2] = pwp.coeff_z[i][j];
      coeff[3] = 1.0;

      // Apply multiplication
      coeff = init_pose_transform_inv_ * coeff;

      pwp.coeff_x[i][j] = coeff[0];
      pwp.coeff_y[i][j] = coeff[1];
      pwp.coeff_z[i][j] = coeff[2];
    }
  }
}

// ----------------------------------------------------------------------------

bool SANDO::goalReachedCheck() {
  if (checkReadyToReplan() && (drone_status_ == DroneStatus::GOAL_REACHED ||
                               drone_status_ == DroneStatus::HOVER_AVOIDING)) {
    return true;
  }
  return false;
}

// ----------------------------------------------------------------------------

bool SANDO::checkHoverAvoidance(double current_time) {
  RobotState local_state;
  getState(local_state);

  // Get current obstacle positions from trajs_
  std::vector<std::shared_ptr<DynTraj>> local_trajs;
  getTrajs(local_trajs);

  // Helper: check if a point is within d_trigger of any obstacle.
  // When lookahead=true, samples over a future time window to catch periodic orbits
  // (used for evasion goal validation). When lookahead=false, only checks the
  // obstacle's current position (used for return-to-hover decisions so the drone
  // returns as soon as the obstacle is visually clear).
  const double lookahead_window = 15.0;  // seconds into the future
  const double lookahead_step = 0.5;     // sampling interval
  auto isPointThreatened = [&](const Eigen::Vector3d& pt, bool lookahead = true) -> bool {
    for (size_t i = 0; i < local_trajs.size(); ++i) {
      // Always check the agent's actual reported position first
      if ((pt - local_trajs[i]->current_pos).norm() < par_.hover_avoidance_d_trigger) return true;

      // If lookahead enabled, also sample the predicted trajectory.
      // For PWP trajectories (agents), limit to the trajectory's valid time range
      // to avoid using stale endpoint extrapolation as a "future prediction".
      // For analytic trajectories (obstacles), use the full lookahead window.
      if (lookahead) {
        double t_end_lookahead = current_time + lookahead_window;
        if (local_trajs[i]->mode == DynTraj::Mode::Piecewise &&
            !local_trajs[i]->pwp.times.empty()) {
          t_end_lookahead = std::min(t_end_lookahead, local_trajs[i]->pwp.times.back());
        }
        for (double t = current_time; t <= t_end_lookahead; t += lookahead_step) {
          Eigen::Vector3d p_obs = local_trajs[i]->eval(t);
          if ((pt - p_obs).norm() < par_.hover_avoidance_d_trigger) return true;
        }
      }
    }
    return false;
  };

  // Compute repulsion vector from drone's current position
  Eigen::Vector3d n_total = Eigen::Vector3d::Zero();
  double closest_dist = 1e9;
  for (const auto& traj : local_trajs) {
    // Use the agent's actual reported position for repulsion
    Eigen::Vector3d p_obs = traj->current_pos;
    Eigen::Vector3d r_i = local_state.pos - p_obs;
    double dist_i = r_i.norm();
    closest_dist = std::min(closest_dist, dist_i);

    if (dist_i < par_.hover_avoidance_d_trigger && dist_i > 1e-6) {
      double w_i = 1.0 / (dist_i * dist_i);
      n_total += w_i * (r_i / dist_i);
    }
  }

  if (n_total.norm() > par_.hover_avoidance_min_repulsion_norm) {
    // Store hover position once when first entering avoidance
    if (drone_status_ != DroneStatus::HOVER_AVOIDING) {
      RobotState temp_gterm;
      getGterm(temp_gterm);
      p_hover_ = temp_gterm.pos;
      changeDroneStatus(DroneStatus::HOVER_AVOIDING);
    }

    // Compute evasion goal — push away from current position (not p_hover_)
    Eigen::Vector3d direction = n_total.normalized();

    // 2D mode: zero out vertical component so avoidance stays at current altitude
    if (par_.hover_avoidance_2d) direction.z() = 0.0;

    // Re-normalize after zeroing z (guard against degenerate case)
    if (direction.norm() < 1e-6)
      direction = Eigen::Vector3d(1.0, 0.0, 0.0);
    else
      direction.normalize();

    Eigen::Vector3d p_evasion = local_state.pos + par_.hover_avoidance_h * direction;

    // In 2D mode keep the drone's current altitude; otherwise clamp to safe range
    if (par_.hover_avoidance_2d)
      p_evasion.z() = local_state.pos.z();
    else
      p_evasion.z() = std::max(par_.z_min + 0.5, std::min(p_evasion.z(), par_.z_max - 0.5));

    // Reject evasion goal if it's still inside an obstacle's d_trigger
    if (isPointThreatened(p_evasion, true)) {
      // Try rotated directions to escape
      const std::vector<double> angles = {M_PI / 6, -M_PI / 6, M_PI / 3, -M_PI / 3,
                                          M_PI / 2, -M_PI / 2, M_PI};
      bool found_safe = false;
      for (double angle : angles) {
        double cos_a = std::cos(angle), sin_a = std::sin(angle);
        Eigen::Vector3d rotated_dir(
            direction.x() * cos_a - direction.y() * sin_a,
            direction.x() * sin_a + direction.y() * cos_a, direction.z());
        Eigen::Vector3d candidate =
            local_state.pos + par_.hover_avoidance_h * rotated_dir.normalized();
        if (par_.hover_avoidance_2d)
          candidate.z() = local_state.pos.z();
        else
          candidate.z() = std::max(par_.z_min + 0.5, std::min(candidate.z(), par_.z_max - 0.5));
        if (!isPointThreatened(candidate, true) && !checkIfPointOccupied(Vec3f(candidate))) {
          p_evasion = candidate;
          found_safe = true;
          break;
        }
      }
      if (!found_safe) return false;  // can't find safe evasion point, stay put
    }

    // Also reject if evasion point hits a static obstacle
    if (checkIfPointOccupied(Vec3f(p_evasion))) {
      const std::vector<double> angles = {M_PI / 6,  -M_PI / 6, M_PI / 3,
                                          -M_PI / 3, M_PI / 2,  -M_PI / 2};
      bool found_free = false;
      for (double angle : angles) {
        double cos_a = std::cos(angle), sin_a = std::sin(angle);
        Eigen::Vector3d rotated_dir(
            direction.x() * cos_a - direction.y() * sin_a,
            direction.x() * sin_a + direction.y() * cos_a, direction.z());
        Eigen::Vector3d candidate =
            local_state.pos + par_.hover_avoidance_h * rotated_dir.normalized();
        if (par_.hover_avoidance_2d)
          candidate.z() = local_state.pos.z();
        else
          candidate.z() = std::max(par_.z_min + 0.5, std::min(candidate.z(), par_.z_max - 0.5));
        if (!checkIfPointOccupied(Vec3f(candidate)) && !isPointThreatened(candidate, true)) {
          p_evasion = candidate;
          found_free = true;
          break;
        }
      }
      if (!found_free) return false;
    }

    // Set evasion goal
    RobotState evasion_goal;
    evasion_goal.setPos(p_evasion.x(), p_evasion.y(), p_evasion.z());
    setGterm(evasion_goal);

    mtx_G_.lock();
    G_.pos = sando_utils::projectPointToSphere(local_state.pos, p_evasion, par_.horizon);
    mtx_G_.unlock();

    return true;  // continue with replanning
  } else if (drone_status_ == DroneStatus::HOVER_AVOIDING) {
    // Obstacles cleared from drone's current position.
    // Only return to p_hover_ if it's also clear of all obstacles.
    if (isPointThreatened(p_hover_, false)) {
      // p_hover_ is still unsafe — stay at current position and keep waiting.
      // Do NOT overwrite p_hover_; the obstacle will eventually move away.
      return false;
    }

    // Safe to return to original hover position
    RobotState hover_goal;
    hover_goal.setPos(p_hover_.x(), p_hover_.y(), p_hover_.z());
    setGterm(hover_goal);

    mtx_G_.lock();
    G_.pos = sando_utils::projectPointToSphere(local_state.pos, p_hover_, par_.horizon);
    mtx_G_.unlock();

    // Stay in HOVER_AVOIDING — drone is back at hover position but keeps monitoring
    return true;
  }

  // No obstacles nearby — stay in HOVER_AVOIDING (ready to dodge)
  return false;
}