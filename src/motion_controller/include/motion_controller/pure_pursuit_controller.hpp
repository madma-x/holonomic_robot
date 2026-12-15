#ifndef MOTION_CONTROLLER__PURE_PURSUIT_CONTROLLER_HPP_
#define MOTION_CONTROLLER__PURE_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace motion_controller
{

class PurePursuitController : public nav2_core::Controller
{
public:
  PurePursuitController() = default;
  ~PurePursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  bool cancel() override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  struct LookaheadPoint
  {
    double x {0.0};
    double y {0.0};
    double heading {0.0};
  };

  static double clamp(double value, double min_value, double max_value);
  static double normalizeAngle(double angle);
  static double euclideanDistance(
    const geometry_msgs::msg::PoseStamped & a,
    const geometry_msgs::msg::PoseStamped & b);

  size_t findClosestPathIndex(const geometry_msgs::msg::PoseStamped & pose) const;
  LookaheadPoint findLookaheadPoint(size_t closest_index, double lookahead_distance) const;
  // Fixed docking line for the final approach, derived from the PLAN's own
  // geometry (not the robot's current, possibly already-drifted pose) - the
  // direction from the point docking_lookback_dist_ back along the path to
  // the goal. Cached once per setPlan() so the line doesn't wobble tick to
  // tick as the robot corrects onto it. Falls back to the goal orientation
  // if the plan is shorter than docking_lookback_dist_ (nothing to measure).
  void updateApproachAxis();
  // Ramps (vx_world, vy_world, wz) toward the target at max_a_/max_aw_,
  // holding the ramped state in last_vx_world_/last_vy_world_/last_wz_, then
  // converts to a body-frame Twist using `yaw` for the output. World-frame
  // so a previous tick's command (captured at a different yaw) doesn't fight
  // the current rotation the way ramping in body frame did.
  geometry_msgs::msg::Twist applyAccelerationLimits(
    double target_vx_world, double target_vy_world, double target_wz,
    double yaw, double dt);
  geometry_msgs::msg::Twist applyOutputFrameTransform(
    const geometry_msgs::msg::Twist & input_cmd) const;
  bool isPathLocallyValid(size_t closest_index) const;

  // Holonomic local avoidance (DWA-style): samples candidate world-frame
  // (vx, vy, wz) around Pure Pursuit's desired command, forward-simulates
  // each over a short horizon, rejects any whose swept footprint collides
  // with the live local costmap, and returns the lowest-cost survivor via
  // the safe_* out-params. Falls through to a controlled deceleration (not
  // the raw desired command) when no candidate is collision-free - never a
  // silent unprotected pass-through. Returns false exactly in that
  // no-safe-candidate case (safe_* is still a valid, feasible command).
  bool selectSafeVelocity(
    double desired_vx_world, double desired_vy_world, double desired_wz,
    double x, double y, double yaw, double dt,
    double & safe_vx_world, double & safe_vy_world, double & safe_wz);
  // Refresh obstacle_x_/y_/vx_/vy_ from the latest /opponent/estimate,
  // moved forward by its age (stamp = last sighting), so selectSafeVelocity
  // checks candidates against where the opponent is predicted to be.
  void updateObstacleEstimate();
  // RViz view of mechanism 2 (the predicted-opponent disk, independent of
  // the costmap's own inflation gradient - see chat): tracked position,
  // predicted position at the prediction horizon, and the hard-stop /
  // caution circles actually used to reject candidates. Lets the two
  // mechanisms' extents be visually compared instead of only inferred from
  // parameter values.
  void publishOpponentDebug(double robot_circumradius);
  // RViz view of mechanism 1's margins: the robot's actual footprint
  // outline, dilated by avoidance_min_clearance_m (hard-reject) and by
  // + avoidance_caution_margin_m (caution, scored not rejected) - the same
  // two distances footprintCollides checks against the costmap, drawn
  // around the real footprint shape instead of a fixed circle, so this and
  // publishOpponentDebug's disks can be visually compared side by side.
  void publishFootprintDebug(
    double x, double y, double theta,
    const std::vector<geometry_msgs::msg::Point> & footprint);
  // Mechanism 2 otherwise only ever runs inside computeVelocityCommands,
  // which Nav2 only calls while a FollowPath goal is active - so there's
  // no way to watch the opponent tracker/prediction settle (and check it's
  // not jerky) without also having our own robot actively driving, which
  // confounds exactly the rolling-window-jitter question that matters.
  // This timer runs updateObstacleEstimate + the debug publishers on their
  // own schedule regardless of whether Nav2 is currently commanding
  // anything, using a direct TF lookup for the robot pose (the same
  // approach table_sim's goal_driver.py uses) instead of the pose
  // computeVelocityCommands is normally handed.
  void obstacleTrackingTimerCallback();
  rclcpp::TimerBase::SharedPtr obstacle_tracking_timer_;
  double opponent_tracking_rate_hz_ {10.0};
  // Guards obstacle_x_/y_/vx_/vy_/has_obstacle_estimate_/opponent_msg_,
  // now written from two places (computeVelocityCommands' thread and this
  // timer's callback) instead of one.
  std::mutex obstacle_mutex_;
  // declare_parameter only seeds the initial value - without this, `ros2
  // param set` updates the parameter server but every tunable in this file
  // keeps running on whatever was read once in configure(), which is no
  // good for tuning the avoidance layer live against a running sim.
  rcl_interfaces::msg::SetParametersResult onParameterUpdate(
    const std::vector<rclcpp::Parameter> & parameters);
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_handle_;

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::Logger logger_ {rclcpp::get_logger("PurePursuitController")};
  std::string plugin_name_;

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr lookahead_pub_;
  // the path this controller is following (setPlan: Nav2 legs and the strategy's FollowPath alike),
  // recorded with the look-ahead point to measure path tracking in replays
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr opponent_debug_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr footprint_debug_pub_;

  nav_msgs::msg::Path global_plan_;
  mutable size_t last_closest_index_ {0};

  geometry_msgs::msg::Twist last_cmd_;
  rclcpp::Time last_cmd_time_;
  bool was_cancelled_ {false};

  // Acceleration-ramp state, in the WORLD frame (see applyAccelerationLimits).
  double last_vx_world_ {0.0};
  double last_vy_world_ {0.0};
  double last_wz_ {0.0};

  double base_max_vx_ {0.3};
  double base_max_vy_ {0.3};
  // Isotropic speed ceiling. max_vx/max_vy alone describe a SQUARE in body
  // frame, so the achievable speed along a fixed world direction swung by up
  // to sqrt(2) as the robot rotated, and clipping one component but not the
  // other bent the commanded direction away from the lookahead bearing -
  // i.e. rotating changed where the robot actually went. 0 = derive from
  // min(max_vx, max_vy).
  double max_v_ {0.0};
  double max_wz_ {1.5};
  // Isotropic accel ceiling too - max_ax_/max_ay_ had the identical per-axis
  // problem the clamp did (worse: ramping a stale-yaw body-frame last
  // command against separate x/y limits actively fought rotation, throttling
  // translation the faster the robot turned). 0 = derive from min(max_ax,
  // max_ay) for a one-release migration path from the old two params.
  double max_a_ {0.0};
  double max_ax_ {1.5};
  double max_ay_ {1.5};
  double max_aw_ {3.0};

  double lookahead_dist_ {0.35};
  double lookahead_time_ {0.6};
  double min_lookahead_ {0.20};
  double max_lookahead_ {0.80};

  double k_xy_ {1.4};
  double k_theta_ {1.2};

  // Terminal yaw stage: once within goal_dist_tolerance_ of the goal but
  // still outside goal_yaw_tolerance_, hold position and turn. Nav2's own
  // SimpleGoalChecker is configured with a loose yaw tolerance on purpose
  // (it would otherwise block the "arrived" transition while this finishes),
  // so without this the requested goal orientation is never actually
  // delivered - which is exactly what used to happen: both tolerances were
  // declared, read, and then never used anywhere.
  double goal_dist_tolerance_ {0.05};
  double goal_yaw_tolerance_ {0.175};   // 10 deg

  // Terminal docking stage: inside docking_distance_ of the goal, steer in
  // the approach-axis frame (along-track toward the goal, cross-track back
  // onto the fixed docking line from updateApproachAxis()) instead of
  // chasing the pure-pursuit lookahead point. Pure pursuit's lookahead point
  // sits ON the path, so once the robot carries side velocity INTO the dock
  // (e.g. handed off from a curved upstream segment) the lookahead-derived
  // command only ever asks for whatever residual position error remains -
  // small near the goal - while the real lateral momentum is governed solely
  // by the general accel ramp, which isn't tied to how far off the docking
  // line the robot actually is. Separating cross-track from along-track lets
  // k_lateral_ correct that offset directly instead of waiting on it to show
  // up as position error against a moving lookahead target.
  bool docking_enabled_ {true};
  double docking_distance_ {0.3};
  double docking_lookback_dist_ {0.4};
  // 0 = derive from k_xy_ (same sentinel convention as max_v_/max_a_ above).
  double k_lateral_ {0.0};

  // Docking next to an opponent that sits BEYOND what we dock to (e.g. the
  // other side of a centre stack): its disk must not stop the last cm.
  // Active only inside the terminal docking stage, see updateDockRelax().
  bool dock_opp_behind_enabled_ {true};
  double dock_opp_behind_min_m_ {0.08};      // opp this much past the goal along the axis
  double dock_opp_lateral_max_m_ {0.30};     // and within this of the approach line
  double dock_opp_radius_m_ {0.12};          // real opponent half-size while relaxed
  double dock_opp_min_along_m_ {0.30};       // opp centre cannot be nearer than this to the goal along the axis (stack between)
  bool dock_relax_active_ {false};
  // Docking stage on a straight (strategy FollowPath) plan: the safety filter
  // only picks velocities along the dock line (see updateDockLine()).
  bool dock_hold_line_ {true};
  bool plan_is_straight_ {false};
  bool dock_line_active_ {false};
  double dock_line_log_opp_along_ {0.0};
  double dock_opp_cur_along_ {0.0};          // diagnostics: opp (current) along axis rel. to goal
  double dock_opp_cur_cross_ {0.0};
  void updateDockLine(double dist_to_goal);
  double dock_goal_x_ {0.0};
  double dock_goal_y_ {0.0};
  void updateDockRelax(double x, double y, double goal_x, double goal_y, double dist_to_goal);

  bool has_approach_axis_ {false};
  double approach_axis_x_ {1.0};
  double approach_axis_y_ {0.0};

  double output_rotate_deg_ {0.0};
  bool output_invert_x_ {false};
  bool output_invert_y_ {false};
  bool output_invert_wz_ {false};
  bool enable_local_path_validity_check_ {true};
  double local_path_check_distance_ {0.8};
  int local_path_invalid_cost_threshold_ {253};
  bool local_path_unknown_is_invalid_ {true};
  bool publish_lookahead_point_ {true};
  std::string lookahead_topic_ {"/debug/lookahead_point"};
  bool publish_opponent_debug_ {true};
  std::string opponent_debug_topic_ {"/debug/opponent_prediction"};
  bool publish_footprint_debug_ {true};
  std::string footprint_debug_topic_ {"/debug/avoidance_footprint"};

  // Opt-in (default off): other configs (e.g. the real robot's) keep today's
  // behaviour - enable_local_path_validity_check_'s throw-and-let-Nav2-
  // recover - until this is explicitly turned on for them. When on, it
  // supersedes that check entirely (see computeVelocityCommands): a single
  // whole-path-ahead-or-nothing validity test can't react gracefully to a
  // fast-closing obstacle the way per-cycle candidate re-selection can.
  bool local_avoidance_enabled_ {false};
  double avoidance_prediction_horizon_s_ {0.6};
  double avoidance_simulation_dt_s_ {0.1};
  // Halved from 5/5/3 (Max's request - the single biggest cost in a loop
  // that was missing controller_server's 20Hz deadline, see
  // the old costmap-cell check): candidate count drops from 5*5*3+2=77 to
  // 3*3*3+2=29, keeping a centre + 2 edge samples per axis (still covers
  // "brake harder/softer" and "left/right/straight" without the full 5-wide
  // grid's finer gradations).
  int avoidance_vx_samples_ {3};
  int avoidance_vy_samples_ {3};
  int avoidance_wz_samples_ {3};
  double avoidance_min_clearance_m_ {0.03};
  double avoidance_caution_margin_m_ {0.15};
  double avoidance_weight_goal_ {1.0};
  double avoidance_weight_smooth_ {0.3};
  double avoidance_weight_obstacle_ {0.5};
  // Off: the per-step opponent check is skipped (speed cap only) and
  // /debug/opponent_prediction publishes DELETEALL only.
  bool opponent_prediction_enabled_ {true};
  // Halved from 0.25/0.1 (Max's request - mechanism 2 was too big even at
  // full speed-scaled effect).
  double opponent_radius_m_ {0.125};
  double opponent_safety_margin_m_ {0.05};
  // The safety margin around the opponent grows with its speed: none at or
  // below opponent_speed_deadband_m_s_ (a parked opponent only gets
  // opponent_radius_m_ + avoidance_min_clearance_m_), the full
  // opponent_safety_margin_m_ at or above opponent_speed_full_effect_m_s_.
  double opponent_speed_deadband_m_s_ {0.1};
  double opponent_speed_full_effect_m_s_ {0.6};
  // Simple adaptive speed limit: caps max_v as the robot's distance to the
  // opponent's CURRENT (not predicted) position shrinks, independent of
  // whether the opponent is moving - approaching an obstacle slowly gives
  // both mechanisms more reaction room regardless of its own speed. Full
  // speed at/beyond contact-radius + opponent_speed_limit_range_m_, ramping
  // down to opponent_speed_limit_min_scale_ * max_v at contact radius.
  bool opponent_speed_limit_enabled_ {true};
  double opponent_speed_limit_range_m_ {0.6};
  double opponent_speed_limit_min_scale_ {0.35};
  // /opponent/estimate older than this (since the last sighting) -> no
  // opponent: the controller stops reacting to a stale position.
  double opponent_estimate_timeout_s_ {1.0};

  bool has_obstacle_estimate_ {false};
  double obstacle_x_ {0.0};
  double obstacle_y_ {0.0};
  double obstacle_vx_ {0.0};
  double obstacle_vy_ {0.0};

  // The opponent comes from opponent_node (/opponent/estimate: position,
  // velocity, header.stamp = last sighting), the single source shared with
  // the strategy - not re-derived from costmap cells any more (that added
  // ~0.3 s and a noisy velocity). updateObstacleEstimate() moves it forward
  // by its age. Guarded by obstacle_mutex_.
  std::string opponent_estimate_topic_ {"/opponent/estimate"};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr opponent_sub_;
  nav_msgs::msg::Odometry::SharedPtr opponent_msg_;

  double speed_limit_scale_ {1.0};
};

}  // namespace motion_controller

#endif  // MOTION_CONTROLLER__PURE_PURSUIT_CONTROLLER_HPP_
