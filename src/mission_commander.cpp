#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/command_tol.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <cmath>
#include <memory>

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

enum class MissionState {
  IDLE,
  ARMING,
  TAKEOFF,
  NAVIGATING_TO_B,
  FAILSAFE_RTL,
  EMERGENCY_LAND,
  DONE
};

class MissionCommander : public rclcpp::Node
{
public:
  MissionCommander() : Node("mission_commander")
  {
    // ---- Parameters ----
    takeoff_altitude_     = declare_parameter("takeoff_altitude", 5.0);     // meters
    power_constant_       = declare_parameter("power_constant_Pm", 1.2);   // % battery per meter flown, BENCH-TEST to calibrate
    safety_margin_pct_    = declare_parameter("safety_margin_pct", 15.0);  // S, percent safety margin
    battery_check_hz_     = declare_parameter("battery_check_hz", 10.0);   // Bingo Fuel Thread frequency
    return_path_multiplier_ = declare_parameter("return_path_multiplier", 3.0);
    // ^ Conservative multiplier on straight-line return distance. A straight-line
    //   distance_to_A understates the real Nav2 return path in a maze-like indoor
    //   environment, where the actual path can be several times longer than line-of-sight.
    pose_timeout_ms_      = declare_parameter("pose_timeout_ms", 200);     // Stale Pose Failsafe
    costmap_timeout_ms_   = declare_parameter("costmap_timeout_ms", 200); // Costmap Timeout Failsafe
    watchdog_check_hz_    = declare_parameter("watchdog_check_hz", 10.0);

    // ---- Point A: Home / Launch position (local frame) ----
    point_a_.pose.position.x = 0.0;
    point_a_.pose.position.y = 0.0;
    point_a_.pose.position.z = takeoff_altitude_;
    point_a_.header.frame_id = "map";

    // ---- Point B: Destination (local frame) ----
    point_b_.pose.position.x = 10.0;
    point_b_.pose.position.y = 10.0;
    point_b_.pose.position.z = takeoff_altitude_;
    point_b_.header.frame_id = "map";

    // ---- MAVROS service clients ----
    arming_client_   = create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    takeoff_client_  = create_client<mavros_msgs::srv::CommandTOL>("/mavros/cmd/takeoff");
    land_client_     = create_client<mavros_msgs::srv::CommandTOL>("/mavros/cmd/land");
    set_mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

    // ---- Nav2 action client ----
    nav_to_pose_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    // ---- Subscriptions: SensorDataQoS for MAVROS BEST_EFFORT compatibility ----
    auto sensor_qos = rclcpp::SensorDataQoS();

    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "/mavros/battery", sensor_qos,
      std::bind(&MissionCommander::batteryCallback, this, std::placeholders::_1));

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/mavros/local_position/pose", sensor_qos,
      std::bind(&MissionCommander::poseCallback, this, std::placeholders::_1));

    state_sub_ = create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", sensor_qos,
      std::bind(&MissionCommander::stateCallback, this, std::placeholders::_1));

    // ---- Costmap Timeout Failsafe: monitor Engineer 3's octomap feed for staleness ----
    // We don't need the actual point cloud data here, only its arrival timestamps —
    // this tells us whether STVL's input is still alive without duplicating costmap logic.
    octomap_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/octomap_point_cloud_centers", sensor_qos,
      std::bind(&MissionCommander::octomapCallback, this, std::placeholders::_1));

    // ---- Trigger service: one command starts the whole mission ----
    start_service_ = create_service<std_srvs::srv::Trigger>(
      "/mission_commander/start",
      std::bind(&MissionCommander::handleStartTrigger, this,
                std::placeholders::_1, std::placeholders::_2));

    // ---- Bingo Fuel Thread: 10Hz battery supervisor loop ----
    battery_timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / battery_check_hz_)),
      std::bind(&MissionCommander::batteryWatchdog, this));

    // ---- Data Watchdog Thread: stale pose + stale costmap checks ----
    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / watchdog_check_hz_)),
      std::bind(&MissionCommander::dataWatchdog, this));

    RCLCPP_INFO(get_logger(), "Mission Commander ready. Call /mission_commander/start to begin.");
    RCLCPP_INFO(get_logger(), "Navigation: Nav2 (SmacPlannerHybrid + STVL costmap), respects partial map knowledge.");
    RCLCPP_INFO(get_logger(), "Failsafe action: PX4 native RTL mode via VEHICLE_CMD_DO_SET_MODE.");
    RCLCPP_INFO(get_logger(), "Watchdogs: pose timeout %dms, costmap timeout %dms, return-path multiplier x%.1f.",
                pose_timeout_ms_, costmap_timeout_ms_, return_path_multiplier_);
  }

private:
  // ================= STATE =================
  MissionState state_{MissionState::IDLE};
  geometry_msgs::msg::PoseStamped point_a_, point_b_;
  geometry_msgs::msg::PoseStamped current_pose_;
  bool has_pose_{false};
  bool connected_{false};
  bool armed_{false};

  double current_battery_pct_{100.0};
  double distance_flown_{0.0};
  double takeoff_altitude_;
  double power_constant_;
  double safety_margin_pct_;
  double battery_check_hz_;
  double return_path_multiplier_;
  int pose_timeout_ms_;
  int costmap_timeout_ms_;
  double watchdog_check_hz_;
  bool mission_active_{false};
  bool failsafe_triggered_{false};
  bool emergency_triggered_{false};

  rclcpp::Time last_pose_time_;
  rclcpp::Time last_costmap_time_;
  bool has_costmap_data_{false};

  rclcpp::TimerBase::SharedPtr altitude_wait_timer_;
  GoalHandle::SharedPtr current_goal_handle_;
  bool goal_active_{false};  // true only while a Nav2 goal is outstanding and cancellable
  MissionState target_state_;

  // ================= ROS HANDLES =================
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
  rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr takeoff_client_;
  rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr land_client_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_to_pose_client_;

  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr octomap_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::TimerBase::SharedPtr battery_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  // ================= CALLBACKS =================
  void batteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
  {
    current_battery_pct_ = msg->percentage * 100.0;
  }

  void stateCallback(const mavros_msgs::msg::State::SharedPtr msg)
  {
    connected_ = msg->connected;
    armed_ = msg->armed;
  }

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (has_pose_) {
      double dx = msg->pose.position.x - current_pose_.pose.position.x;
      double dy = msg->pose.position.y - current_pose_.pose.position.y;
      double dz = msg->pose.position.z - current_pose_.pose.position.z;
      distance_flown_ += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    current_pose_ = *msg;
    has_pose_ = true;
    last_pose_time_ = now();
  }

  void octomapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr /*msg*/)
  {
    // We only care about arrival time, not contents — STVL already consumes
    // the data for the actual costmap. This is purely a liveness check.
    has_costmap_data_ = true;
    last_costmap_time_ = now();
  }

  // ================= MISSION TRIGGER =================
  void handleStartTrigger(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (mission_active_) {
      res->success = false;
      res->message = "Mission already running.";
      return;
    }
    res->success = true;
    res->message = "Mission started: arm -> takeoff -> Nav2 navigate A(0,0) to B(10,10) at 5m.";
    mission_active_ = true;
    failsafe_triggered_ = false;
    emergency_triggered_ = false;
    distance_flown_ = 0.0;
    last_pose_time_ = now();
    last_costmap_time_ = now();
    startArmSequence();
  }

  // ================= ARM + TAKEOFF =================
  void startArmSequence()
  {
    state_ = MissionState::ARMING;
    if (!arming_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Arming service not ready.");
      mission_active_ = false;
      return;
    }
    auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    req->value = true;
    arming_client_->async_send_request(req,
      [this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
        auto resp = future.get();
        if (resp->success) {
          RCLCPP_INFO(get_logger(), "Armed. Commencing takeoff to %.1f m.", takeoff_altitude_);
          startTakeoff();
        } else {
          RCLCPP_ERROR(get_logger(), "Arming failed.");
          mission_active_ = false;
        }
      });
  }

  void startTakeoff()
  {
    state_ = MissionState::TAKEOFF;
    auto req = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    req->altitude = takeoff_altitude_;
    // NOTE: hardcoded to SITL's default home position (Zurich) for simulation testing.
    // For real flight, this MUST be replaced with the drone's actual GPS lock at arm time
    // (read from /mavros/global_position/global), not a fixed value.
    req->latitude = 47.397971; req->longitude = 8.546164; req->min_pitch = 0; req->yaw = 0;
    takeoff_client_->async_send_request(req,
      [this](rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedFuture future) {
        auto resp = future.get();
        if (resp->success) {
          RCLCPP_INFO(get_logger(), "Takeoff command accepted. Waiting to reach altitude...");
          checkAltitudeReached();
        } else {
          RCLCPP_ERROR(get_logger(), "Takeoff failed.");
          mission_active_ = false;
        }
      });
  }

  void checkAltitudeReached()
  {
    altitude_wait_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
      if (has_pose_ && current_pose_.pose.position.z >= (takeoff_altitude_ - 0.3)) {
        RCLCPP_INFO(get_logger(), "Altitude reached (%.1fm). Switching to OFFBOARD, handing off to Nav2.",
                    takeoff_altitude_);
        setOffboardMode();
        sendNavGoal(point_b_, MissionState::NAVIGATING_TO_B);
      }
    });
  }

  void setOffboardMode()
  {
    auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    req->custom_mode = "OFFBOARD";
    set_mode_client_->async_send_request(req,
      [this](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
        auto resp = future.get();
        if (!resp->mode_sent) {
          RCLCPP_WARN(get_logger(), "OFFBOARD mode request not accepted, retrying may be needed.");
        }
      });
  }

  // ================= NAV2 GOAL =================
  void sendNavGoal(const geometry_msgs::msg::PoseStamped & target, MissionState next_state)
  {
    if (altitude_wait_timer_) altitude_wait_timer_->cancel();

    if (!nav_to_pose_client_->wait_for_action_server(std::chrono::seconds(3))) {
      RCLCPP_ERROR(get_logger(), "Nav2 action server not available. Is bt_navigator running?");
      mission_active_ = false;
      return;
    }

    state_ = next_state;
    target_state_ = next_state;

    NavigateToPose::Goal goal_msg;
    goal_msg.pose = target;
    goal_msg.pose.header.stamp = now();

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    send_goal_options.goal_response_callback =
      [this](const GoalHandle::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_ERROR(get_logger(), "Nav2 goal was rejected.");
          mission_active_ = false;
          goal_active_ = false;
        } else {
          current_goal_handle_ = handle;
          goal_active_ = true;
          RCLCPP_INFO(get_logger(), "Nav2 goal accepted, planning within known costmap.");
        }
      };

    send_goal_options.result_callback =
      [this](const GoalHandle::WrappedResult & result) {
        handleNavResult(result);
      };

    nav_to_pose_client_->async_send_goal(goal_msg, send_goal_options);

    RCLCPP_INFO(get_logger(), "Goal sent: (%.1f, %.1f, %.1f). Nav2 will plan as far as the known map allows.",
                target.pose.position.x, target.pose.position.y, target.pose.position.z);
  }

  void handleNavResult(const GoalHandle::WrappedResult & result)
  {
    goal_active_ = false;  // goal has reached a terminal state either way — no longer cancellable

    if (failsafe_triggered_ || emergency_triggered_) return;

    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      if (target_state_ == MissionState::NAVIGATING_TO_B) {
        RCLCPP_INFO(get_logger(), "Reached Point B successfully. Mission complete.");
        state_ = MissionState::DONE;
        mission_active_ = false;
      }
    } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
      RCLCPP_INFO(get_logger(), "Nav2 goal canceled (expected during failsafe/emergency handoff).");
    } else {
      RCLCPP_WARN(get_logger(),
        "Nav2 goal did not succeed (code=%d). Check octomap/costmap coverage toward the goal.",
        static_cast<int>(result.code));
    }
  }

  // ================= BINGO FUEL THREAD: 10Hz battery supervisor =================
  // E_required accounts for the fact that a real Nav2 return path through a
  // maze-like indoor environment is typically much longer than the straight-line
  // distance back to A. We apply a conservative multiplier rather than assuming
  // line-of-sight distance, since the planner's actual path is not known in advance.
  void batteryWatchdog()
  {
    if (!mission_active_ || failsafe_triggered_ || emergency_triggered_) return;
    if (state_ != MissionState::NAVIGATING_TO_B) return;

    double dist_to_a_straight_line = 0.0;
    if (has_pose_) {
      double dx = current_pose_.pose.position.x - point_a_.pose.position.x;
      double dy = current_pose_.pose.position.y - point_a_.pose.position.y;
      double dz = current_pose_.pose.position.z - point_a_.pose.position.z;
      dist_to_a_straight_line = std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    // Conservative estimate of actual return path length through unknown indoor layout
    double estimated_return_distance = dist_to_a_straight_line * return_path_multiplier_;

    double e_required_pct = (estimated_return_distance * power_constant_) + safety_margin_pct_;

    if (current_battery_pct_ <= e_required_pct) {
      RCLCPP_WARN(get_logger(),
        "FAILSAFE TRIGGERED: battery %.1f%% <= required %.1f%% "
        "(straight-line=%.1fm x multiplier=%.1f = est. return %.1fm, x Pm=%.2f + S=%.1f%%). "
        "Canceling Nav2 goal, forcing PX4 RTL.",
        current_battery_pct_, e_required_pct, dist_to_a_straight_line,
        return_path_multiplier_, estimated_return_distance, power_constant_, safety_margin_pct_);
      triggerFailsafeRTL();
    }
  }

  // ================= DATA WATCHDOG: stale pose + stale costmap =================
  void dataWatchdog()
  {
    if (!mission_active_ || emergency_triggered_) return;
    if (state_ != MissionState::NAVIGATING_TO_B && state_ != MissionState::TAKEOFF) return;

    // --- Stale Pose Failsafe ---
    // If pose hasn't updated within pose_timeout_ms_, the drone is effectively
    // blind (VIO crash, USB disconnect, etc.) and ROS may be holding a stale
    // value in memory. Trust nothing further from Nav2 in this state.
    if (has_pose_) {
      double age_ms = (now() - last_pose_time_).nanoseconds() / 1.0e6;
      if (age_ms > pose_timeout_ms_) {
        RCLCPP_ERROR(get_logger(),
          "STALE POSE: no update in %.0fms (limit %dms). Drone is blind. Emergency landing now.",
          age_ms, pose_timeout_ms_);
        triggerEmergencyLand("stale pose");
        return;
      }
    }

    // --- Costmap Timeout Failsafe ---
    // Only enforced once we've actually seen octomap data at least once — if
    // Engineer 3's pipeline was never connected, this check stays dormant rather
    // than blocking missions that intentionally run without obstacle data.
    if (has_costmap_data_) {
      double costmap_age_ms = (now() - last_costmap_time_).nanoseconds() / 1.0e6;
      if (costmap_age_ms > costmap_timeout_ms_) {
        RCLCPP_ERROR(get_logger(),
          "STALE COSTMAP: no octomap update in %.0fms (limit %dms). "
          "Nav2 may fly into a moved obstacle using outdated data. Emergency landing now.",
          costmap_age_ms, costmap_timeout_ms_);
        triggerEmergencyLand("stale costmap");
        return;
      }
    }
  }

  // ================= EMERGENCY: immediate halt + land (data is untrustworthy) =================
  // Distinct from the battery RTL failsafe: here we cannot trust position data
  // enough to even attempt a guided return, so we cancel Nav2 and land in place
  // rather than risk navigating anywhere on stale/missing sensor input.
  void triggerEmergencyLand(const std::string & reason)
  {
    emergency_triggered_ = true;
    state_ = MissionState::EMERGENCY_LAND;

    // Only cancel if the goal is still outstanding. If Nav2 already finished
    // (succeeded/canceled/aborted) before this triggered, the handle is dead and
    // calling cancel on it throws rclcpp_action::exceptions::UnknownGoalHandleError.
    if (goal_active_ && current_goal_handle_) {
      nav_to_pose_client_->async_cancel_goal(current_goal_handle_);
      goal_active_ = false;
    }

    RCLCPP_WARN(get_logger(), "Emergency land triggered due to: %s", reason.c_str());

    auto req = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    // NOTE: must match real GPS coordinates, same as takeoff. (0,0) is a different
    // location on Earth and causes PX4 to silently fail to act on this command —
    // confirmed during testing (the takeoff request had the identical bug).
    // For real flight this must come from the drone's actual GPS lock, not a constant.
    req->latitude = 47.397971; req->longitude = 8.546164; req->altitude = 0;

    // IMPORTANT: do NOT use a blocking wait_for_service() here. This callback runs
    // on the node's single-threaded executor — a blocking wait freezes the entire
    // node (including this same timer, pose/battery callbacks, everything) for the
    // full timeout duration, which is exactly the wrong behavior during an emergency.
    // Send the request directly; if the service is genuinely down, the future/response
    // will reflect that asynchronously instead of stalling the node.
    if (!land_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Land service not ready right now! Falling back to PX4 AUTO.LAND mode directly.");
      auto mode_req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
      mode_req->custom_mode = "AUTO.LAND";
      set_mode_client_->async_send_request(mode_req,
        [this](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
          auto resp = future.get();
          RCLCPP_INFO(get_logger(), "AUTO.LAND fallback mode_sent=%s", resp->mode_sent ? "true" : "false");
        });
      return;
    }

    land_client_->async_send_request(req,
      [this](rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedFuture future) {
        auto resp = future.get();
        if (resp->success) {
          RCLCPP_INFO(get_logger(), "Emergency land command accepted.");
        } else {
          RCLCPP_ERROR(get_logger(), "Emergency land command rejected! Falling back to AUTO.LAND mode.");
          auto mode_req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
          mode_req->custom_mode = "AUTO.LAND";
          set_mode_client_->async_send_request(mode_req);
        }
        state_ = MissionState::DONE;
        mission_active_ = false;
      });
  }

  // ================= FAILSAFE: cancel Nav2 goal + PX4 native RTL =================
  void triggerFailsafeRTL()
  {
    failsafe_triggered_ = true;
    state_ = MissionState::FAILSAFE_RTL;

    if (goal_active_ && current_goal_handle_) {
      nav_to_pose_client_->async_cancel_goal(current_goal_handle_);
      goal_active_ = false;
    }

    auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    req->custom_mode = "AUTO.RTL";

    // Same reasoning as triggerEmergencyLand(): no blocking wait_for_service() in
    // an emergency path. Check readiness non-blockingly and send directly.
    if (!set_mode_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "set_mode service not ready right now! Cannot command RTL this cycle.");
      return;
    }

    set_mode_client_->async_send_request(req,
      [this](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
        auto resp = future.get();
        if (resp->mode_sent) {
          RCLCPP_INFO(get_logger(), "PX4 RTL mode engaged successfully. Drone returning to launch.");
          state_ = MissionState::DONE;
          mission_active_ = false;
        } else {
          RCLCPP_ERROR(get_logger(), "RTL mode request rejected by PX4! Manual intervention required.");
        }
      });
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionCommander>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
