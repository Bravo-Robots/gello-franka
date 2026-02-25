// Copyright (c) 2025 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <franka_fr3_arm_controllers/joint_impedance_controller.hpp>

#include <algorithm>
#include <Eigen/Eigen>
#include <cassert>
#include <cmath>
#include <exception>
#include <string>

using std::placeholders::_1;

namespace franka_fr3_arm_controllers {

namespace {
constexpr std::array<double, 7> kFr3JointLowerLimits = {-2.9007, -1.8361, -2.9007, -3.0770,
                                                        -2.8763, 0.4398, -3.0508};
constexpr std::array<double, 7> kFr3JointUpperLimits = {2.9007, 1.8361, 2.9007, -0.1169,
                                                        2.8763, 4.6216, 3.0508};
}  // namespace

controller_interface::InterfaceConfiguration
JointImpedanceController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointImpedanceController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) +
                           "/position");
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) +
                           "/velocity");
  }
  return config;
}

controller_interface::return_type JointImpedanceController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& period) {
  updateJointStates_();
  Vector7d q_goal;
  Vector7d tau_d_calculated;

  if (!motion_generator_initialized_) {
    // After starting the controller we wait for valid joint states from the input topic
    // Until we get valid joint states we will send zero torques to the robot
    // to allow the user to reposition the robot
    motion_generator_initialized_ = initializeMotionGenerator_();

    if (!motion_generator_initialized_) {
      for (int i = 0; i < num_joints; ++i) {
        command_interfaces_[i].set_value(0.0);
      }

      return controller_interface::return_type::OK;
    }
  }

  if (!move_to_start_position_finished_) {
    // We have received valid joint states and initialized the motion generator
    // Now we move smoothly to the first joint position received from the input topic
    auto trajectory_time = this->get_node()->now() - start_time_;
    auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
    move_to_start_position_finished_ = motion_generator_output.second;

    q_goal = motion_generator_output.first;
  }

  if (move_to_start_position_finished_) {
    // After reaching the start position we follow the calibrated joint positions from GELLO.
    if (calibration_requested_.exchange(false)) {
      calibration_done_ = false;
      tracking_enabled_ = false;
      command_goal_initialized_ = false;
      RCLCPP_INFO(
          get_node()->get_logger(),
          "Manual calibration requested. Holding pose until valid GELLO joint states are received.");
    }

    if (!gello_position_values_valid_) {
      tracking_enabled_ = false;
      q_goal = q_;
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                           "No valid GELLO joint states received. Holding current robot pose.");
    } else {
      if (!calibration_done_) {
        bool limit_calibration_ready = true;
        double max_abs_offset = 0.0;
        for (int i = 0; i < num_joints; ++i) {
          const double mapped_gello_position = mappedGelloPosition_(i);
          if (limit_calibrated_joint_[i]) {
            const double distance_to_lower_limit = std::abs(q_(i) - kFr3JointLowerLimits[i]);
            const double distance_to_upper_limit = std::abs(q_(i) - kFr3JointUpperLimits[i]);
            const double nearest_distance =
                std::min(distance_to_lower_limit, distance_to_upper_limit);
            if (nearest_distance > limit_calibration_tolerance_) {
              limit_calibration_ready = false;
              continue;
            }
            const double target_limit = (distance_to_upper_limit < distance_to_lower_limit)
                                            ? kFr3JointUpperLimits[i]
                                            : kFr3JointLowerLimits[i];
            gello_joint_offset_(i) = target_limit - mapped_gello_position;
          } else {
            gello_joint_offset_(i) = q_(i) - mapped_gello_position;
          }
          max_abs_offset = std::max(max_abs_offset, std::abs(gello_joint_offset_(i)));
        }

        if (!limit_calibration_ready) {
          tracking_enabled_ = false;
          q_goal = q_;
          RCLCPP_WARN_THROTTLE(
              get_node()->get_logger(), *get_node()->get_clock(), 2000,
              "Limit calibration pending for configured joints. Move robot joints to their limits "
              "and request calibration again.");
          calibration_done_ = false;
        }

        if (limit_calibration_ready) {
          calibration_done_ = true;
          tracking_enabled_ = true;
          q_goal = q_;
          RCLCPP_INFO(
              get_node()->get_logger(),
              "GELLO calibration completed (max absolute joint offset: %.3f rad). Teleoperation is active.",
              max_abs_offset);
        }
      } else {
        tracking_enabled_ = true;
        for (int i = 0; i < num_joints; ++i) {
          const double desired_position = mappedGelloPosition_(i) + gello_joint_offset_(i);
          // Always clamp teleop goals to FR3 hard joint limits for safety.
          q_goal(i) = std::clamp(desired_position, kFr3JointLowerLimits[i], kFr3JointUpperLimits[i]);
        }
      }
    }

    if (tracking_enabled_ && calibration_done_ && max_teleop_joint_velocity_ > 0.0) {
      double dt_seconds = period.seconds();
      if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0) {
        dt_seconds = 0.001;
      }
      q_goal = limitGoalVelocity_(q_goal, dt_seconds);
    } else {
      last_commanded_q_goal_ = q_goal;
      command_goal_initialized_ = true;
    }
  }

  tau_d_calculated = calculateTauDGains_(q_goal);

  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(tau_d_calculated(i));
  }

  return controller_interface::return_type::OK;
}

void JointImpedanceController::jointStateCallback_(const sensor_msgs::msg::JointState msg) {
  if (last_joint_state_time_.seconds() == 0.0) {
    return;
  }

  if (msg.position.size() < gello_position_values_.size()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Received joint state size is smaller than expected size.");
    return;
  }

  std::copy(msg.position.begin(), msg.position.begin() + gello_position_values_.size(),
            gello_position_values_.begin());

  validateGelloPositions_(msg);
  last_joint_state_time_ = msg.header.stamp;
}

CallbackReturn JointImpedanceController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
    auto_declare<std::vector<int64_t>>("invert_gello_joints", std::vector<int64_t>{});
    auto_declare<std::vector<int64_t>>("limit_calibrated_joints", std::vector<int64_t>{});
    auto_declare<double>("max_teleop_joint_velocity", 0.25);
    auto_declare<double>("limit_calibration_tolerance", 0.2);
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointImpedanceController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  namespace_prefix_ = get_node()->get_namespace();
  if (namespace_prefix_ == "/" || namespace_prefix_.empty()) {
    namespace_prefix_.clear();
  } else {
    // Remove leading slash and add trailing underscore
    namespace_prefix_ = namespace_prefix_.substr(1) + "_";
  }

  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  auto k_alpha = get_node()->get_parameter("k_alpha").as_double();
  auto max_teleop_joint_velocity = get_node()->get_parameter("max_teleop_joint_velocity").as_double();
  auto limit_calibration_tolerance =
      get_node()->get_parameter("limit_calibration_tolerance").as_double();
  std::vector<int64_t> inverted_joint_ids;
  std::vector<int64_t> limit_calibrated_joint_ids;

  const auto inverted_joints_param = get_node()->get_parameter("invert_gello_joints");
  if (inverted_joints_param.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    inverted_joint_ids = {};
  } else if (inverted_joints_param.get_type() ==
             rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    inverted_joint_ids = inverted_joints_param.as_integer_array();
  } else {
    RCLCPP_FATAL(get_node()->get_logger(), "invert_gello_joints must be an integer array");
    return CallbackReturn::FAILURE;
  }

  const auto limit_calibrated_joints_param = get_node()->get_parameter("limit_calibrated_joints");
  if (limit_calibrated_joints_param.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    limit_calibrated_joint_ids = {};
  } else if (limit_calibrated_joints_param.get_type() ==
             rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    limit_calibrated_joint_ids = limit_calibrated_joints_param.as_integer_array();
  } else {
    RCLCPP_FATAL(get_node()->get_logger(), "limit_calibrated_joints must be an integer array");
    return CallbackReturn::FAILURE;
  }

  if (!validateGains_(k_gains, "k_gains") || !validateGains_(d_gains, "d_gains")) {
    return CallbackReturn::FAILURE;
  }

  for (int i = 0; i < num_joints; ++i) {
    d_gains_(i) = d_gains.at(i);
    k_gains_(i) = k_gains.at(i);
  }

  if (k_alpha < 0.0 || k_alpha > 1.0) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_alpha should be in the range [0, 1]");
    return CallbackReturn::FAILURE;
  }
  if (max_teleop_joint_velocity < 0.0) {
    RCLCPP_FATAL(get_node()->get_logger(), "max_teleop_joint_velocity must be >= 0");
    return CallbackReturn::FAILURE;
  }
  if (limit_calibration_tolerance < 0.0) {
    RCLCPP_FATAL(get_node()->get_logger(), "limit_calibration_tolerance must be >= 0");
    return CallbackReturn::FAILURE;
  }

  k_alpha_ = k_alpha;
  max_teleop_joint_velocity_ = max_teleop_joint_velocity;
  limit_calibration_tolerance_ = limit_calibration_tolerance;
  invert_gello_joint_.fill(false);
  limit_calibrated_joint_.fill(false);
  for (const auto joint_id : inverted_joint_ids) {
    if (joint_id < 1 || joint_id > num_joints) {
      RCLCPP_FATAL(get_node()->get_logger(), "invert_gello_joints contains invalid joint id: %ld",
                   joint_id);
      return CallbackReturn::FAILURE;
    }
    invert_gello_joint_[joint_id - 1] = true;
  }
  for (const auto joint_id : limit_calibrated_joint_ids) {
    if (joint_id == 0) {
      continue;
    }
    if (joint_id < 1 || joint_id > num_joints) {
      RCLCPP_FATAL(get_node()->get_logger(),
                   "limit_calibrated_joints contains invalid joint id: %ld", joint_id);
      return CallbackReturn::FAILURE;
    }
    limit_calibrated_joint_[joint_id - 1] = true;
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "Teleop max joint velocity limit set to %.3f rad/s", max_teleop_joint_velocity_);
  if (max_teleop_joint_velocity_ == 0.0) {
    RCLCPP_INFO(get_node()->get_logger(),
                "Teleop joint velocity limiting disabled (live position tracking mode).");
  }
  RCLCPP_INFO(get_node()->get_logger(), "Limit calibration tolerance set to %.3f rad",
              limit_calibration_tolerance_);

  dq_filtered_.setZero();

  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  joint_state_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      "gello/joint_states", 1,
      [this](const sensor_msgs::msg::JointState& msg) { jointStateCallback_(msg); });

  gripper_calibration_client_ =
      get_node()->create_client<std_srvs::srv::Trigger>("gello_publisher/calibrate_gripper_open");

  calibration_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/calibrate_gello_offsets",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        calibration_requested_.store(true);
        requestGripperTriggerCalibration_();
        response->success = true;
        const bool has_limit_calibrated_joint =
            std::any_of(limit_calibrated_joint_.begin(), limit_calibrated_joint_.end(),
                        [](bool enabled) { return enabled; });
        if (has_limit_calibrated_joint) {
          response->message =
              "Calibration requested. For limit-calibrated joints, move robot to joint limits "
              "before recalibration completes. Trigger midpoint recalibration requested.";
        } else {
          response->message =
              "Calibration requested. Current robot and GELLO poses will be used as reference. "
              "Trigger midpoint recalibration requested.";
        }
      });

  return CallbackReturn::SUCCESS;
}

CallbackReturn JointImpedanceController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  last_joint_state_time_ = get_node()->now();
  dq_filtered_.setZero();
  start_time_ = this->get_node()->now();
  tracking_enabled_ = false;
  calibration_done_ = false;
  calibration_requested_.store(false);
  gello_joint_offset_.setZero();
  command_goal_initialized_ = false;
  last_commanded_q_goal_.setZero();

  return CallbackReturn::SUCCESS;
}

auto JointImpedanceController::calculateTauDGains_(const Vector7d& q_goal) -> Vector7d {
  dq_filtered_ = (1 - k_alpha_) * dq_filtered_ + k_alpha_ * dq_;
  Vector7d tau_d_calculated;
  tau_d_calculated = k_gains_.cwiseProduct(q_goal - q_) + d_gains_.cwiseProduct(-dq_filtered_);

  return tau_d_calculated;
}

bool JointImpedanceController::validateGains_(const std::vector<double>& gains,
                                              const std::string& gains_name) {
  if (gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s parameter not set", gains_name.c_str());
    return false;
  }

  if (gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s should be of size %d but is of size %ld",
                 gains_name.c_str(), num_joints, gains.size());
    return false;
  }

  return true;
}

void JointImpedanceController::validateGelloPositions_(const sensor_msgs::msg::JointState& msg) {
  const double max_time_diff = 0.5;
  auto current_time = get_node()->now();
  auto time_since_last_joint_state = (current_time - last_joint_state_time_).seconds();
  auto time_since_msg_stamp = (current_time - msg.header.stamp).seconds();
  gello_position_values_valid_ =
      (time_since_last_joint_state < max_time_diff && time_since_msg_stamp < max_time_diff);
  if (!gello_position_values_valid_) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Gello position values are not valid. Time since last joint state: %f // Time "
                "since message stamp: %f",
                time_since_last_joint_state, time_since_msg_stamp);
  }
}

void JointImpedanceController::requestGripperTriggerCalibration_() {
  if (!gripper_calibration_client_) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Gripper trigger calibration client is not initialized.");
    return;
  }
  if (!gripper_calibration_client_->service_is_ready()) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Gripper trigger calibration service is not available yet.");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  gripper_calibration_client_->async_send_request(
      request, [logger = get_node()->get_logger()](
                   rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        try {
          const auto result = future.get();
          if (result->success) {
            RCLCPP_INFO(logger, "Trigger midpoint calibration completed.");
          } else {
            RCLCPP_WARN(logger, "Trigger midpoint calibration failed: %s",
                        result->message.c_str());
          }
        } catch (const std::exception& e) {
          RCLCPP_ERROR(logger, "Trigger midpoint calibration call failed: %s", e.what());
        }
      });
}

void JointImpedanceController::updateJointStates_() {
  for (auto i = 0; i < num_joints; ++i) {
    const auto& position_interface = state_interfaces_.at(2 * i);
    const auto& velocity_interface = state_interfaces_.at(2 * i + 1);

    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");

    q_(i) = position_interface.get_value();
    dq_(i) = velocity_interface.get_value();
  }
}

bool JointImpedanceController::initializeMotionGenerator_() {
  if (!gello_position_values_valid_) {
    // Only send a warning once every 10 seconds in order not to spam the log
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 10 * 1000,
                         "Waiting for valid joint states...");
    return false;
  }

  Vector7d q_goal;
  updateJointStates_();
  q_goal = q_;
  RCLCPP_INFO(get_node()->get_logger(),
              "Joint impedance controller initialized. Holding current pose until GELLO "
              "calibration is completed.");

  const double motion_generator_speed_factor = 0.2;
  motion_generator_ = std::make_unique<MotionGenerator>(motion_generator_speed_factor, q_, q_goal);
  return true;
}

double JointImpedanceController::mappedGelloPosition_(size_t joint_index) const {
  double position = gello_position_values_[joint_index];
  if (invert_gello_joint_[joint_index]) {
    position = -position;
  }
  return position;
}

auto JointImpedanceController::limitGoalVelocity_(const Vector7d& desired_q_goal, double dt_seconds)
    -> Vector7d {
  if (!command_goal_initialized_) {
    last_commanded_q_goal_ = q_;
    command_goal_initialized_ = true;
  }

  const double max_step = max_teleop_joint_velocity_ * dt_seconds;
  Vector7d limited_q_goal = desired_q_goal;

  for (int i = 0; i < num_joints; ++i) {
    const double delta = desired_q_goal(i) - last_commanded_q_goal_(i);
    const double clamped_delta = std::clamp(delta, -max_step, max_step);
    limited_q_goal(i) = last_commanded_q_goal_(i) + clamped_delta;
  }

  last_commanded_q_goal_ = limited_q_goal;
  return limited_q_goal;
}

}  // namespace franka_fr3_arm_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_fr3_arm_controllers::JointImpedanceController,
                       controller_interface::ControllerInterface)
