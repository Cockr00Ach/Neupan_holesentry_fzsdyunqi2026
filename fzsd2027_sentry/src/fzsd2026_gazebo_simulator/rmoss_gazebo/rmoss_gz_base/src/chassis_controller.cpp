// Copyright 2021 RoboMaster-OSS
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
#include "rmoss_gz_base/chassis_controller.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <stdexcept>


namespace rmoss_gz_base
{
ChassisController::ChassisController(
  rclcpp::Node::SharedPtr node,
  Actuator<geometry_msgs::msg::Twist>::SharedPtr chassis_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_encoder,
  const std::string & controller_name)
: node_(node), chassis_actuator_(chassis_actuator), gimbal_encoder_(gimbal_encoder)
{
  node_->declare_parameter(controller_name + ".follow_yaw", follow_mode_flag_);
  node_->get_parameter(controller_name + ".follow_yaw", follow_mode_flag_);
  node_->declare_parameter(controller_name + ".max_follow_yaw_speed", max_follow_yaw_speed_);
  node_->declare_parameter(controller_name + ".max_follow_yaw_accel", max_follow_yaw_accel_);
  node_->get_parameter(controller_name + ".max_follow_yaw_speed", max_follow_yaw_speed_);
  node_->get_parameter(controller_name + ".max_follow_yaw_accel", max_follow_yaw_accel_);
  if (!std::isfinite(max_follow_yaw_speed_) || max_follow_yaw_speed_ <= 0. ||
    !std::isfinite(max_follow_yaw_accel_) || max_follow_yaw_accel_ <= 0.)
  {
    throw std::invalid_argument("follow yaw speed and acceleration limits must be finite and positive");
  }
  declare_pid_parameter(node_, controller_name + ".follow_yaw_pid");
  get_pid_parameter(node_, controller_name + ".follow_yaw_pid", chassis_pid_param_);
  set_chassis_pid(chassis_pid_param_);
  // sensor data
  gimbal_encoder_->add_callback(
    [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time & /*stamp*/) {
      // Limit yaw data to [0, 2*PI)
      cur_yaw_ = std::remainder(data.yaw, 2 * M_PI);
    });
  // ros sub
  using namespace std::placeholders;
  ros_chassis_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::ChassisCmd>(
    "robot_base/chassis_cmd", 10, std::bind(&ChassisController::chassis_cb, this, _1));
  ros_cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10, std::bind(&ChassisController::cmd_vel_cb, this, _1));
  // timer and set_parameters callback
  auto period = std::chrono::milliseconds(10);
  controller_timer_ = node_->create_wall_timer(
    period, std::bind(&ChassisController::update, this));
}

void ChassisController::update()
{
  geometry_msgs::msg::Twist result_vel;

  if (follow_mode_flag_) {
    if (!std::isfinite(cur_yaw_)) {
      chassis_pid_.Reset();
      follow_yaw_limiter_.reset();
      chassis_actuator_->set(result_vel);
      return;
    }
    // FOLLOW_GIMBAL linear velocity is expressed in the yaw-joint frame.
    // The actuator consumes chassis-frame velocity, so rotate by the relative
    // joint yaw once; VELOCITY below is already chassis-fixed.
    const double c = std::cos(cur_yaw_);
    const double s = std::sin(cur_yaw_);
    result_vel.linear.x = c * target_vel_.linear.x - s * target_vel_.linear.y;
    result_vel.linear.y = s * target_vel_.linear.x + c * target_vel_.linear.y;
    result_vel.linear.z = target_vel_.linear.z;
    const auto step = follow_yaw_limiter_.advance(node_->get_clock()->now().nanoseconds());
    if (step.reset_pid) {
      chassis_pid_.Reset();
    }
    if (step.dt > 0.) {
      const double desired_yaw_speed = chassis_pid_.Update(
        -cur_yaw_, std::chrono::duration<double>(step.dt));
      result_vel.angular.z = follow_yaw_limiter_.apply(
        desired_yaw_speed, max_follow_yaw_speed_, max_follow_yaw_accel_, step.dt);
    } else {
      result_vel.angular.z = follow_yaw_limiter_.output();
    }
  } else {
    result_vel.angular.z = target_vel_.angular.z;
    // VELOCITY (and cmd_vel) is already expressed in the chassis frame;
    // rotating it by the gimbal joint angle would rotate the command twice.
    result_vel.linear = target_vel_.linear;
  }
  // publish CMD
  chassis_actuator_->set(result_vel);
}

void ChassisController::chassis_cb(const rmoss_interfaces::msg::ChassisCmd::SharedPtr msg)
{
  if (msg->type == msg->VELOCITY) {
    target_vel_ = msg->twist;
    follow_mode_flag_ = false;
    follow_yaw_limiter_.reset();
  } else if (msg->type == msg->FOLLOW_GIMBAL) {
    target_vel_.linear.x = msg->twist.linear.x;
    target_vel_.linear.y = msg->twist.linear.y;
    if (!follow_mode_flag_) {
      follow_mode_flag_ = true;
      chassis_pid_.Reset();
      follow_yaw_limiter_.reset();
    }
  } else {
    RCLCPP_WARN(node_->get_logger(), "chassis type[%d] isn't supported!", msg->type);
  }
}

void ChassisController::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  target_vel_ = *msg;
  follow_mode_flag_ = false;
  follow_yaw_limiter_.reset();
}

void ChassisController::set_chassis_pid(PidParam pid_param)
{
  chassis_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}

void ChassisController::reset()
{
  target_vel_.linear.x = 0;
  target_vel_.linear.y = 0;
  target_vel_.angular.z = 0;
  chassis_pid_.Reset();
  follow_yaw_limiter_.reset();
}

}  // namespace rmoss_gz_base
