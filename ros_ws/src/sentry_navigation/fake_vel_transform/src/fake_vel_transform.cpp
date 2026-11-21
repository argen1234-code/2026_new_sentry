// Copyright 2025 Lihan Chen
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

#include "fake_vel_transform/fake_vel_transform.hpp"

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5;

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("local_plan_topic", "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<float>("init_spin_speed", 0.0);
  // false: the chassis has no independent gimbal yaw (e.g. mecanum test car).
  // Then gimbal_yaw is fixed to base_link, the fake frame is identity and
  // Nav2 velocities pass through unchanged.
  this->declare_parameter<bool>("use_gimbal", true);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("local_plan_topic", local_plan_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);
  this->get_parameter("use_gimbal", use_gimbal_);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);

  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));

  // 与母工程一致：odom / local_plan 用 message_filters 订阅，并做时间同步，
  // 导航过程中用同一次观测的 odom yaw 更新本体角 ψ。
  odom_sub_filter_.subscribe(this, odom_topic_);
  local_plan_sub_filter_.subscribe(this, local_plan_topic_);
  odom_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
  local_plan_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
  sync_->registerCallback(
    std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

  // 50Hz Timer to send transform from `robot_base_frame` to `fake_robot_base_frame`
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishTransform, this));

  // 100Hz Timer to publish cmd_vel
  cmd_vel_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&FakeVelTransform::publishCmdVel, this));
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  spin_speed_ = msg->data;
}

void FakeVelTransform::updateBaseOrientation(
  const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  const auto & q = msg->pose.pose.orientation;
  tf2::Quaternion quat(q.x, q.y, q.z, q.w);
  current_robot_base_angle_ = tf2::getYaw(quat);
  // robot_base_frame 的局部 z 轴是否朝上。本车 CAD 链为
  //   base_footprint->base_link rpy(90,0,90) + base_link->gimbal_big_yaw rpy(90,0,0)+关节
  //   => R = Rz(90)*Rx(180)*Rz(θ)，gimbal_yaw 的 z 轴 = (0,0,-1)（倒置）。
  // 倒置时绕局部 z 的 Rz(-ψ) 在世界里等于 +ψ，必须取反才能让虚拟帧世界固定
  // （实测：取反前 gimbal_yaw_fake 以 33°/s 旋转，取反后 0.06°/s）。
  base_z_up_ = tf2::Matrix3x3(quat).getColumn(2).z() > 0.0;
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  if (!use_gimbal_) {
    // No independent gimbal yaw: keep the frame pair identical.
    current_robot_base_angle_ = 0.0;
    return;
  }
  // NOTE: Haven't synced with local_plan
  if ((rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    updateBaseOrientation(msg);
  }
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  // Always cache: the 100 Hz timer below republishes at a steady rate, so a
  // bursty input (observed ~12 Hz with 300 ms gaps under CPU load) does not
  // turn into a bursty /cmd_vel for the chassis bridge.
  latest_cmd_vel_ = msg;
  last_cmd_vel_time_ = std::chrono::steady_clock::now();
}

void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  // Consider nav2_controller_server is activated when receiving local_plan
  last_controller_activate_time_ = rclcpp::Clock().now();
}

void FakeVelTransform::syncCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,
  const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  // 导航进行中 body yaw 必须持续更新：否则大 yaw 转起来后 gimbal_yaw_fake
  // 会跟着头一起转，虚拟帧失效、"朝虚拟 yaw 走"不成立。
  if (!use_gimbal_) {
    return;
  }
  updateBaseOrientation(odom_msg);
}

void FakeVelTransform::publishCmdVel()
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  if (!latest_cmd_vel_) {
    return;
  }

  // Input timeout: stop republishing a stale command.
  const auto age = std::chrono::steady_clock::now() - last_cmd_vel_time_;
  if (std::chrono::duration<double>(age).count() > CONTROLLER_TIMEOUT) {
    latest_cmd_vel_ = nullptr;
    geometry_msgs::msg::Twist zero_vel;
    cmd_vel_chassis_pub_->publish(zero_vel);
    return;
  }

  // 与 publishTransform 用同一个符号：z 轴朝下（本车）时取 +ψ。
  const float sign = base_z_up_ ? -1.0F : 1.0F;
  float yaw_diff = sign * static_cast<float>(current_robot_base_angle_);
  geometry_msgs::msg::Twist aft_tf_vel = transformVelocity(latest_cmd_vel_, yaw_diff);

  cmd_vel_chassis_pub_->publish(aft_tf_vel);
}

void FakeVelTransform::publishTransform()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->get_clock()->now();
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  // z 轴朝上（母工程姿态）时发布 −ψ；本车 gimbal_yaw 倒置（z 朝下）时发布 +ψ，
  // 两者效果都是让 gimbal_yaw_fake 在世界里保持固定朝向。
  const double sign = base_z_up_ ? -1.0 : 1.0;
  tf2::Quaternion q;
  q.setRPY(0, 0, use_gimbal_ ? sign * current_robot_base_angle_ : 0.0);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::Twist aft_tf_vel;
  // No gimbal: Nav2 velocities are already expressed in the chassis frame.
  if (!use_gimbal_) {
    yaw_diff = 0.0F;
  }
  aft_tf_vel.angular.z = twist->angular.z + spin_speed_;
  // 与发布的 TF 保持同一旋转方向（p_G = Rz(yaw_diff)·p_F）。
  aft_tf_vel.linear.x = twist->linear.x * cos(yaw_diff) - twist->linear.y * sin(yaw_diff);
  aft_tf_vel.linear.y = twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff);
  return aft_tf_vel;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
