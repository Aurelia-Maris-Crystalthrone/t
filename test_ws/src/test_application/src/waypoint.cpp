#include <memory>
#include <vector>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

class WaypointFollower : public rclcpp::Node {
public:
  using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
  using GoalHandleFollowWaypoints = rclcpp_action::ClientGoalHandle<FollowWaypoints>;

  WaypointFollower() : Node("waypoint_follower") {
    client_ = rclcpp_action::create_client<FollowWaypoints>(this, "follow_waypoints");
    
    this->wait_for_server();
  }

  void wait_for_server() {
    while (!client_->wait_for_action_server(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "等待服务器时被中断");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "等待follow_waypoints动作服务器...");
    }
    RCLCPP_INFO(this->get_logger(), "服务器已就绪");
  }

  void send_waypoints() {
    auto goal_msg = FollowWaypoints::Goal();
    
    auto pose1 = geometry_msgs::msg::PoseStamped();
    pose1.header.frame_id = "map";
    pose1.header.stamp = this->now();
    pose1.pose.position.x = 2.0;
    pose1.pose.position.y = 1.0;
    goal_msg.poses.push_back(pose1);

    auto pose2 = geometry_msgs::msg::PoseStamped();
    pose2.header.frame_id = "map";
    pose2.header.stamp = this->now();
    pose2.pose.position.x = 0.0;
    pose2.pose.position.y = 1.0;
    goal_msg.poses.push_back(pose2);

    auto pose3 = geometry_msgs::msg::PoseStamped();
    pose3.header.frame_id = "map";
    pose3.header.stamp = this->now();
    pose3.pose.position.x = 1.0;
    pose3.pose.position.y = 0.0;
    goal_msg.poses.push_back(pose3);

    RCLCPP_INFO(this->get_logger(), "发送 %zu 个目标点", goal_msg.poses.size());

    auto send_goal_options = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions();
    send_goal_options.feedback_callback = 
        std::bind(&WaypointFollower::feedback_callback, this, 
                  std::placeholders::_1, std::placeholders::_2);
    send_goal_options.result_callback = 
        std::bind(&WaypointFollower::result_callback, this, std::placeholders::_1);

    auto future_goal_handle = client_->async_send_goal(goal_msg, send_goal_options);
    
    RCLCPP_INFO(this->get_logger(), "目标点已发送，等待执行...");
  }

  void cancel_task() {
    if (current_goal_handle_) {
      auto future_cancel = client_->async_cancel_goal(current_goal_handle_);
      RCLCPP_INFO(this->get_logger(), "取消任务请求已发送");
    }
  }
  bool is_task_complete() {
    return task_completed_;
  }
  void print_feedback() {
    if (latest_feedback_) {
      RCLCPP_INFO(this->get_logger(), "当前路点编号: %d", latest_feedback_->current_waypoint);
    }
  }

private:
  void feedback_callback(
      GoalHandleFollowWaypoints::SharedPtr goal_handle,
      const std::shared_ptr<const FollowWaypoints::Feedback> feedback) {
    
    current_goal_handle_ = goal_handle;
    latest_feedback_ = feedback;
    
    RCLCPP_INFO(this->get_logger(), "当前路点编号: %d", feedback->current_waypoint);
  }

  void result_callback(const GoalHandleFollowWaypoints::WrappedResult & result) {
    task_completed_ = true;
    
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "所有路点导航完成!");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "导航被中止");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(this->get_logger(), "导航被取消");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "未知错误");
        break;
    }
  }

  rclcpp_action::Client<FollowWaypoints>::SharedPtr client_;
  GoalHandleFollowWaypoints::SharedPtr current_goal_handle_;
  std::shared_ptr<const FollowWaypoints::Feedback> latest_feedback_;
  bool task_completed_ = false;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<WaypointFollower>();
  
  rclcpp::sleep_for(1s);
  
  node->send_waypoints();
  
  rclcpp::Rate rate(10); // 10Hz
  while (rclcpp::ok() && !node->is_task_complete()) {
    rclcpp::spin_some(node);
    
    node->print_feedback();
    rate.sleep();
  }
  RCLCPP_INFO(node->get_logger(), "导航任务完成");
  
  rclcpp::shutdown();
  return 0;
}