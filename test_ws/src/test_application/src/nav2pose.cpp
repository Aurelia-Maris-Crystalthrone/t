#include <memory>
#include <string>
#include <chrono>
#include <csignal>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

class NavToPoseClient : public rclcpp::Node {
public:
  using NavigationAction = nav2_msgs::action::NavigateToPose;
  using NavigationActionClient = rclcpp_action::Client<NavigationAction>;
  using NavigationActionGoalHandle = rclcpp_action::ClientGoalHandle<NavigationAction>;

  explicit NavToPoseClient(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("nav_to_pose_client", options), 
      goal_sent_(false),
      navigation_completed_(false) {
    
    this->declare_parameter<double>("goal_x", 2.0);
    this->declare_parameter<double>("goal_y", 2.0);
    this->declare_parameter<std::string>("goal_frame", "map");
    this->declare_parameter<double>("wait_timeout", 10.0);
    action_client_ = rclcpp_action::create_client<NavigationAction>(
      this, "navigate_to_pose");

    timer_ = this->create_wall_timer(
      1s, std::bind(&NavToPoseClient::timer_callback, this));
    
    RCLCPP_INFO(this->get_logger(), "导航客户端已初始化");
  }

  void send_goal() {
    if (goal_sent_) {
      RCLCPP_WARN(this->get_logger(), "目标已发送，请等待完成");
      return;
    }

    double goal_x = this->get_parameter("goal_x").as_double();
    double goal_y = this->get_parameter("goal_y").as_double();
    std::string goal_frame = this->get_parameter("goal_frame").as_string();
    auto goal_msg = NavigationAction::Goal();
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.header.frame_id = goal_frame;
    goal_msg.pose.pose.position.x = goal_x;
    goal_msg.pose.pose.position.y = goal_y;
    goal_msg.pose.pose.orientation.w = 1.0;
    goal_msg.pose.pose.orientation.x = 0.0;
    goal_msg.pose.pose.orientation.y = 0.0;
    goal_msg.pose.pose.orientation.z = 0.0;

    RCLCPP_INFO(this->get_logger(), 
                "发送导航目标位置: [%.2f, %.2f] in frame '%s' (不指定方向)", 
                goal_x, goal_y, goal_frame.c_str());
    auto send_goal_options = rclcpp_action::Client<NavigationAction>::SendGoalOptions();
    
    send_goal_options.goal_response_callback = 
      std::bind(&NavToPoseClient::goal_response_callback, this, std::placeholders::_1);
    
    send_goal_options.feedback_callback =
      std::bind(&NavToPoseClient::feedback_callback, this, 
                std::placeholders::_1, std::placeholders::_2);
    
    send_goal_options.result_callback =
      std::bind(&NavToPoseClient::result_callback, this, std::placeholders::_1);

    auto future_goal_handle = action_client_->async_send_goal(goal_msg, send_goal_options);
    goal_sent_ = true;
  }

  bool is_navigation_completed() const {
    return navigation_completed_;
  }

  void cancel_navigation() {
    if (current_goal_handle_) {
      auto future_cancel = action_client_->async_cancel_goal(current_goal_handle_);
      RCLCPP_INFO(this->get_logger(), "取消导航请求已发送");
    } else {
      RCLCPP_WARN(this->get_logger(), "没有活动的导航任务可取消");
    }
  }

private:
  void timer_callback() {
    if (!action_client_->wait_for_action_server(1s)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, 
                          "等待导航动作服务器上线...");
      return;
    }

    if (!goal_sent_) {
      RCLCPP_INFO(this->get_logger(), "导航服务器已就绪，发送目标...");
      send_goal();
      timer_->cancel();  
    }
  }

  void goal_response_callback(NavigationActionGoalHandle::SharedPtr goal_handle) {
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "目标被服务器拒绝");
      goal_sent_ = false;
      navigation_completed_ = true;
    } else {
      RCLCPP_INFO(this->get_logger(), "目标已被服务器接受");
      current_goal_handle_ = goal_handle;
    }
  }

  void feedback_callback(
    NavigationActionGoalHandle::SharedPtr goal_handle,
    const std::shared_ptr<const NavigationAction::Feedback> feedback) {
    
    (void)goal_handle;  // 避免未使用参数警告
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                        "导航进度 - 剩余距离: %.2f米, 预计时间: %d秒",
                        feedback->distance_remaining,
                        feedback->estimated_time_remaining.sec);
  }

  void result_callback(const NavigationActionGoalHandle::WrappedResult& result) {
    navigation_completed_ = true;
    
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "导航成功完成!");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "导航被中止");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(this->get_logger(), "导航被取消");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "导航未知错误");
        break;
    }
    
    // 重置状态
    goal_sent_ = false;
    current_goal_handle_.reset();
  }

  NavigationActionClient::SharedPtr action_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  NavigationActionGoalHandle::SharedPtr current_goal_handle_;
  
  bool goal_sent_;
  bool navigation_completed_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<NavToPoseClient>();
  node->set_parameter(rclcpp::Parameter("goal_x", 2.0));
  node->set_parameter(rclcpp::Parameter("goal_y", 2.0));
  std::signal(SIGINT, [](int) {
    RCLCPP_INFO(rclcpp::get_logger("main"), "接收到中断信号，正在关闭...");
    rclcpp::shutdown();
  });
  
  RCLCPP_INFO(node->get_logger(), "启动导航客户端...");
  rclcpp::Rate rate(10);  // 10Hz
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    
    if (node->is_navigation_completed()) {
      RCLCPP_INFO(node->get_logger(), "导航完成，退出程序");
      break;
    }
    
    rate.sleep();
  }
  
  rclcpp::shutdown();
  return 0;
}