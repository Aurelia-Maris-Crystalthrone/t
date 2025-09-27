#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <chrono>
#include <memory>
#include <string>

using namespace std::chrono_literals;

class Nav2Initializer : public rclcpp::Node
{
public:
    Nav2Initializer() : Node("init_pose"),
        tf_buffer_(std::make_shared<rclcpp::Clock>()),
        tf_listener_(tf_buffer_)
    {
        initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "initialpose", 10);
        
        init_timer_ = this->create_wall_timer(
            2s, std::bind(&Nav2Initializer::initialize_nav2, this));
        
        RCLCPP_INFO(this->get_logger(), "Nav2初始化节点已启动");
    }

private:
    void initialize_nav2()
    {
        init_timer_->cancel();
        
        if (!wait_for_tf_tree(10s)) {
            RCLCPP_ERROR(this->get_logger(), "等待TF树建立超时");
            rclcpp::shutdown();
            return;
        }
        
        set_initial_pose();
        
        if (!check_nav2_topics(20s)) {
            RCLCPP_WARN(this->get_logger(), "部分Nav2话题未检测到，但继续执行");
        }
        
        RCLCPP_INFO(this->get_logger(), "Nav2初始化完成");
        
        keep_alive_timer_ = this->create_wall_timer(
            30s, []() { /* 空回调，仅保持节点活跃 */ });
    }
    
    bool wait_for_tf_tree(std::chrono::seconds timeout)
    {
        RCLCPP_INFO(this->get_logger(), "等待TF树建立...");
        
        auto start_time = this->now();
        bool tf_ready = false;
        
        while (rclcpp::ok() && !tf_ready && 
               (this->now() - start_time) < rclcpp::Duration(timeout)) {
            try {
                auto transform = tf_buffer_.lookupTransform(
                    "map", "base_link", tf2::TimePointZero, 5s);
                tf_ready = true;
                RCLCPP_INFO(this->get_logger(), "TF树已建立");
            } catch (tf2::TransformException &ex) {
                RCLCPP_DEBUG(this->get_logger(), "等待TF变换: %s", ex.what());
                rclcpp::sleep_for(500ms);
            }
        }
        
        return tf_ready;
    }
    
    void set_initial_pose()
    {
        geometry_msgs::msg::PoseStamped initial_pose;
        
        initial_pose.header.frame_id = "map";
        initial_pose.header.stamp = this->now();
        
        // 设置初始位置（x, y, z）
        initial_pose.pose.position.x = 0.0;
        initial_pose.pose.position.y = 0.0;
        initial_pose.pose.position.z = 0.0;
        
        // 设置初始朝向（四元数）
        initial_pose.pose.orientation.w = 1.0;
        initial_pose.pose.orientation.x = 0.0;
        initial_pose.pose.orientation.y = 0.0;
        initial_pose.pose.orientation.z = 0.0;
        
        // 连续发布几次确保被接收
        for (int i = 0; i < 3; ++i) {
            initial_pose_pub_->publish(initial_pose);
            RCLCPP_INFO(this->get_logger(), "发布初始位姿 [%d/3]", i + 1);
            rclcpp::sleep_for(500ms);
        }
        
        RCLCPP_INFO(this->get_logger(), "初始位姿发布完成");
    }
    
    // 检查Nav2相关话题是否可用
    bool check_nav2_topics(std::chrono::seconds timeout)
    {
        RCLCPP_INFO(this->get_logger(), "检查Nav2话题可用性...");
        
        // Nav2核心话题列表
        std::vector<std::string> required_topics = {
            "/amcl_pose",           
            "/bt_navigator/navigate_to_pose",  
            "/global_costmap/costmap",  
            "/local_costmap/costmap"   
        };
        
        auto start_time = this->now();
        std::vector<bool> topic_found(required_topics.size(), false);
        bool all_topics_found = false;
        
        while (rclcpp::ok() && !all_topics_found && 
               (this->now() - start_time) < rclcpp::Duration(timeout)) {
            
            all_topics_found = true;
            
            for (size_t i = 0; i < required_topics.size(); ++i) {
                if (!topic_found[i]) {
                    auto publishers = this->count_publishers(required_topics[i]);
                    if (publishers > 0) {
                        topic_found[i] = true;
                        RCLCPP_INFO(this->get_logger(), "检测到话题: %s", 
                                   required_topics[i].c_str());
                    } else {
                        all_topics_found = false;
                    }
                }
            }
            
            if (!all_topics_found) {
                rclcpp::sleep_for(1s);
            }
        }
        
        for (size_t i = 0; i < required_topics.size(); ++i) {
            if (!topic_found[i]) {
                RCLCPP_WARN(this->get_logger(), "未检测到话题: %s", 
                           required_topics[i].c_str());
            }
        }
        
        if (all_topics_found) {
            RCLCPP_INFO(this->get_logger(), "所有Nav2话题检测成功");
        } else {
            RCLCPP_WARN(this->get_logger(), "部分Nav2话题未检测到");
        }
        
        return all_topics_found;
    }

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr initial_pose_pub_;
    rclcpp::TimerBase::SharedPtr init_timer_;
    rclcpp::TimerBase::SharedPtr keep_alive_timer_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<Nav2Initializer>();
    
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    
    rclcpp::shutdown();
    return 0;
}