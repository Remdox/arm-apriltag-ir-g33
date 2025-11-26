#include "rclcpp/rclcpp.hpp"
#include "group33_assignment_1_interfaces/srv/pose_service.hpp"
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_msgs/msg/tf_message.hpp>

#include <tf2/exceptions.h>

#include <chrono>
#include <cstdlib>
#include <time.h>
#include <memory>
#include <string>

using namespace std;
using namespace rclcpp;
using namespace std::chrono_literals;

class Camera : public Node
{
  public:
    Camera() : Node("camera")
    {
      RCLCPP_INFO(rclcpp::get_logger("camera"), "Ready to extract apriltag poses");

      subscription_ =
        this->create_subscription<tf2_msgs::msg::TFMessage>("/tf", 10, bind(&Camera::tf_callback, this, std::placeholders::_1));

      service =
        this->create_service<group33_assignment_1_interfaces::srv::PoseService>("goal_detection", std::bind(&Camera::handle_service, this, std::placeholders::_1, std::placeholders::_2));
    }
    private:
      Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription_;
      Service<group33_assignment_1_interfaces::srv::PoseService>::SharedPtr service;
      geometry_msgs::msg::PoseArray poses_;
      bool apriltags_ = false;

      void tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg){
        if(apriltags_){
          return;
        }
        poses_.poses.resize(2);
        bool apriltag1_found = false;
        bool apriltag2_found = false;

        for (const auto &tf : msg->transforms){
          const string &frame = tf.child_frame_id;

          if (frame == "apriltag1"){
            poses_.poses[0].position.x = tf.transform.translation.x;
            poses_.poses[0].position.y = tf.transform.translation.y;
            poses_.poses[0].position.z = tf.transform.translation.z;
            poses_.poses[0].orientation = tf.transform.rotation;
            apriltag1_found = true;
          }
          if (frame == "apriltag2"){
            poses_.poses[1].position.x = tf.transform.translation.x;
            poses_.poses[1].position.y = tf.transform.translation.y;
            poses_.poses[1].position.z = tf.transform.translation.z;
            poses_.poses[1].orientation = tf.transform.rotation;
            apriltag2_found = true;
          }
        }
        if(apriltag1_found && apriltag2_found){
          apriltags_ = true;
          RCLCPP_INFO(rclcpp::get_logger("camera"), "Both Apriltags found: pose0(%.2f, %.2f, %.2f), pose1(%.2f, %.2f, %.2f)",
            poses_.poses[0].position.x, poses_.poses[0].position.y, poses_.poses[0].position.z,
            poses_.poses[1].position.x, poses_.poses[1].position.y, poses_.poses[1].position.z);
        }
      }

      void handle_service(const shared_ptr<group33_assignment_1_interfaces::srv::PoseService::Request> request, shared_ptr<group33_assignment_1_interfaces::srv::PoseService::Response> response){
        (void) request;
        if(!apriltags_){
          RCLCPP_WARN(rclcpp::get_logger("camera"), "AprilTags not ready yet. Waiting...");
          response->provided_poses.poses.clear();
          return;
        }
        response->provided_poses = poses_;
        RCLCPP_INFO(rclcpp::get_logger("camera"), "Sending back poses");
        for (size_t i = 0; i < poses_.poses.size(); ++i) {
          const auto &p = poses_.poses[i];
          RCLCPP_INFO(
            rclcpp::get_logger("camera"),
            "Sending pose %zu: position(%.2f, %.2f, %.2f)", i, p.position.x, p.position.y, p.position.z
          );
        } 
      }
};

int main(int argc, char **argv)
{
  init(argc, argv);
  spin(std::make_shared<Camera>());
  shutdown();
}