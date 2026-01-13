#include "rclcpp/rclcpp.hpp"
#include "group33_assignment_2_interfaces/srv/pose_service.hpp"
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
    /** \brief Handles the detection of the apriltags and passes their poses to the robot.
     * @see tf_callback()
     * @see handle_service(const shared_ptr<group33_assignment_2_interfaces::srv::PoseService::Request> request, shared_ptr<group33_assignment_2_interfaces::srv::PoseService::Response> response)
    */
    Camera() : Node("camera")
    {
      RCLCPP_INFO(rclcpp::get_logger("camera"), "Ready to extract apriltag poses");

      // Added to delay the subscription to avoid "extrapolation into the past" errors during the lookupTransform
      RCLCPP_WARN(rclcpp::get_logger("camera"), "Waiting 10s for TF tree initialization...");
      rclcpp::sleep_for(10s);

      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

      subscription_ =
        this->create_subscription<tf2_msgs::msg::TFMessage>("/tf", 10, bind(&Camera::tf_callback, this, std::placeholders::_1));

      service_ =
        this->create_service<group33_assignment_2_interfaces::srv::PoseService>("goal_detection", std::bind(&Camera::handle_service, this, std::placeholders::_1, std::placeholders::_2));
    }
    private:
      std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
      std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
      Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription_;
      Service<group33_assignment_2_interfaces::srv::PoseService>::SharedPtr service_;
      geometry_msgs::msg::TransformStamped tag1_camera;
      geometry_msgs::msg::TransformStamped tag2_camera;
      geometry_msgs::msg::PoseArray poses_;
      bool apriltags_ = false;

      /** \brief Callback used for the messages of the /tf topic subscription.
      * @details Checks if the apriltags are found and extracts their poses.
      * @param msg that comes from the /tf topic.
      * @see transform_poses()
      */
      void tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg){
        if(apriltags_){
          return;
        }
        bool apriltag1_found = false;
        bool apriltag2_found = false;

        for (const auto &tf : msg->transforms){
          const string &frame = tf.child_frame_id;

          if (frame == "apriltag1"){
            tag1_camera = tf;
            apriltag1_found = true;
          }
          if (frame == "apriltag2"){
            tag2_camera = tf;
            apriltag2_found = true;
          }
        }
        if(apriltag1_found && apriltag2_found){
          transform_poses();
          apriltags_ = true;
          RCLCPP_INFO(rclcpp::get_logger("camera"), "Both Apriltags found w.r.t 'world' reference frame: pose0(%.2f, %.2f, %.2f), pose1(%.2f, %.2f, %.2f)",
            poses_.poses[0].position.x, poses_.poses[0].position.y, poses_.poses[0].position.z,
            poses_.poses[1].position.x, poses_.poses[1].position.y, poses_.poses[1].position.z);
        }
      }

      /** \brief Transforms the poses w.r.t the world reference frame.
      * @see tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr)
      */
      void transform_poses(){
        poses_.poses.resize(2);

        //converting apriltag poses w.r.t world
        geometry_msgs::msg::Pose tag1_pose_camera;
        tag1_pose_camera.position.x = tag1_camera.transform.translation.x;
        tag1_pose_camera.position.y = tag1_camera.transform.translation.y;
        tag1_pose_camera.position.z = tag1_camera.transform.translation.z;
        tag1_pose_camera.orientation = tag1_camera.transform.rotation;
        
        geometry_msgs::msg::Pose tag2_pose_camera;
        tag2_pose_camera.position.x = tag2_camera.transform.translation.x;
        tag2_pose_camera.position.y = tag2_camera.transform.translation.y;
        tag2_pose_camera.position.z = tag2_camera.transform.translation.z;
        tag2_pose_camera.orientation = tag2_camera.transform.rotation;

        std::string source_frame = tag1_camera.header.frame_id;
        std::string target_frame = "world";

        try {
          geometry_msgs::msg::TransformStamped transform =  tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);

          tf2::doTransform(tag1_pose_camera, poses_.poses[0], transform);
          tf2::doTransform(tag2_pose_camera, poses_.poses[1], transform);

          poses_.header.frame_id = target_frame;
          poses_.header.stamp = this->now();
        } catch (tf2::TransformException &ex) {
          RCLCPP_WARN(this->get_logger(), "No transformation found relative to world: %s", ex.what());
        }
      }

     /** \brief Makes a request to the service goal_detection for receiving the apriltag
      * poses given by apriltag_ros.
      * @param request the request object to use for the service.
      * @param response the response address where the service will store the result of the call.
      * @see Camera::Camera()
      */
      void handle_service(const shared_ptr<group33_assignment_2_interfaces::srv::PoseService::Request> request, shared_ptr<group33_assignment_2_interfaces::srv::PoseService::Response> response){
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
