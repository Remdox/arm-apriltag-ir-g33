#include "rclcpp/rclcpp.hpp"
#include "group33_assignment_2_interfaces/srv/pose_service.hpp"
#include "group33_assignment_2_interfaces/srv/color_service.hpp"
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <image_geometry/pinhole_camera_model.hpp>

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
      RCLCPP_INFO(this->get_logger(), "Ready to extract apriltag poses");

      // Added to delay the subscription to avoid "extrapolation into the past" errors during the lookupTransform
      RCLCPP_WARN(this->get_logger(), "Waiting 10s for TF tree initialization...");
      sleep_for(10s);

      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

      subscription_ = this->create_subscription<tf2_msgs::msg::TFMessage>("/tf", 10, bind(&Camera::tf_callback, this, placeholders::_1));

      service_ = this->create_service<group33_assignment_2_interfaces::srv::PoseService>("goal_detection", bind(&Camera::handle_service, this, placeholders::_1, placeholders::_2));

      image_subscription = this->create_subscription<sensor_msgs::msg::Image>("/rgb_camera/image", 10, bind(&Camera::image_callback, this, placeholders::_1));

      info_subscription = this->create_subscription<sensor_msgs::msg::CameraInfo>("/rgb_camera/camera_info", 10, bind(&Camera::info_callback, this, placeholders::_1));

      color_service = this->create_service<group33_assignment_2_interfaces::srv::ColorService>("color", bind(&Camera::handle_color, this, placeholders::_1, placeholders::_2));
    }
    private:
      std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
      std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
      Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription_;
      Service<group33_assignment_2_interfaces::srv::PoseService>::SharedPtr service_;
      Service<group33_assignment_2_interfaces::srv::ColorService>::SharedPtr color_service;
      geometry_msgs::msg::TransformStamped tag1_camera;
      geometry_msgs::msg::TransformStamped tag2_camera;
      geometry_msgs::msg::PoseArray poses_;
      bool apriltags_ = false;
      Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription;
      Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription;
      cv::Mat frame;
      string color_tag1;
      string color_tag2;
      image_geometry::PinholeCameraModel cam_model_;
      bool cam_info_ready_ = false;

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
          RCLCPP_INFO(this->get_logger(), "Both Apriltags found w.r.t 'world' reference frame: pose0(%.2f, %.2f, %.2f), pose1(%.2f, %.2f, %.2f)",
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

        string source_frame = tag1_camera.header.frame_id;
        string target_frame = "world";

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
        if(!apriltags_ || frame.empty() || !cam_info_ready_){
          RCLCPP_WARN(this->get_logger(), "AprilTags not ready yet. Waiting...");
          response->provided_poses.poses.clear();
          return;
        }
        // Detection of the color of each cube
        cv::Point3d p1_3d(tag1_camera.transform.translation.x, tag1_camera.transform.translation.y + 0.05, tag1_camera.transform.translation.z);
        cv::Point3d p2_3d(tag2_camera.transform.translation.x, tag2_camera.transform.translation.y + 0.05, tag2_camera.transform.translation.z);

        cv::Point2d uv1 = cam_model_.project3dToPixel(p1_3d);
        cv::Point2d uv2 = cam_model_.project3dToPixel(p2_3d);

        color_tag1 = get_color_at_point(static_cast<int>(uv1.x), static_cast<int>(uv1.y));
        color_tag2 = get_color_at_point(static_cast<int>(uv2.x), static_cast<int>(uv2.y));

        response->provided_poses = poses_;
        RCLCPP_INFO(this->get_logger(), "Sending back poses");
        for (size_t i = 0; i < poses_.poses.size(); ++i) {
          const auto &p = poses_.poses[i];
          RCLCPP_INFO(this->get_logger(), "Sending pose %zu: position(%.2f, %.2f, %.2f)", i, p.position.x, p.position.y, p.position.z);
        }

      }

      // Extraction of information from topic 'camera_info'
      void info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        cam_model_.fromCameraInfo(msg);
        cam_info_ready_ = true;
      }

      // Extraction of the image from topic 'image'
      void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        try {
            frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
        } catch (cv_bridge::Exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Error cv_bridge: %s", e.what());
        }
      }

      // Returns the color of a pixel
      std::string get_color_at_point(int u, int v) {
        if (frame.empty()) return "No frame";

        int offset = 5;
        if (u - offset < 0 || u + offset >= frame.cols || v - offset < 0 || v + offset >= frame.rows) {
            return "Out of bounds";
        }

        cv::Vec3b pixel = frame.at<cv::Vec3b>(v, u);

        int b = pixel[0];
        int g = pixel[1];
        int r = pixel[2];

        if (r > b + 50 && r > g + 50) return "Red";
        if (b > r + 50 && b > g + 50) return "Blue";

        return "Not detected";
      }

      // Prints the colors of the cubes on the terminal screen
      void handle_color(const shared_ptr<group33_assignment_2_interfaces::srv::ColorService::Request> request, shared_ptr<group33_assignment_2_interfaces::srv::ColorService::Response> response) {
        if (request->finished) {
          RCLCPP_INFO(this->get_logger(), "Color of cube associated to apriltag1: %s", color_tag1.c_str());
          RCLCPP_INFO(this->get_logger(), "Color of cube associated to apriltag2: %s", color_tag2.c_str());
          response->success = true;
        }
      }
};

int main(int argc, char **argv)
{
  init(argc, argv);
  spin(std::make_shared<Camera>());
  shutdown();
}
