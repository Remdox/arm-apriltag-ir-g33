#include "rclcpp/rclcpp.hpp"
#include "group33_assignment_1_interfaces/srv/pose_service.hpp"

#include <nav2_msgs/srv//manage_lifecycle_nodes.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <tf2/exceptions.h>

#include <memory>
#include <chrono>
#include <stdlib.h>

using namespace std::chrono_literals;

class Robot : public rclcpp::Node{
  public:
    Robot() : Node("robot"){
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

      /* Lidar topic Management */
      lidarSubscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&Robot::findTables, this, std::placeholders::_1));
      // std::placeholders::_1 is the request you need to pass to findTables, and that will be passed by ROS2
      // 10 QoS Depth -> history queue

      /* Service of communication with camera */
      /*
      cameraService_ = this->create_client<group33_assignment_1_interfaces::srv::PoseService>("goal_detection");
      auto request = std::make_shared<group33_assignment_1_interfaces::srv::PoseService::Request>();
      std::shared_ptr<group33_assignment_1_interfaces::srv::PoseService::Response> cameraResponse;
      int requestSuccessCode = this->makeServiceRequest<group33_assignment_1_interfaces::srv::PoseService>(cameraService_, request, cameraResponse, "camera");
      if(requestSuccessCode != 0){} ; // TODO: node shutdown?
      */

      //this->computeGoal();

      /* Navigation  */
      /* TODO: use a dedicated node for navigation, such that
       * the localization is handled with the constructor and the navigation is managed instead
       * by a service where the robot sets the goal and defines the type of navigation
       */
      initializeRobotLocalization();

      startNavigation();

      /* Tables detection */
      // while navigating, check for obstacles such as tables
      // or, alteconst sensor_msgs::msg::LaserScan::SharedPtr scanrnatively, check for tabels after reaching destination

      tablesPublisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/tables", 10);

    }
  private:
    // camera service
    rclcpp::Client<group33_assignment_1_interfaces::srv::PoseService>::SharedPtr cameraService_;

    // navigation
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPosePublisher_;
    rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr localizationLifecycleService_;
    geometry_msgs::msg::PoseWithCovarianceStamped initialPose_;
    geometry_msgs::msg::PoseWithCovarianceStamped currentPose_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidarSubscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr tablesPublisher_;
    geometry_msgs::msg::PoseArray tablesPose_;

    /* generic function for making a request to a service, used in our case for camerService_ and  localizationLifecycleService_ */
    template <typename T> int makeServiceRequest(typename rclcpp::Client<T>::SharedPtr client,
                                                 typename T::Request::SharedPtr request,
                                                 typename T::Response::SharedPtr &response,
                                                 std::string serviceName)
    {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Waiting for service %s...", serviceName.c_str());
      while(!client->wait_for_service(1s)){
        if(!rclcpp::ok()){
          RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for service. Exiting.");
          return 1;
        }
        RCLCPP_INFO(rclcpp::get_logger("rclpp"), "Service not available, waiting again...");
      }

      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Sending request to service %s", serviceName.c_str());
      auto future = client-> async_send_request(request);
      if(rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) == rclcpp::FutureReturnCode::SUCCESS){
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Received response");
      }
      else{
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call %s service", serviceName.c_str());
        client->remove_pending_request(future);
        return 2;
      }
      response = future.get();
      return 0;
    }

    void initializeRobotLocalization(){
      // starting localization node
      localizationLifecycleService_ = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_localization/manage_nodes", 10);
      auto lifeCycleRequest = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
      lifeCycleRequest->command = 0; // 0 = STARTUP
      std::shared_ptr<nav2_msgs::srv::ManageLifecycleNodes::Response> lifecycleResponse;
      int requestSuccessCode = this->makeServiceRequest<nav2_msgs::srv::ManageLifecycleNodes>(localizationLifecycleService_, lifeCycleRequest, lifecycleResponse, "lifecycle_manager_localization/manage_nodes");
      if(requestSuccessCode != 0){}; // TODO handle node shutdown in case of errors and handle situations where startup has already been done

      // publishing initial pose of the robot
      initialPosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
      initialPose_.header.stamp = this->now();
      initialPose_.header.frame_id = "map";
      initialPose_.pose.pose.position.x = 0.0;
      initialPose_.pose.pose.position.y = 0.0;
      initialPose_.pose.pose.orientation.z = 0.0;
      initialPose_.pose.pose.orientation.w = 1.0;

      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "publishing initial pose...");
      initialPosePublisher_->publish(initialPose_);
    }

    void startNavigation(){
      // starting navigation node
      // setting the destination of the robot

      // navigate_to_pose action
      // this->setGoal();
    }

    //TODO: return type: geometry_msgs::msg::Pose
    /*void computeGoal(){

    }*/

    /*void setGoal(geometry_msgs::msg::Pose goalPose){

    }*/

    // TODO: parameter name: scan
    void findTables(const sensor_msgs::msg::LaserScan::SharedPtr){

    }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Robot>());
  rclcpp::shutdown();
}
