#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "group33_assignment_1_interfaces/srv/pose_service.hpp"

#include <nav2_msgs/srv//manage_lifecycle_nodes.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include <tf2/exceptions.h>

#include <memory>
#include <chrono>
#include <stdlib.h>
#include <sstream>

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
      cameraService_ = this->create_client<group33_assignment_1_interfaces::srv::PoseService>("goal_detection");
      auto request = std::make_shared<group33_assignment_1_interfaces::srv::PoseService::Request>();
      int requestSuccessCode = -1;
      do{
        requestSuccessCode = this->makeServiceRequest<group33_assignment_1_interfaces::srv::PoseService>(cameraService_, request, cameraResponse_, "camera");

        if (requestSuccessCode != 0) {};

        if (cameraResponse_->provided_poses.poses.empty()) {
          RCLCPP_INFO(this->get_logger(), "AprilTags not ready yet. Retrying...");
          rclcpp::sleep_for(500ms);
        }
      } while ((cameraResponse_->provided_poses.poses.empty()) && rclcpp::ok());
      //int requestSuccessCode = this->makeServiceRequest<group33_assignment_1_interfaces::srv::PoseService>(cameraService_, request, cameraResponse_, "camera");
      //if(requestSuccessCode != 0){} ; // TODO: node shutdown?

      this->computeGoal();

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
    std::shared_ptr<group33_assignment_1_interfaces::srv::PoseService::Response> cameraResponse_;

    // navigation
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPosePublisher_;
    rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr localizationLifecycleService_;
    rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr navigationLifecycleService_;
    geometry_msgs::msg::PoseWithCovarianceStamped initialPose_;
    geometry_msgs::msg::PoseWithCovarianceStamped currentPose_;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigateToPoseClient_;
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
      navigationLifecycleService_ = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_navigation/manage_nodes");
      auto lifeCycleRequest = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
      lifeCycleRequest->command = 0; // 0 = STARTUP
      std::shared_ptr<nav2_msgs::srv::ManageLifecycleNodes::Response> lifecycleResponse;
      int requestSuccessCode = this->makeServiceRequest<nav2_msgs::srv::ManageLifecycleNodes>(navigationLifecycleService_, lifeCycleRequest, lifecycleResponse, "lifecycle_manager_navigation/manage_nodes");
      if(requestSuccessCode != 0){}; // TODO handle node shutdown in case of errors and handle situations where startup has already been done
      // setting the destination of the robot

      // navigate_to_pose action
      navigateToPoseClient_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this, "navigate_to_pose");
      if (!this->navigateToPoseClient_->wait_for_action_server()) {
        RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
        rclcpp::shutdown();
      }

      /* TODO: temp Pose, change to comptued goal! */
      geometry_msgs::msg::PoseStamped targetPose;
      targetPose.header.stamp = this->now();
      targetPose.header.frame_id = "map";
      targetPose.pose.position.x = 12.0;
      targetPose.pose.position.y = -2.5;
      targetPose.pose.orientation.z = 0.0;
      targetPose.pose.orientation.w = 1.0;

      this->setGoal(targetPose);
    }

    geometry_msgs::msg::Pose computeGoal(){
      geometry_msgs::msg::Pose goal;

      auto poses = cameraResponse_->provided_poses.poses;
      goal.position.x = (poses[0].position.x + poses[1].position.x) / 2.0;
      goal.position.y = (poses[0].position.y + poses[1].position.y) / 2.0;
      goal.position.z = 0.0;
      goal.orientation.w = 1.0;

      RCLCPP_INFO(this->get_logger(), "Computed goal at (%.2f, %.2f)", goal.position.x, goal.position.y);
      return goal;
    }

    void setGoal(geometry_msgs::msg::PoseStamped goalPose){
      auto goalRequest = nav2_msgs::action::NavigateToPose::Goal();
      goalRequest.pose = goalPose;

      RCLCPP_INFO(this->get_logger(), "Sending goal");

      auto sendGoalOptions = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();

      sendGoalOptions.goal_response_callback = std::bind(&Robot::goal_response_callback, this, std::placeholders::_1);

      sendGoalOptions.feedback_callback =
      std::bind(&Robot::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);

      sendGoalOptions.result_callback =
      std::bind(&Robot::result_callback, this, std::placeholders::_1, goalPose);

      this->navigateToPoseClient_->async_send_goal(goalRequest, sendGoalOptions);
    }


    void goal_response_callback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr & goal_handle)
    {
      if (!goal_handle){
        RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      }
      else{
        RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
      }
    }


    void feedback_callback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr, const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
    {
      std::stringstream ss;
      ss << "Navigation time (s): " << feedback->navigation_time.sec << std::endl;
      ss << "Position (x, y, z): ("
         << feedback->current_pose.pose.position.x << ", "
         << feedback->current_pose.pose.position.y << ", "
         << feedback->current_pose.pose.position.z << ")\n";
      ss << "Estimated time remaining (s): " << feedback->estimated_time_remaining.sec  << std::endl;
      ss << "Distance remaining (m): " << feedback->distance_remaining  << std::endl;

      RCLCPP_INFO(this->get_logger(), ss.str().c_str());
    }

    void result_callback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result, geometry_msgs::msg::PoseStamped goalPose)
    {
      std::stringstream ss;
      ss << "Result received: ";
      switch(result.code){
        case rclcpp_action::ResultCode::SUCCEEDED:
          ss << "Robot arrived succesfully at Position (x, y, z): ("
             << goalPose.pose.position.x << ", "
             << goalPose.pose.position.y << ", "
             << goalPose.pose.position.z << ")\n";
          RCLCPP_INFO(this->get_logger(), ss.str().c_str());
          break;
        case rclcpp_action::ResultCode::ABORTED:
          ss << "Goal was aborted" << std::endl;
          RCLCPP_ERROR(this->get_logger(), ss.str().c_str());
          return;
        case rclcpp_action::ResultCode::CANCELED:
          ss << "Goal was aborted" << std::endl;
          RCLCPP_ERROR(this->get_logger(), ss.str().c_str());
          return;
        default:
          ss << "Unknown result code" << std::endl;
          RCLCPP_ERROR(this->get_logger(), ss.str().c_str());
          return;
      }
    }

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
