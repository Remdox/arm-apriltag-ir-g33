#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "group33_assignment_1_interfaces/srv/pose_service.hpp"

#include <nav2_msgs/srv//manage_lifecycle_nodes.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <memory>
#include <chrono>
#include <stdlib.h>
#include <sstream>
#include <cmath>

#define _USE_MATH_DEFINES

using namespace std::chrono_literals;

class Robot : public rclcpp::Node{

  public:

    Robot() : Node("robot"){
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

      /* Lidar topic Management */
      lidarSubscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&Robot::scanEnvironment, this, std::placeholders::_1));
      // std::placeholders::_1 is the request you need to pass to findTables, and that will be passed by ROS2
      // 10 QoS Depth -> history queue

      /* Service of communication with camera */
      cameraService_ = this->create_client<group33_assignment_1_interfaces::srv::PoseService>("goal_detection");
      auto request = std::make_shared<group33_assignment_1_interfaces::srv::PoseService::Request>();
      int requestSuccessCode = -1;
      do{
        requestSuccessCode = this->makeServiceRequest<group33_assignment_1_interfaces::srv::PoseService>(cameraService_, request, cameraResponse_, "camera");

        if (requestSuccessCode != 0) {
          RCLCPP_ERROR(this->get_logger(), "Error in communicating with camera. Shutting down...");
          rclcpp::shutdown();
        };

        if (cameraResponse_->provided_poses.poses.empty()) {
          RCLCPP_INFO(this->get_logger(), "AprilTags not ready yet. Retrying...");
          rclcpp::sleep_for(500ms);
        }
      }while((cameraResponse_->provided_poses.poses.empty()) && rclcpp::ok());

      /* Navigation  */
      feedbackCancelPolicy_ = [](){return false;};
      succededResultPolicy_ = nullptr;
      canceledResultPolicy_ = nullptr;
      odomSubscription_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&Robot::updateOdomRobotPose, this, std::placeholders::_1));
      velPublisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
      target_pose_reached_ = false;

      rclcpp::sleep_for(std::chrono::seconds(2));
      initializeRobotLocalization();
      rclcpp::sleep_for(std::chrono::seconds(4));
      startNavigation(this->computeGoal());

      /* Tables detection */
      // while navigating, check for obstacles such as tables
      // or, alternatively, check for tabels after reaching destination
      tablesPublisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/tables", 10);

    }

    /* generic function for making a request to a service, used in our case for camerService_ and  localizationLifecycleService_ */
    template <typename T> int makeServiceRequest(typename rclcpp::Client<T>::SharedPtr  client,
                                                 typename T::Request::SharedPtr         request,
                                                 typename T::Response::SharedPtr       &response,
                                                 std::string                            serviceName)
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

  private:
    // camera service
    rclcpp::Client<group33_assignment_1_interfaces::srv::PoseService>::SharedPtr cameraService_;
    std::shared_ptr<group33_assignment_1_interfaces::srv::PoseService::Response> cameraResponse_;

    // navigation
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPosePublisher_;
    rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr localizationLifecycleService_;
    rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr navigationLifecycleService_;
    geometry_msgs::msg::PoseWithCovarianceStamped initialPose_;
    geometry_msgs::msg::PoseStamped currentPose_;
    geometry_msgs::msg::PoseStamped targetPose_;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigateToPoseClient_;
    std::function<bool()> feedbackCancelPolicy_;
    std::function<void()> succededResultPolicy_;
    std::function<void()> canceledResultPolicy_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSubscription_;
    geometry_msgs::msg::PoseStamped odomCurrentPose_;
    rclcpp::TimerBase::SharedPtr customAlgorithmTimer_;
    float yCorridorCentralLine_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velPublisher_;
    bool target_pose_reached_;

    // transforms
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // lidar / tables detection
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidarSubscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr tablesPublisher_;
    sensor_msgs::msg::LaserScan::SharedPtr scan_;
    geometry_msgs::msg::PoseArray tablesPose_;


    void initializeRobotLocalization(){
      // TODO: fix problem where navigation doesn't start because initialPose is not set
      // starting localization node
      localizationLifecycleService_ = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_localization/manage_nodes", 10);
      auto lifeCycleRequest = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
      lifeCycleRequest->command = 0; // 0 = STARTUP
      std::shared_ptr<nav2_msgs::srv::ManageLifecycleNodes::Response> lifecycleResponse;
      int requestSuccessCode = this->makeServiceRequest<nav2_msgs::srv::ManageLifecycleNodes>(localizationLifecycleService_, lifeCycleRequest, lifecycleResponse, "lifecycle_manager_localization/manage_nodes");
      if(requestSuccessCode != 0){
        RCLCPP_ERROR(this->get_logger(), "Can't start nav2 localization node. Shutting down...");
        rclcpp::shutdown();
      }; // TODO handle situations where startup has already been done

      // publishing initial pose of the robot
      initialPosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
      initialPose_.header.frame_id = "map";
      initialPose_.pose.pose.position.x = 0.0;
      initialPose_.pose.pose.position.y = 0.0;
      initialPose_.pose.pose.orientation.z = 0.0;
      initialPose_.pose.pose.orientation.w = 1.0;

      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "publishing initial pose...");
      /* base_scan messages interfere with AMCL getting the initialpose message.. so we send it a few times more */
      for(int i = 0; i < 3; i++){
        initialPose_.header.stamp = this->now();
        while(!tf_buffer_->canTransform("odom", "base_footprint", tf2::TimePointZero, 0s)){
          RCLCPP_WARN(this->get_logger(), "Waiting for transform from base_footprint to odom to be available...");
          initialPose_.header.stamp = this->now();
          rclcpp::sleep_for(std::chrono::milliseconds(500));
        }
        initialPosePublisher_->publish(initialPose_);
        rclcpp::sleep_for(std::chrono::milliseconds(800));
      }
    }

    void startNavigation(geometry_msgs::msg::PoseStamped goalPose){
      /* starting navigation node */
      navigationLifecycleService_ = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_navigation/manage_nodes");
      auto lifeCycleRequest = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
      lifeCycleRequest->command = 0; // 0 = STARTUP
      std::shared_ptr<nav2_msgs::srv::ManageLifecycleNodes::Response> lifecycleResponse;
      int requestSuccessCode = this->makeServiceRequest<nav2_msgs::srv::ManageLifecycleNodes>(navigationLifecycleService_, lifeCycleRequest, lifecycleResponse, "lifecycle_manager_navigation/manage_nodes");
      if(requestSuccessCode != 0){
        RCLCPP_ERROR(this->get_logger(), "Can't start nav2 navigation node. Shutting down...");
        rclcpp::shutdown();
      } // TODO handle situations where startup has already been done

      /* sending destination to navigate_to_pose action */
      navigateToPoseClient_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this, "navigate_to_pose");
      if (!this->navigateToPoseClient_->wait_for_action_server()) {
        RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
        rclcpp::shutdown();
      }

      feedbackCancelPolicy_ = [this](){return this->checkRobotInCorridor(1);};
      canceledResultPolicy_ = [this](){
        RCLCPP_WARN(this->get_logger(), "--- Goal canceled in order to start using the CUSTOM algorithm ---\n");
        this->useCustomAlgorithm();
      };

      targetPose_ = goalPose;
      this->sendGoal(targetPose_);
    }

    geometry_msgs::msg::PoseStamped computeGoal(){
      geometry_msgs::msg::Pose goal;
      geometry_msgs::msg::PoseStamped goal_stamped;

      // TODO: temp pose
      /*
       * goal.position.x = 12.0;
         goal.position.y = -2.5;
      */

      auto poses = cameraResponse_->provided_poses.poses;
      goal.position.x = (poses[0].position.x + poses[1].position.x) / 2.0;
      goal.position.y = (poses[0].position.y + poses[1].position.y) / 2.0;

      goal.position.z = 0.0;
      goal.orientation.w = 1.0;

      RCLCPP_INFO(this->get_logger(), "Computed goal at (%.2f, %.2f)", goal.position.x, goal.position.y);

      goal_stamped.header.frame_id = "map";
      goal_stamped.header.stamp = this->now();
      goal_stamped.pose = goal;

      return goal_stamped;
    }

    void sendGoal(geometry_msgs::msg::PoseStamped goalPose){
      auto goalRequest = nav2_msgs::action::NavigateToPose::Goal();
      goalRequest.pose = goalPose;

      RCLCPP_INFO(this->get_logger(), "Sending goal");

      auto sendGoalOptions = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();

      sendGoalOptions.goal_response_callback = std::bind(&Robot::goalResponseCallback, this, std::placeholders::_1);

      sendGoalOptions.feedback_callback =
      std::bind(&Robot::feedbackCallback, this, std::placeholders::_1, std::placeholders::_2);

      sendGoalOptions.result_callback =
      std::bind(&Robot::resultCallback, this, std::placeholders::_1, goalPose);

      this->navigateToPoseClient_->async_send_goal(goalRequest, sendGoalOptions);
    }

    void scanEnvironment(const sensor_msgs::msg::LaserScan::SharedPtr scan){
      this->scan_ = scan;
      if(!target_pose_reached_){
        return;
      } else{
        // detectTables(scan);
      }
    }

    void updateOdomRobotPose(const nav_msgs::msg::Odometry::SharedPtr odom){
      this->odomCurrentPose_.header = odom->header;
      this->odomCurrentPose_.pose = odom->pose.pose;
      RCLCPP_INFO(this->get_logger(), "ODOM UPDATE: %f", odomCurrentPose_.pose.position.x);
    }

    void updateMapRobotPose(){
      auto timeout = tf2::Duration(std::chrono::milliseconds(1500));
      auto poseTimestamp = rclcpp::Time(odomCurrentPose_.header.stamp);
      RCLCPP_INFO(this->get_logger(), "@@ Current_pose_x before update: %f \n", currentPose_.pose.position.x);
      if (!tf_buffer_->canTransform("map", "odom", poseTimestamp, tf2::Duration(0))) {
        RCLCPP_WARN(this->get_logger(), "Can't transform from 'odom' to 'map' (TF non disponibile). Skipping update.");
        return;
      }
      try{
        auto transformStamped = tf_buffer_->lookupTransform("map", "odom", poseTimestamp, timeout);

        tf2::doTransform(odomCurrentPose_, currentPose_, transformStamped);
        currentPose_.header.stamp = this->get_clock()->now();
        RCLCPP_INFO(this->get_logger(), "Current_pose_x after update: %f @@ \n", currentPose_.pose.position.x);
      }
      catch(const tf2::TransformException &e){
        RCLCPP_ERROR(this->get_logger(), "Error during transform from 'odom to 'map': %s. Shutting down...", e.what());
      }
    }

    void useCustomAlgorithm(){
      feedbackCancelPolicy_ = [this](){return this->checkRobotInCorridor(6);};
      canceledResultPolicy_ = [this](){
        RCLCPP_WARN(this->get_logger(), "--- Goal canceled in order to stop using the CUSTOM algorithm ---\n");
        feedbackCancelPolicy_ = [](){return false;};
        canceledResultPolicy_ = nullptr;
        succededResultPolicy_ = [this](){target_pose_reached_ = true;};
        this->sendGoal(targetPose_);
      };
      auto period = std::chrono::milliseconds(150);
      /* the timer is useful to get a non-blocking loop for running the algorithm
       * (= the callback updating odomPose_ is still called and currentPose_ remains accurate) */
      yCorridorCentralLine_ = currentPose_.pose.position.y;
      customAlgorithmTimer_ = this->create_wall_timer(period, std::bind(&Robot::customAlgorithmLoop, this));
    }

    void customAlgorithmLoop(){
      if(feedbackCancelPolicy_()){
        /* CUSTOM algorithm TERMINATION logic */
        customAlgorithmTimer_->cancel();
        auto vel = std::make_unique<geometry_msgs::msg::Twist>();
        vel->linear.x = 0.0;
        vel->angular.z = 0.0;
        velPublisher_->publish(std::move(vel));

        canceledResultPolicy_();
        return;
      }
      /* CUSTOM algorithm loop: simple proportional control of the error over the distance from the central line */
      /* Note: even a simple vel->angular.z = 0 would kind of work for reaching this short corridor */
      /* robot direction of travel is the 0rad start angle of /scan */
      float currentY = currentPose_.pose.position.y;
      float yError = yCorridorCentralLine_ - currentY;
      const float MAX_ANGULAR_VEL = 0.5;
      float proportionalSteering = 0.5 * yError;

      proportionalSteering = std::min(std::max(proportionalSteering, -MAX_ANGULAR_VEL), MAX_ANGULAR_VEL);
      auto vel = std::make_unique<geometry_msgs::msg::Twist>();
      vel->linear.x = 1.0;
      vel->angular.z = proportionalSteering;

      RCLCPP_INFO(this->get_logger(), "Steering: %.2f", vel->angular.z);
      velPublisher_->publish(std::move(vel));
      updateMapRobotPose();
    }


    void goalResponseCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr &goalHandle)
    {
      if (!goalHandle){
        RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      }
      else{
        RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
      }
    }

    int checkRobotInCorridor(int maxRobotPosition){
      if(currentPose_.pose.position.x > maxRobotPosition) return true;
      else return false;
    }

    void feedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goalHandle, const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
    {
      std::stringstream ss;
      currentPose_ = feedback->current_pose;
      ss << "Navigation time (s): " << feedback->navigation_time.sec << std::endl;
      ss << "Position (x, y, z): ("
         << currentPose_.pose.position.x << ", "
         << currentPose_.pose.position.y << ", "
         << currentPose_.pose.position.z << ")\n";
      ss << "Estimated time remaining (s): " << feedback->estimated_time_remaining.sec  << std::endl;
      ss << "Distance remaining (m): " << feedback->distance_remaining  << std::endl;

      RCLCPP_INFO(this->get_logger(), ss.str().c_str());

      /* check if the policy is null is not strictly needed in this case, but useful in general if not initialized */
      if(feedbackCancelPolicy_){
        if(feedbackCancelPolicy_()){
          RCLCPP_INFO(this->get_logger(), "Feedback instructed to cancel the goal");
          if(goalHandle){
            auto cancelFuture = navigateToPoseClient_->async_cancel_goal(goalHandle);
          }
          else RCLCPP_ERROR(this->get_logger(), "No goal to cancel!");
        }
      }
    }

    void resultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result, geometry_msgs::msg::PoseStamped goalPose)
    {
      std::stringstream ss;
      ss << "Result received: ";
      switch(result.code){
        case rclcpp_action::ResultCode::SUCCEEDED:
          ss << "Robot arrived successfully at Position (x, y, z): ("
             << goalPose.pose.position.x << ", "
             << goalPose.pose.position.y << ", "
             << goalPose.pose.position.z << ")\n";
          RCLCPP_INFO(this->get_logger(), ss.str().c_str());
          if(succededResultPolicy_){
            succededResultPolicy_();
          }
          break;
        case rclcpp_action::ResultCode::ABORTED:
          ss << "Goal was aborted" << std::endl;
          RCLCPP_ERROR(this->get_logger(), ss.str().c_str());
          return;
        case rclcpp_action::ResultCode::CANCELED:
          ss << "Goal was canceled" << std::endl;
          RCLCPP_WARN(this->get_logger(), ss.str().c_str());
          /* Note: checking if there actually is a policy to use in this case */
          if(canceledResultPolicy_){
            canceledResultPolicy_();
          }
          else{
            RCLCPP_WARN(this->get_logger(), "No canceled result policy specified.");
          }
          return;
        default:
          ss << "Unknown result code" << std::endl;
          RCLCPP_ERROR(this->get_logger(), ss.str().c_str());
          return;
      }
    }

    // TODO: parameter name: scan
    void detectTables(const sensor_msgs::msg::LaserScan::SharedPtr){

    }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Robot>());
  rclcpp::shutdown();
}
