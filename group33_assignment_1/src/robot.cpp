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

    /** \brief Constructor that handles navigation of the robot and detection of the tables.
     * @details The constructor:
     * - Subscribes the robot to the /scan topic and updates its data as the lidar scans the scanEnvironment;
     * - Has a robust communication with the camera, where it waits for receiving the poses of the apriltags;
     * - Computes the destination and sends the goal to the nav2 navigation node;
     * - Cancels the nav2 navigation goal and starts its own custom navigation algorithm at the start of the corridor, than
     * it stops again at the end of the corridor and resumes the nav2 navigation to the destination;
     * - When the destination is reached, starts the detection of the tables and publishes the result to /tables w.r.t the odom frame.
    */
    Robot() : Node("robot"){
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

      /* Lidar topic Management and tabels detection*/
      lidarSubscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&Robot::scanEnvironment, this, std::placeholders::_1));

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
      tablesPublisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/tables", 10);

      rclcpp::sleep_for(2s);
      initializeRobotLocalization();
      rclcpp::sleep_for(4s);
      startNavigation(this->computeGoal());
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
    std::function<bool()> feedbackCancelPolicy_; /** The policy can be set and changed multiple times or even be null. */
    std::function<void()> succededResultPolicy_; /** The policy can be set and changed multiple times or even be null. */
    std::function<void()> canceledResultPolicy_; /** The policy can be set and changed multiple times or even be null. */
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSubscription_;
    geometry_msgs::msg::PoseStamped odomCurrentPose_; /** Useful for updating the current pose during the custom navigation. */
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

    /** \brief Generic function for making a request to a service, used in our case for
     * cameraService_ and  localizationLifecycleService_
     * @param client the client object interacting with the service
     * @param request the request object to use for the service
     * @param response the response address where the service will store the result of the call
     * @param serviceName the name of the service used for the logs
     * @param msTimeout the timeout given for receiving a response from the service. To not have timeout, it can be set to 0 or even not specified at all. In this case. its overloaded alternative is called.
     * @return An integer representing the success code for the service call.
     * - SUCCESS: 0
     * - INTERRUPTED: 1
     * - FAILED: 2
     * - TIMEOUT: 3
     * @see makeServiceRequest(typename rclcpp::Client<T>::SharedPtr, typename T::Request::SharedPtr, typename T::Response::SharedPtr&, std::string, std::chrono::milliseconds)
     */
    template <typename T> int makeServiceRequest(typename rclcpp::Client<T>::SharedPtr  client,
                                                 typename T::Request::SharedPtr         request,
                                                 typename T::Response::SharedPtr       &response,
                                                 std::string                            serviceName,
                                                 std::chrono::milliseconds              msTimeout)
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
      rclcpp::FutureReturnCode futureStatus;
      if(msTimeout == 0ms)
           futureStatus = rclcpp::spin_until_future_complete(this->get_node_base_interface(), future);
      else futureStatus = rclcpp::spin_until_future_complete(this->get_node_base_interface(), future, msTimeout);
      if(futureStatus == rclcpp::FutureReturnCode::SUCCESS)
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Received response");
      else if(futureStatus == rclcpp::FutureReturnCode::TIMEOUT){
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Service call to %s timed out", serviceName.c_str());
        return 3;
      }
      else{
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call %s service", serviceName.c_str());
        client->remove_pending_request(future);
        return 2;
      }
      response = future.get();
      return 0;
    }

    /** \brief Generic function for making a request to a service, used in our case for
     * camerService_ and  localizationLifecycleService_. This version doesn't have timeout
     * @param client the client object interacting with the service
     * @param request the request object to use for the service
     * @param response the response address where the service will store the result of the call
     * @param serviceName the name of the service used for the logs
     * @return An integer representing the success code for the service call.
     * - SUCCESS: 0
     * - INTERRUPTED: 1
     * - FAILED: 2
     * - TIMEOUT: 3
     * @see makeServiceRequest(typename rclcpp::Client<T>::SharedPtr, typename T::Request::SharedPtr, typename T::Response::SharedPtr&, std::string, std::chrono::milliseconds)
     */
    template <typename T> int makeServiceRequest(typename rclcpp::Client<T>::SharedPtr  client,
                                                 typename T::Request::SharedPtr         request,
                                                 typename T::Response::SharedPtr       &response,
                                                 std::string                            serviceName)
    {
      return makeServiceRequest<T>(client, request, response, serviceName, std::chrono::milliseconds(0));
    }


    /** \brief Handles the start of start nav2 localization node and publishes the initial pose as the origin of the map.
     * @see publishPose()
     * @see startNavigation(geometry_msgs::msg::PoseStamped)
     */
    void initializeRobotLocalization(){
      // starting localization node
      localizationLifecycleService_ = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_localization/manage_nodes", 10);
      auto lifeCycleRequest = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
      lifeCycleRequest->command = 0; // 0 = STARTUP
      std::shared_ptr<nav2_msgs::srv::ManageLifecycleNodes::Response> lifecycleResponse;
      int requestSuccessCode = this->makeServiceRequest<nav2_msgs::srv::ManageLifecycleNodes>(localizationLifecycleService_, lifeCycleRequest, lifecycleResponse, "lifecycle_manager_localization/manage_nodes");
      if(requestSuccessCode != 0){
        RCLCPP_ERROR(this->get_logger(), "Can't start nav2 localization node. Shutting down...");
        rclcpp::shutdown();
      };

      // publishing initial pose of the robot
      initialPosePublisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
      initialPose_.header.frame_id = "map";
      initialPose_.pose.pose.position.x = 0.0;
      initialPose_.pose.pose.position.y = 0.0;
      initialPose_.pose.pose.orientation.z = 0.0;
      initialPose_.pose.pose.orientation.w = 1.0;

      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "publishing initial pose...");
      /* base_scan messages interfere with AMCL getting the initialpose message.. so we send it a few times more */
      publishPose();
    }

    /** \brief Robust publishing of initial pose.
     * @details It first checks that amcl can perform the transform [base_footprint]->[odom]
     * for a recent timestamp of the pose. Then the pose is published 3 times to have multiple opportunities for amcl to register
     * the message.
     * @see initializeRobotLocalization()
     * @see startstartNavigation(geometry_msgs::msg::PoseStamped goalPose)eometry_msgs::msg::PoseStamped goalPose)
     */
    void publishPose(){
      initialPose_.header.stamp = this->now();
      while(!tf_buffer_->canTransform("odom", "base_footprint", tf2::TimePointZero, 0s)){
        RCLCPP_WARN(this->get_logger(), "Waiting for transform from base_footprint to odom to be available...");
        rclcpp::sleep_for(500ms);
      }
      for(int i = 0; i < 3; i++){
        initialPosePublisher_->publish(initialPose_);
        rclcpp::sleep_for(800ms);
        initialPose_.header.stamp = this->now();
      }
    }

    /** \brief Handles the start of start nav2 navigation node.
     * @details If the request for starting the node takes too long to receive
     * a response, the function will repeat the publishing of the initial pose. This makes it extremely unlikely to have the
     * execution of the program blocked by the nav2 navigation node not starting up due to incomplete configurations.
     * If an unexpected error occurs, the node is shutdown by the function.
     * @see publishPose()
     * @see initializeRobotLocalization()
     */
    void startNavigation(geometry_msgs::msg::PoseStamped goalPose){
      /* starting navigation node */
      navigationLifecycleService_ = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_navigation/manage_nodes");
      auto lifeCycleRequest = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
      lifeCycleRequest->command = 0; // 0 = STARTUP
      std::shared_ptr<nav2_msgs::srv::ManageLifecycleNodes::Response> lifecycleResponse;
      int requestSuccessCode = -1;
      do{
        requestSuccessCode = this->makeServiceRequest<nav2_msgs::srv::ManageLifecycleNodes>(navigationLifecycleService_, lifeCycleRequest, lifecycleResponse, "lifecycle_manager_navigation/manage_nodes", 3s);
        if(requestSuccessCode == 3){
          RCLCPP_WARN(this->get_logger(), "Can't start nav2 navigation node by timeout. Re-trying...");
          publishPose();
        }
        else if(requestSuccessCode != 0){
          RCLCPP_ERROR(this->get_logger(), "Can't start nav2 navigation node. Shutting down...");
          break;
        }
      }while(requestSuccessCode == 3);
      if(requestSuccessCode != 0) rclcpp::shutdown();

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

    /** \brief Computes the center of the two apriltag poses received by the camera.
     * @see Robot::Robot()
     */
    geometry_msgs::msg::PoseStamped computeGoal(){
      geometry_msgs::msg::Pose goal;
      geometry_msgs::msg::PoseStamped goal_stamped;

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

    /** \brief Prepares the goal, its options and sends it to the navigate_to_pose action.
     * @param goalPose the timestamped pose of the destination.
     * @see startstartNavigation(geometry_msgs::msg::PoseStamped goalPose)eometry_msgs::msg::PoseStamped)
     */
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

    /** \brief Callback that updates the attribute scan_ with the most recent scan given by the lidar. If the target pose is reached, it calls the function for tables detection.
     * @param scan the pointer used for the scan message received by the topi /scan.
     * @see detectTables(const sensor_msgs::msg::LaserScan::SharedPtr)
     */
    void scanEnvironment(const sensor_msgs::msg::LaserScan::SharedPtr scan){
      this->scan_ = scan;
      if(!target_pose_reached_){
        return;
      } else{
        detectTables(scan);
      }
    }

    /** \brief Callback that updates the attribute odomCurrentPose_ with the most recent odom data given by the sensors.
     * @param scan the pointer used for the scan message received by the topi /scan.
     * @see detectTables(const sensor_msgs::msg::LaserScan::SharedPtr)
     */
    void updateOdomRobotPose(const nav_msgs::msg::Odometry::SharedPtr odom){
      this->odomCurrentPose_.header = odom->header;
      this->odomCurrentPose_.pose = odom->pose.pose;
    }

    /** \brief Fast but robust function which updates the current pose of the robot w.r.t the map frame by applying a transform to the pose of the robot w.r.t the odom frame. If the transform cannot be applied, an error is shown but the execution of the program is not interrupted.
     * @see useCustomAlgorithm()
     */
    void updateMapRobotPose(){
      auto timeout = tf2::Duration(1500ms);
      auto poseTimestamp = rclcpp::Time(odomCurrentPose_.header.stamp);
      RCLCPP_INFO(this->get_logger(), "@@ Current_pose_x before update: %f", currentPose_.pose.position.x);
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

    /** \brief Starts a non-blocking loop where the custom algorithm is run. The policies for stopping the CUSTOM algorithm and the policies for stopping the next navigation algorithm are also set here. Also sets the central line used as reference for the loop of the CUSTOM algorithm.
     * @see customAlgorithmLoop()
     * @see checkRobotInCorridor(int maxRobotPosition)
     * @see feedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goalHandle, const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
     * @see resultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result, geometry_msgs::msg::PoseStamped goalPose)
     * @see scanEnvironment(const sensor_msgs::msg::LaserScan::SharedPtr scan)
     */
    void useCustomAlgorithm(){
      feedbackCancelPolicy_ = [this](){return this->checkRobotInCorridor(6);};
      canceledResultPolicy_ = [this](){
        RCLCPP_WARN(this->get_logger(), "--- Goal canceled in order to stop using the CUSTOM algorithm ---\n");
        feedbackCancelPolicy_ = [](){return false;};
        canceledResultPolicy_ = nullptr;
        succededResultPolicy_ = [this](){target_pose_reached_ = true;};
        this->sendGoal(targetPose_);
      };
      auto timeInterval = 150ms;
      /* the timer is useful to get a non-blocking loop for running the algorithm
       * (= the callback updating odomPose_ is still called and currentPose_ remains accurate) */
      yCorridorCentralLine_ = currentPose_.pose.position.y;
      customAlgorithmTimer_ = this->create_wall_timer(timeInterval, std::bind(&Robot::customAlgorithmLoop, this));
    }

    /** \brief The custom algorithm implemented is a simple proportional control of the error over the distance from a central line. The policies used for the termination logic are decided by the function useCustomAlgorithm().
     * @see useCustomAlgorithm()
     * @see updateMapRobotPose()
     * @see feedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goalHandle, const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
     * @see resultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result, geometry_msgs::msg::PoseStamped goalPose)
     */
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

      RCLCPP_INFO(this->get_logger(), "Steering: %.5f", vel->angular.z);
      velPublisher_->publish(std::move(vel));
      updateMapRobotPose();
    }

    /** \brief Simple function that checks position of the robot inside the corridor relative to the map frame. Useful just to reduce the size of the definitions of the policies as lambda functions. Used as check for either entering or exiting the corridor.
     * @param maxRobotPosition the threshold x position for which the function returns true if it is passed by the robot.
     * @return a boolean which is true if robot is over the threshold.
     * @see useCustomAlgorithm()
     * @see startNavigation(geometry_msgs::msg::PoseStamped goalPose)
     */
    bool checkRobotInCorridor(int maxRobotPosition){
      if(currentPose_.pose.position.x > maxRobotPosition) return true;
      else return false;
    }

    /** \brief Callback used for the response of the navigate_to_pose action, but can be used for any action.
     * @param goalHandle pointer to the ClientGoalHandle object for the action to use.
     * @see sendGoal(geometry_msgs::msg::PoseStamped goalPose)
     */
    void goalResponseCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr &goalHandle)
    {
      if (!goalHandle){
        RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      }
      else{
        RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
      }
    }

    /** \brief Callback used for the feedback of the navigate_to_pose action.
     * @details
     * In order to improve the adaptability of the function, a policy function **feedbackCancelPolicy_()** can be defined from the
     * outside. If the policy function to cancel the goal has been defined, this callback will check its returned state during the
     * entire feedback phase and if the condtions of the policy function are met, this callback will cancel of the goal.
     * This is used for canceling the navigation algorithm at the start of the corridor. The same policies are then used to stop
     * the custom algorithm, but this callback is actually not involved in that case.
     * @param goalHandle pointer to the ClientGoalHandle object for the action to use.
     * @param feedback pointer of the address where the feedback given by the action is stored.
     * @see sendGoal(geometry_msgs::msg::PoseStamped goalPose)
     * @see resultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result, geometry_msgs::msg::PoseStamped goalPose)
     * @see startNavigation(geometry_msgs::msg::PoseStamped goalPose)eometry_msgs::msg::PoseStamped goalPose)
     * @see useCustomAlgorithm()
     */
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

    /** \brief Callback used for the result of the navigate_to_pose action.
     * @details
     * In order to improve the adaptability of the function, two policies functions can be defined from the outside:
     * -  **succededResultPolicy_()** handles what to do if the navigation is successful. Useful to define for when the robot reaches the final
     * pose and it needs to transition to detecting the tables.
     * -  **canceledResultPolicy_()** handles what to do if the navigation is canceled. Useful to define for when the navigation is
     * stopped in order to use the CUSTOM aglorithm.
     *
     * @param goalPose the targetPose to reach, used only for logs.
     * @see sendGoal(geometry_msgs::msg::PoseStamped goalPose)
     * @see feedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goalHandle, const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
     * @see startNavigation(geometry_msgs::msg::PoseStamped goalPose)eometry_msgs::msg::PoseStamped goalPose)
     * @see useCustomAlgorithm()
     */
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

    /** \brief Function for detecting the tables.
     * @param scan the input Lidar message.
     * @details The algorithm identifies tables by checking if the range difference
     * between consecutive measurements of the lidar is below a threshold (0.20m).
     * Valid sequences of ranges must meet two criteria:
     * 1. **Angular Size:** Number of ranges must be between 4 and 20.
     * 2. **Physical Diameter:** Estimated width must be between 0.05m and 0.40m.
     * Poses are calculated by converting the cluster's average range and middle angle
     * from polar to Cartesian coordinates.
     * @see scanEnvironment(const sensor_msgs::msg::LaserScan::SharedPtr scan)
     */
    void detectTables(const sensor_msgs::msg::LaserScan::SharedPtr scan){
      geometry_msgs::msg::PoseArray current_tables_poses;
      current_tables_poses.header.stamp = this->now();
      current_tables_poses.header.frame_id = scan->header.frame_id;

      auto scannedAnglesDistance = &scan->ranges;
      double currentSequenceDistance = 0;
      double currentSequenceMaxDifference = 0.20; // max_differences between two consecutive measurements
      double currentSequenceNumRanges = 0;
      double distanceCurrentRangeFromSequence = 0;
      int minObjectSizeInRangeIncrements = 4;
      int maxObjectSizeInRangeIncrements = 20;
      double minTableDiameter = 0.05;
      double maxTableDiameter = 0.40;
      double currentSequenceRangesSum = 0;
      int currentSequenceStart = -1;

      for(long unsigned i=0; i < scannedAnglesDistance->size(); i++){
        if(currentSequenceDistance == 0){
          currentSequenceDistance = scannedAnglesDistance->at(i);
          currentSequenceNumRanges = 1;
        }else{
          distanceCurrentRangeFromSequence = std::abs(scannedAnglesDistance->at(i) - currentSequenceDistance);
          /* if a high distance difference is found, then there could be an apple */
          if(distanceCurrentRangeFromSequence > currentSequenceMaxDifference){
            if(currentSequenceNumRanges >= minObjectSizeInRangeIncrements && currentSequenceNumRanges <= maxObjectSizeInRangeIncrements){
              /* Computation of the pose of the table*/
              double tableAvgRanges = currentSequenceRangesSum / currentSequenceNumRanges;
              double estimatedWidth = tableAvgRanges * currentSequenceNumRanges * scan->angle_increment;

              if(estimatedWidth >= minTableDiameter && estimatedWidth <= maxTableDiameter){
                double tableMiddleNumRanges = currentSequenceStart + currentSequenceNumRanges / 2.0;
                double tableMiddleAngle = scan->angle_min + tableMiddleNumRanges * scan->angle_increment;

                geometry_msgs::msg::Pose tablePose;
                tablePose.position.x = tableAvgRanges * std::cos(tableMiddleAngle);
                tablePose.position.y = tableAvgRanges * std::sin(tableMiddleAngle);
                tablePose.orientation.w = 1.0;

                current_tables_poses.poses.push_back(tablePose);
              }
            }
            currentSequenceDistance = scannedAnglesDistance->at(i);
            currentSequenceNumRanges = 1;
            // pose variables init
            currentSequenceRangesSum = scannedAnglesDistance->at(i);
            currentSequenceStart = i;
          }else{
            currentSequenceDistance = scannedAnglesDistance->at(i);
            currentSequenceNumRanges++;
            currentSequenceRangesSum += scannedAnglesDistance->at(i);
          }
        }
      }

      // Pose w.r.t odom
      geometry_msgs::msg::PoseArray table_poses_odom;
      table_poses_odom.header.stamp = this->now();
      table_poses_odom.header.frame_id = "odom";

      std::string source_frame = current_tables_poses.header.frame_id;
      std::string target_frame = "odom";

      try {
        geometry_msgs::msg::TransformStamped transform =  tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
        for (const auto& table_pose_lidar : current_tables_poses.poses) {
          geometry_msgs::msg::Pose table_pose_odom;

          tf2::doTransform(table_pose_lidar, table_pose_odom, transform);

          table_poses_odom.poses.push_back(table_pose_odom);
        }
        tablesPublisher_->publish(table_poses_odom);
        RCLCPP_INFO(this->get_logger(), "Published %lu tables poses relative to odom", table_poses_odom.poses.size());
        RCLCPP_INFO(this->get_logger(), "Tables positions:");
        for(size_t i=0; i < table_poses_odom.poses.size(); i++){
          const auto& pose = table_poses_odom.poses[i];
          RCLCPP_INFO(this->get_logger(), "Table %zu: (%.2f, %.2f)", i+1, pose.position.x, pose.position.y);
        }
      } catch (tf2::TransformException &ex) {
        RCLCPP_WARN(this->get_logger(), "No transformation found relative to odom: %s", ex.what());
      }
    }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Robot>());
  rclcpp::shutdown();
}
