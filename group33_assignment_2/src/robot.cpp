#include "rclcpp/rclcpp.hpp"
#include "group33_assignment_2_interfaces/srv/pose_service.hpp"
#include "group33_assignment_2_interfaces/srv/color_service.hpp"
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>

#include <memory>
#include <chrono>
#include <stdlib.h>
#include <sstream>
#include <cmath>
#include <thread>

#define _USE_MATH_DEFINES

using namespace std::chrono_literals;

class Robot : public rclcpp::Node
{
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
        Robot(const rclcpp::NodeOptions & options) : Node("robot", options)
        {
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

            /* Service of communication with camera */
            cameraService_ = this->create_client<group33_assignment_2_interfaces::srv::PoseService>("goal_detection");
            colorService_ = this->create_client<group33_assignment_2_interfaces::srv::ColorService>("color");
            auto request = std::make_shared<group33_assignment_2_interfaces::srv::PoseService::Request>();
            int requestSuccessCode = -1;
            do{
                requestSuccessCode = this->makeServiceRequest<group33_assignment_2_interfaces::srv::PoseService>(cameraService_, request, cameraResponse_, "camera");

                if (requestSuccessCode != 0) {
                    RCLCPP_ERROR(this->get_logger(), "Error in communicating with camera. Shutting down...");
                    rclcpp::shutdown();
                };

                if (cameraResponse_->provided_poses.poses.empty()) {
                    RCLCPP_INFO(this->get_logger(), "AprilTags not ready yet. Retrying...");
                    rclcpp::sleep_for(500ms);
                }
            }while((cameraResponse_->provided_poses.poses.empty()) && rclcpp::ok());
        }

        void execute_task() {
            // Transforms apriltag poses w.r.t. 'base_link' reference frame
            computePoses();

            RCLCPP_INFO(this->get_logger(), "\n\n@@ Apriltag 1 position received: x=%f, y=%f, z=%f\n\n", apriltag1.position.x, apriltag1.position.y, apriltag1.position.z);
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Apriltag 2 position received: x=%f, y=%f, z=%f\n\n", apriltag2.position.x, apriltag2.position.y, apriltag2.position.z);

            addCollisionObjects();
            auto loop_rate = std::make_shared<rclcpp::Rate>(1.0);

            // Planning group definition
            moveit::planning_interface::MoveGroupInterface move_group(shared_from_this(), "ir_arm");
            moveit::planning_interface::MoveGroupInterface gripper_group(shared_from_this(), "ir_gripper");
            move_group.setMaxVelocityScalingFactor(0.5);
            move_group.setMaxAccelerationScalingFactor(0.5);
            move_group.setPlanningTime(5.0);
            move_group.setPoseReferenceFrame("base_link");

            openGripper(gripper_group, 0.1);

            geometry_msgs::msg::Pose start_pos_apriltag1 = apriltag1;
            geometry_msgs::msg::Pose start_pos_apriltag2 = apriltag2;
            start_pos_apriltag1.orientation.w = 1.0;
            start_pos_apriltag1.orientation.x = 0.0;
            start_pos_apriltag1.orientation.y = 0.0;
            start_pos_apriltag1.orientation.z = 0.0;
            start_pos_apriltag2.orientation.w = 1.0;
            start_pos_apriltag2.orientation.x = 0.0;
            start_pos_apriltag2.orientation.y = 0.0;
            start_pos_apriltag2.orientation.z = 0.0;

            // reach first cube
            move_group.setPlanningTime(15.0);
            geometry_msgs::msg::Pose target_pose;
            target_pose.position = start_pos_apriltag1.position;
            target_pose.position.x += 0.031;
            target_pose.position.y += 0.0075;
            target_pose.position.z += 0.17;
            target_pose.orientation.x = 0.0;
            target_pose.orientation.y = 1.0;
            target_pose.orientation.z = 0.0;
            target_pose.orientation.w = 0.0;

            move_group.setPoseTarget(target_pose);
            move_group.move();
            std::vector<double> joint_values = move_group.getCurrentJointValues();
            joint_values[5] += 1.5708;
            move_group.setJointValueTarget(joint_values);
            move_group.move();

            // Cartesian path defined through waypoints (Pick)
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to PICK position...\n\n");
            geometry_msgs::msg::Pose current_pose = move_group.getCurrentPose().pose;
            geometry_msgs::msg::Pose picking_pose = current_pose;
            picking_pose.position.z = start_pos_apriltag1.position.z + 0.120;
            std::vector<geometry_msgs::msg::Pose> waypoints;
            waypoints.push_back(picking_pose);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();

            // Closure of the gripper
            closeGripper(gripper_group);
            attachCollisionBoxToRobot("cube1", apriltag1);

            // vertical lift
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to LIFT position...\n\n");
            current_pose = move_group.getCurrentPose().pose;
            geometry_msgs::msg::Pose lifting_pose = current_pose;
            lifting_pose.position.z = lifting_pose.position.z + 0.055;
            waypoints.push_back(lifting_pose);
            move_group.setMaxVelocityScalingFactor(0.2);
            move_group.setMaxAccelerationScalingFactor(0.1);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();

            RCLCPP_INFO(this->get_logger(), "\n\n@@@@ SECOND TABLE...\n\n");

            // move to the second table and drop first cube
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to REACH2 position...\n\n");
            target_pose.position = start_pos_apriltag2.position;
            target_pose.position.x += 0.14;
            target_pose.position.y += 0.15;
            target_pose.position.z += 0.200;
            target_pose.orientation.x = 0.0;
            target_pose.orientation.y = 1.0;
            target_pose.orientation.z = 0.0;
            target_pose.orientation.w = 0.0;
            move_group.setPlanningTime(10.0);
            executeCartesianPlannedMovement(move_group, target_pose);
            waypoints.clear();

            // move_group.detachObject("cube1");
            std::vector<std::string> object_ids;
            object_ids.push_back("cube1");
            planning_scene_interface_.removeCollisionObjects(object_ids);
            loop_rate = std::make_shared<rclcpp::Rate>(0.5);
            loop_rate->sleep();

            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to DROP position...\n\n");
            geometry_msgs::msg::Pose descending_pose;
            current_pose = move_group.getCurrentPose().pose;
            descending_pose.position = current_pose.position;
            descending_pose.position.z = start_pos_apriltag2.position.z + 0.105;
            descending_pose.orientation.x = 0.0;
            descending_pose.orientation.y = 1.0;
            descending_pose.orientation.z = 0.0;
            descending_pose.orientation.w = 0.0;
            waypoints.push_back(descending_pose);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();
            loop_rate = std::make_shared<rclcpp::Rate>(1.0);
            loop_rate->sleep();

            move_group.setGoalJointTolerance(0.004);
            openGripper(gripper_group, 0.01);
            move_group.detachObject("cube1");
            object_ids.clear();
            object_ids.push_back("cube1");
            planning_scene_interface_.removeCollisionObjects(object_ids);
            shakeGripper(move_group);
            loop_rate = std::make_shared<rclcpp::Rate>(0.4);
            loop_rate->sleep();

            // vertical lift
            move_group.setMaxVelocityScalingFactor(0.8);
            move_group.setMaxAccelerationScalingFactor(0.8);
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to LIFT position...\n\n");
            current_pose = move_group.getCurrentPose().pose;
            lifting_pose = current_pose;
            lifting_pose.position.z = lifting_pose.position.z + 0.10;
            waypoints.push_back(lifting_pose);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();
            move_group.setMaxVelocityScalingFactor(0.5);
            move_group.setMaxAccelerationScalingFactor(0.5);
            loop_rate = std::make_shared<rclcpp::Rate>(0.5);
            loop_rate->sleep();




            // reach second cube
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to REACH position...\n\n");
            target_pose.position = start_pos_apriltag2.position;
            target_pose.position.x += 0.031;
            target_pose.position.y += 0.004;
            target_pose.position.z += 0.17;
            target_pose.orientation.x = 0.0;
            target_pose.orientation.y = 1.0;
            target_pose.orientation.z = 0.0;
            target_pose.orientation.w = 0.0;
            waypoints.push_back(target_pose);
            move_group.setPlanningTime(10.0);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();

            // pick second cube
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to PICK position...\n\n");
            current_pose = move_group.getCurrentPose().pose;
            picking_pose = current_pose;
            picking_pose.position.z = start_pos_apriltag2.position.z + 0.105;
            waypoints.push_back(picking_pose);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();

            closeGripper(gripper_group);
            attachCollisionBoxToRobot("cube2", apriltag2);
            loop_rate = std::make_shared<rclcpp::Rate>(0.5);
            loop_rate->sleep();

            // vertical lift
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to LIFT position...\n\n");
            move_group.setStartStateToCurrentState();
            current_pose = move_group.getCurrentPose().pose;
            lifting_pose = current_pose;
            lifting_pose.position.z = lifting_pose.position.z + 0.17;
            waypoints.push_back(lifting_pose);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();


            // move to the first table and drop second cube
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to REACH position...\n\n");
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Table 1 position: x=%f, y=%f, z=%f\n\n", start_pos_apriltag1.position.x, start_pos_apriltag1.position.y, start_pos_apriltag1.position.z);
            target_pose.position = start_pos_apriltag1.position;
            target_pose.position.z += 0.14;
            // current_pose = move_group.getCurrentPose().pose;
            // target_pose.orientation = current_pose.orientation;
            target_pose.orientation.x = 0.0;
            target_pose.orientation.y = 1.0;
            target_pose.orientation.z = 0.0;
            target_pose.orientation.w = 0.0;
            waypoints.push_back(target_pose);
            move_group.setPlanningTime(10.0);
            executeCartesianPlannedMovement(move_group, waypoints);
            waypoints.clear();

            // RCLCPP_INFO(this->get_logger(), "\n\n@@ Computing Cartesian Path to DROP position...\n\n");
            // descending_pose.position = start_pos_apriltag1.position;
            // descending_pose.position.z = start_pos_apriltag1.position.z + 0.105;
            // descending_pose.orientation.x = 0.0;
            // loop_rate = std::make_shared<rclcpp::Rate>(1.0);
            // descending_pose.orientation.z = 0.0;
            // descending_pose.orientation.w = 0.0;
            // waypoints.push_back(descending_pose);
            // executeCartesianPlannedMovement(move_group, waypoints);
            // waypoints.clear();

            openGripper(gripper_group, 0.1);
            move_group.detachObject("cube2");
            object_ids.clear();
            object_ids.push_back("cube2");
            planning_scene_interface_.removeCollisionObjects(object_ids);
            loop_rate = std::make_shared<rclcpp::Rate>(0.3);
            loop_rate->sleep();

            // go back to initial pose
            goBackHome(move_group);

            // asking camera service to detect the cubes' color
            detectCubesColor();
        }

    private:
        // camera service
        rclcpp::Client<group33_assignment_2_interfaces::srv::PoseService>::SharedPtr cameraService_;
        rclcpp::Client<group33_assignment_2_interfaces::srv::ColorService>::SharedPtr colorService_;
        std::shared_ptr<group33_assignment_2_interfaces::srv::PoseService::Response> cameraResponse_;
        geometry_msgs::msg::Pose apriltag1;
        geometry_msgs::msg::Pose apriltag2;

        // transforms
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;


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
            }else{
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


        void computePoses(){
            std::string source_frame = cameraResponse_->provided_poses.header.frame_id;
            std::string target_frame = "base_link";

            try {
                geometry_msgs::msg::TransformStamped transform =  tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);

                tf2::doTransform(cameraResponse_->provided_poses.poses[0], apriltag1, transform);
                tf2::doTransform(cameraResponse_->provided_poses.poses[1], apriltag2, transform);
            } catch (tf2::TransformException &ex) {
                RCLCPP_WARN(this->get_logger(), "No transformation found relative to base_link: %s", ex.what());
            }
        }


        void addCollisionObjects(){
            double table_length = 0.913*0.4;
            double table_width  = 0.913*0.4;
            double table_height = (0.04+0.74+0.04) * 0.4;

            std::vector<moveit_msgs::msg::CollisionObject> collision_objects;

            collision_objects.push_back(create_collision_box("table1", apriltag1, table_length, table_width, table_height));
            collision_objects.push_back(create_collision_box("table2", apriltag2, table_length, table_width, table_height));

            // Apply collision objects to planning scene
            RCLCPP_INFO(this->get_logger(), "Planning scene updated...");
            planning_scene_interface_.addCollisionObjects(collision_objects);
        }


        moveit_msgs::msg::CollisionObject create_collision_box(std::string id, geometry_msgs::msg::Pose boxPose, double size_x, double size_y, double size_z, std::string frame_id="base_link"){
            // Collision object definition
                moveit_msgs::msg::CollisionObject collision_object;
                collision_object.header.frame_id = frame_id;
                collision_object.id = id;

                // Shape definition
                shape_msgs::msg::SolidPrimitive primitive;
                primitive.type = primitive.BOX;
                primitive.dimensions.resize(3);
                primitive.dimensions[primitive.BOX_X] = size_x;  // table width
                primitive.dimensions[primitive.BOX_Y] = size_y;  // table length
                primitive.dimensions[primitive.BOX_Z] = size_z;  // table thickness (10 cm)

                // Pose definition
                geometry_msgs::msg::Pose box_pose;
                box_pose.orientation.w = 1.0;
                box_pose.position.x = boxPose.position.x;
                box_pose.position.y = boxPose.position.y;
                if(id.find("table") != std::string::npos){
                    box_pose.position.z = (boxPose.position.z - 0.1) - (size_z / 2);
                } else if(id.find("cube") != std::string::npos){
                    box_pose.position.z = boxPose.position.z - (size_z / 2);
                }

                // Add shape and pose to collision_object and define operation
                collision_object.primitives.push_back(primitive);
                collision_object.primitive_poses.push_back(box_pose);
                collision_object.operation = collision_object.ADD;
                return collision_object;
        }


        void attachCollisionBoxToRobot(std::string object_id, geometry_msgs::msg::Pose box_pose, std::string link_name = "tool0", std::string frame_id = "base_link", std::vector<double> dimensions = {0.050, 0.050, 0.08}){
            moveit_msgs::msg::AttachedCollisionObject box_to_attach;
            box_to_attach.link_name = link_name;
            box_to_attach.object.id = object_id;
            box_to_attach.object.header.frame_id = frame_id;

            shape_msgs::msg::SolidPrimitive primitive;
            primitive.type = primitive.BOX;
            primitive.dimensions.assign(dimensions.begin(), dimensions.end());

            box_to_attach.object.primitives.push_back(primitive);
            box_to_attach.object.primitive_poses.push_back(box_pose);
            box_to_attach.object.operation = box_to_attach.object.ADD;
            box_to_attach.touch_links = {"tool0", "robotiq_85_base_link",
                "robotiq_85_left_finger_link", "robotiq_85_right_finger_link",
                "robotiq_85_left_finger_tip_link", "robotiq_85_right_finger_tip_link",
                "robotiq_85_left_inner_knuckle_link", "robotiq_85_right_inner_knuckle_link",
                "robotiq_85_left_knuckle_link", "robotiq_85_right_knuckle_link",
                "table1", "table2"};

            planning_scene_interface_.applyAttachedCollisionObject(box_to_attach);

            checkObjectAttached(object_id);
        }


        bool executeValidMovement(moveit::planning_interface::MoveGroupInterface& move_group, geometry_msgs::msg::Pose target_pose){
            move_group.setPoseTarget(target_pose);

            RCLCPP_INFO(this->get_logger(), "\n\n@@ Planning movement to APPROACH POSE: x=%2f, y=%2f, z=%2f\n\n", target_pose.position.x, target_pose.position.y, target_pose.position.z);
            moveit::planning_interface::MoveGroupInterface::Plan arm_plan;
            bool success = (move_group.plan(arm_plan) == moveit::core::MoveItErrorCode::SUCCESS);
            if (success) {
                RCLCPP_INFO(this->get_logger(), "\n\n@@ Executing approach movement...\n\n");
                move_group.execute(arm_plan);
                RCLCPP_INFO(this->get_logger(), "$$ Reached pose: (%.2f, %.2f, %.2f)", target_pose.position.x, target_pose.position.y, target_pose.position.z);
                return true;
            } else{
                RCLCPP_ERROR(this->get_logger(), "XX The pose cannot be reached");
                return false;
            }
        }


        bool executeJointMove(moveit::planning_interface::MoveGroupInterface& move_group, int joint_index,
                                double target_value, std::string joint_name){

            auto joint_values = move_group.getCurrentJointValues();
            if (joint_index < 0 || static_cast<size_t>(joint_index) >= joint_values.size()){
                RCLCPP_ERROR(this->get_logger(), "\n\n@@ Index %d out of bounds for joints!\n\n", joint_index);
                return false;
            }
            joint_values[joint_index] = target_value;
            move_group.setJointValueTarget(joint_values);

            RCLCPP_INFO(this->get_logger(), "\n\n@@ Planning Motion for: %s to value %.2f\n\n", joint_name.c_str(), target_value);

            moveit::planning_interface::MoveGroupInterface::Plan jointPlan;
            bool success = (move_group.plan(jointPlan) == moveit::core::MoveItErrorCode::SUCCESS);

            if(success){
                RCLCPP_INFO(this->get_logger(), "\n\n$$ Joint %s motion SUCCESS\n\n", joint_name.c_str());
                move_group.execute(jointPlan);
                return true;
            } else{
                RCLCPP_ERROR(this->get_logger(), "\n\nXX Joint %s motion FAILED \n\n", joint_name.c_str());
                return false;
            }
        }

        bool executeCartesianPlannedMovement(moveit::planning_interface::MoveGroupInterface& move_group, std::vector<geometry_msgs::msg::Pose> waypoints, double cartesian_path_interpolation = 0.01){
            move_group.setStartStateToCurrentState();
            moveit_msgs::msg::RobotTrajectory trajectory;
            const double step = cartesian_path_interpolation; // cartesian path interpolation of 1 cm
            double fraction = move_group.computeCartesianPath(waypoints, step, trajectory);
            move_group.setPlanningTime(10.0);

            if(fraction > 0.9){
                move_group.execute(trajectory);
                RCLCPP_INFO(this->get_logger(), "\n\n@@ Executing Cartesian Path (fraction: %.2f)\n\n", fraction);
                geometry_msgs::msg::Pose current_pose = move_group.getCurrentPose().pose;

                RCLCPP_INFO(this->get_logger(), "$$ Reached pose: (%.2f, %.2f, %.2f)", current_pose.position.x, current_pose.position.y, current_pose.position.z);
                move_group.setPlanningTime(5.0);
                return true;
            }else{
                RCLCPP_WARN(this->get_logger(), "\n\nXX Cartesian Path FAILED (only %.2f%% achieved)\n\n", fraction * 100.0);
                move_group.setPlanningTime(5.0);
                return false;
            }
        }

        // TODO: use this one instead of the one above
        bool executeCartesianPlannedMovement(moveit::planning_interface::MoveGroupInterface& move_group, geometry_msgs::msg::Pose target_pose, double cartesian_path_interpolation = 0.01){
            std::vector<geometry_msgs::msg::Pose> waypoints;
            waypoints.push_back(target_pose);
            return executeCartesianPlannedMovement(move_group, waypoints, cartesian_path_interpolation);
        }


        bool openGripper(moveit::planning_interface::MoveGroupInterface& gripper_group, double degrees=0.0){
            std::vector<double> joint_group_positions = {degrees};
            gripper_group.setJointValueTarget({degrees});
            gripper_group.setGoalJointTolerance(0.01);
            gripper_group.setPlanningTime(1);

            RCLCPP_INFO(this->get_logger(), "\n\n@@ Planning to OPEN the gripper...\n\n");

            auto move_result = gripper_group.move();
            bool success = (move_result == moveit::core::MoveItErrorCode::SUCCESS);

            if (success) {
                RCLCPP_INFO(this->get_logger(), "\n\n$$ Gripper OPENED successfully!\n\n");
            } else {
                RCLCPP_ERROR(this->get_logger(), "\n\nXX Gripper OPENING FAILED! Error code: %d\n\n", move_result.val);
            }
            return success;
        }


        bool closeGripper(moveit::planning_interface::MoveGroupInterface& gripper_group){
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Planning to CLOSE the gripper...\n\n");
            gripper_group.setMaxVelocityScalingFactor(1.0);
            gripper_group.setMaxAccelerationScalingFactor(1.0);
            gripper_group.setPlanningTime(2);
            gripper_group.clearPoseTargets();
            moveit::core::RobotStatePtr current_state = gripper_group.getCurrentState();
            auto joint_names = gripper_group.getJointNames();
            std::vector<double> joint_values;
            current_state->copyJointGroupPositions("ir_gripper", joint_values);

            bool needs_fix = false;
            for (size_t i = 0; i < joint_values.size(); ++i) {
                if (joint_values[i] < 0.0 || joint_values[i] > 0.8) {
                    joint_values[i] = 0.01;
                    needs_fix = true;
                }
            }

            if (needs_fix) {
                current_state->setJointGroupPositions("ir_gripper", joint_values);
                current_state->update();
                gripper_group.setStartState(*current_state);
            } else {
                gripper_group.setStartStateToCurrentState();
            }
            gripper_group.setJointValueTarget({0.2});
            gripper_group.setGoalJointTolerance(0.1);

            moveit::planning_interface::MoveGroupInterface::Plan closure_plan;
            auto move_result = gripper_group.plan(closure_plan);
            if (move_result == moveit::core::MoveItErrorCode::SUCCESS) {
                gripper_group.execute(closure_plan);
                RCLCPP_INFO(this->get_logger(), "\n\n$$ Gripper CLOSED with success!\n\n");
                gripper_group.setMaxVelocityScalingFactor(0.5);
                gripper_group.setMaxAccelerationScalingFactor(0.5);
                gripper_group.setPlanningTime(5);
                return true;
            } else {
                RCLCPP_ERROR(this->get_logger(), "\n\nXX Critic error on the gripper: %d \n\n", move_result.val);
                gripper_group.setMaxVelocityScalingFactor(0.5);
                gripper_group.setMaxAccelerationScalingFactor(0.5);
                gripper_group.setPlanningTime(5);
                return false;
            }
        }


        void shakeGripper(moveit::planning_interface::MoveGroupInterface& move_group) {
            std::vector<double> joint_values = move_group.getCurrentJointValues();
            double original_wrist_3 = joint_values[5];

            move_group.setMaxVelocityScalingFactor(0.9);
            move_group.setMaxAccelerationScalingFactor(0.9);
            move_group.setPlanningTime(0.1);
            for(int i = 0; i < 7; ++i) {
                joint_values[5] = original_wrist_3 + 0.2;
                move_group.setJointValueTarget(joint_values);
                move_group.move();

                joint_values[5] = original_wrist_3 - 0.2;
                move_group.setJointValueTarget(joint_values);
                move_group.move();
            }
            joint_values[5] = original_wrist_3;
            move_group.setJointValueTarget(joint_values);
            move_group.move();

            move_group.setMaxVelocityScalingFactor(0.5);
            move_group.setMaxAccelerationScalingFactor(0.5);
            move_group.setPlanningTime(5);
        }


        void checkObjectAttached(std::string name){
            std::map<std::string, moveit_msgs::msg::AttachedCollisionObject> attached_objects;
            attached_objects = planning_scene_interface_.getAttachedObjects({name});
            if(attached_objects.count(name) > 0)
                RCLCPP_INFO(this->get_logger(), "\n\n@@ Confirming cube is attached to the robot\n\n");
            else RCLCPP_ERROR(this->get_logger(), "\n\n@@ Cube is not attached to the robot!! :'((\n\n");
        }

        bool detectCubesColor(){
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Sending final signal to Camera service...\n\n");
            auto color_request = std::make_shared<group33_assignment_2_interfaces::srv::ColorService::Request>();
            color_request->finished = true;
            std::shared_ptr<group33_assignment_2_interfaces::srv::ColorService::Response> color_res;
            bool requestSuccessCode =-1;
            requestSuccessCode = this->makeServiceRequest<group33_assignment_2_interfaces::srv::ColorService>(colorService_, color_request, color_res, "report");
            if (requestSuccessCode != 0){
                RCLCPP_ERROR(this->get_logger(), "\n\n\nXX Error in communicating with camera. Shutting down...\n\n\n");
                return false;
            };
            return true;
        }

        bool goBackHome(moveit::planning_interface::MoveGroupInterface& move_group){
            move_group.clearPoseTargets();
            move_group.setNamedTarget("home");
            RCLCPP_INFO(this->get_logger(), "\n\n@@ Going back to HOME position...\n\n");
            moveit::planning_interface::MoveGroupInterface::Plan my_plan;
            bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

            if(success){
                RCLCPP_INFO(this->get_logger(), "\n\n@@ HOME position reached!\n\n");
                move_group.execute(my_plan);
            }
            return success;
        }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  
  auto node = std::make_shared<Robot>(node_options);

  std::thread([&node]() { rclcpp::spin(node); }).detach(); 
  std::this_thread::sleep_for(std::chrono::seconds(2));

  node->execute_task();
  rclcpp::shutdown();
}
