#include "rclcpp/rclcpp.hpp"
#include "group33_assignment_1_interfaces/srv/pose_service.hpp"

#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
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
      cameraService_ = this->create_client<group33_assignment_1_interfaces::srv::PoseService>("goal_detection");
      auto result = this->makeServiceRequest();
      if(result != 0) ; // TODO: node shutdown?
      this->computeGoal();
      //this->setGoal(...);

      /* Navigation  */

        // initialpose topic / localization

        // navigate_to_pose action

      /* Tables detection */
      // while navigating, check for obstacles such as tables
      // or, alternatively, check for tabels after reaching destination

      tablesPublisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/tables", 10);

    }
  private:

    rclcpp::Client<group33_assignment_1_interfaces::srv::PoseService>::SharedPtr cameraService_;
    std::shared_ptr<group33_assignment_1_interfaces::srv::PoseService::Response> cameraResponse_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidarSubscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr tablesPublisher_;
    geometry_msgs::msg::PoseArray tablesPose_;


    int makeServiceRequest(){
      auto request = std::make_shared<group33_assignment_1_interfaces::srv::PoseService::Request>();
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Request sent to camera.");
      while(!cameraService_->wait_for_service(1s)){
        if(!rclcpp::ok()){
          RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for service. Exiting.");
          return 1;
        }
        RCLCPP_INFO(rclcpp::get_logger("rclpp"), "Service not available, waiting again...");
      }

      auto future = cameraService_-> async_send_request(request);
      if(rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) == rclcpp::FutureReturnCode::SUCCESS){
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Received response");
      }
      else{
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call camera service");
        cameraService_->remove_pending_request(future);
        return 2;
      }
      cameraResponse_ = future.get();
      return 0;
    }

    void computeGoal(){

    }

    void setGoal(geometry_msgs::msg::Pose goalPose){

    }

    void findTables(const sensor_msgs::msg::LaserScan::SharedPtr scan){

    }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Robot>());
  rclcpp::shutdown();
}
