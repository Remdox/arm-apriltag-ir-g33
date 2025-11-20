#include "rclcpp/rclcpp.hpp"
#include "group_33_ex4_interfaces/srv/burrow_state.hpp"

#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <tf2/exceptions.h>

#include <memory>
#include <stdlib.h>

class Turtlebot : public rclcpp::Node{
  public:
    Turtlebot() : Node("turtlebot"){
      numApplesFound_ = 0;

      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

      /* Lidar topic Management */
      lidarSubscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&Turtlebot::countApples, this, std::placeholders::_1));
      // std::placeholders::_1 is the request you need to pass to countApples, and that will be passed by ROS2
      // 10 QoS Depth -> history queue
    }
  private:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidarSubscription_;
    void countApples(const sensor_msgs::msg::LaserScan::SharedPtr scan){
      numApplesFound_ = 0;
      geometry_msgs::msg::PoseArray current_apples_poses;
      current_apples_poses.header.stamp = this->now();
      current_apples_poses.header.frame_id = scan->header.frame_id;

      auto scannedAnglesDistance = &scan->ranges;

      /* faccio due cicli
       * primo ciclo: trovo massimo e minimo dello scan
       * se il minimo dello scan è minore del minimo di riferimento, aggiorna il minimo di riferimento
       * uguale per il massimo
       * secondo ciclo: prendi sequenze contigue di range di minimo 3 ranges e massimo 10 range (vedi simulazione) che sono vicini al minimo di riferimento e lontane dal massimo di riferimento
       * per trovare sequenze contigue vicine al minimo: registro due range consecutivi come appartenenti alla stessa sequenza se la loro differenza è < di un threshold piccolo di lunghezza.
       * se invece la differenza è > di threshold, conta il numero di range della sequenza corrente e scartala
       * se troppo grande o troppo piccola (>10 o <3)

       * angle_min -> start of scan
       * angle_max -> end of scan = 6,28 rad = 2pi (360 gradi)
       * angle_increment -> angle for which the next range of the scan is measured. So
       *                    the scan goes from angle_min to angle_max with this angle_increment
      */
      double maxScanDistance = 0;
      double minScanDistance = 100;
      for(int i=0; i < (int) scannedAnglesDistance->size(); i++){
          if(scannedAnglesDistance->at(i) > maxScanDistance) maxScanDistance = scannedAnglesDistance->at(i);
          if(scannedAnglesDistance->at(i) < minScanDistance) minScanDistance = scannedAnglesDistance->at(i);
      }
      double maxAppleDistance = minScanDistance + 0.6*(maxScanDistance - minScanDistance);
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "SCAN - Max dist: %f, min dist: %f, Max apple dist: %f", maxScanDistance, minScanDistance, maxAppleDistance);
      double currentSequenceDistance = 0;
      double currentSequenceMaxDifference = 0.15; // max_differences between two consecutive measurements
      double currentSequenceNumRanges = 0;
      double distanceCurrentRangeFromSequence = 0;
      int minObjectSizeInRangeIncrements = 3;
      int maxObjectSizeInRangeIncrements = 10;
      double currentSequenceRangesSum = 0;
      int currentClusterStart = -1;
      for(long unsigned i=0; i < scannedAnglesDistance->size(); i++){
          if(currentSequenceDistance == 0){
            currentSequenceDistance = scannedAnglesDistance->at(i);
            currentSequenceNumRanges = 1;
          }
          else{
            distanceCurrentRangeFromSequence = std::abs(scannedAnglesDistance->at(i) - currentSequenceDistance);
            /* if a high distance difference is found, then there could be an apple */
            if(distanceCurrentRangeFromSequence > currentSequenceMaxDifference){
              if(currentSequenceNumRanges < maxObjectSizeInRangeIncrements &&
                 currentSequenceNumRanges > minObjectSizeInRangeIncrements &&
                 scannedAnglesDistance->at(i) < maxAppleDistance){
                /* Apple found */
                numApplesFound_++;
                /* Computation of the pose of the apple*/
                double appleAvgRanges = currentSequenceRangesSum / currentSequenceNumRanges;
                double appleMiddleNumRanges = currentClusterStart + currentSequenceNumRanges / 2.0;
                double appleMiddleAngle = scan->angle_min + appleMiddleNumRanges * scan->angle_increment;

                geometry_msgs::msg::Pose applePose;
                applePose.position.x = appleAvgRanges * std::cos(appleMiddleAngle);
                applePose.position.y = appleAvgRanges * std::sin(appleMiddleAngle);
                applePose.orientation.w = 1.0;

                current_apples_poses.poses.push_back(applePose);
              }
              currentSequenceDistance = scannedAnglesDistance->at(i);
              currentSequenceNumRanges = 1;
              // pose variables init
              currentSequenceRangesSum = scannedAnglesDistance->at(i);
              currentClusterStart = i;
            }
            else{
              currentSequenceDistance = scannedAnglesDistance->at(i);
              currentSequenceNumRanges++;
              currentSequenceRangesSum += scannedAnglesDistance->at(i);
            }
          }
      }
      if(currentSequenceNumRanges < maxObjectSizeInRangeIncrements &&
        currentSequenceNumRanges > minObjectSizeInRangeIncrements){
          numApplesFound_++;
      }
      RCLCPP_INFO(this->get_logger(), "found %d apples", numApplesFound_);

      /* publishing pose w.r.t base link */
      geometry_msgs::msg::PoseArray apples_poses_base_link;
      apples_poses_base_link.header.stamp = this->now();
      apples_poses_base_link.header.frame_id = "base_link";

      std::string source_frame = current_apples_poses.header.frame_id;
      std::string target_frame = "base_link";

      try {
        geometry_msgs::msg::TransformStamped transform =  tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
        for (const auto& apple_pose_lidar : current_apples_poses.poses) {

              geometry_msgs::msg::Pose apple_pose_base_link;

              tf2::doTransform(apple_pose_lidar, apple_pose_base_link, transform);

              apples_poses_base_link.poses.push_back(apple_pose_base_link);
          }


        applePublisher_->publish(apples_poses_base_link);
        RCLCPP_INFO(this->get_logger(), "Published %lu apples poses relative to base_link", apples_poses_base_link.poses.size());
      } catch (tf2::TransformException &ex) {
        RCLCPP_WARN(this->get_logger(), "No transformation found relative to base_link: %s", ex.what());
      }
    }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Turtlebot>());
  rclcpp::shutdown();
}
