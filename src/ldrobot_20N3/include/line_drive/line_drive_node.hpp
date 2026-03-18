#ifndef _LINE_DRIVE_LINE_DRIVE_NODE_HPP_
#define _LINE_DRIVE_LINE_DRIVE_NODE_HPP_

#include "line_drive/lidar_serial.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class LineDriveNode : public rclcpp::Node
{
public:
  explicit LineDriveNode(const rclcpp::NodeOptions &options);
  void timer_callback();

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_publish_;
  rclcpp::TimerBase::SharedPtr timer_;
  LidarSerial lidar_serial_;

private:
  std::string line_laser_frame_id_;
  std::string line_laser_port_name_;
  double line_laser_length_min_;
  double line_laser_length_max_;
};

#endif  // _LINE_DRIVE_LINE_DRIVE_NODE_HPP_


