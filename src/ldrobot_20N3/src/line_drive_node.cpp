#include "line_drive/line_drive_node.hpp"
#include <algorithm>
#include <limits>
#include <string>

namespace {

ldlidar_ssl::LDType parse_model(const std::string &s)
{
  // 允许多种写法，方便兼容旧配置
  if (s == "auto" || s == "AUTO" || s == "Auto") {
    return ldlidar_ssl::LDType::LD_NO_TYPE;
  }
  if (s == "ssl20_n3" || s == "20n3" || s == "n3" || s == "SSL_20N3") {
    return ldlidar_ssl::LDType::LD_SSL20_N3;
  }
  if (s == "ssl20_n" || s == "20n" || s == "n" || s == "SSL_20N") {
    return ldlidar_ssl::LDType::LD_SSL20_N;
  }
  // 默认 N3
  return ldlidar_ssl::LDType::LD_SSL20_N3;
}

}  // namespace

LineDriveNode::LineDriveNode(const rclcpp::NodeOptions & options)
    : Node("ssl20N3_drive_node", options),
      lidar_serial_(
        this->get_parameter("line_laser_port_name").as_string(),
        parse_model(this->get_parameter("lidar_model").as_string()))
{
    scan_publish_ = this->create_publisher<sensor_msgs::msg::LaserScan>("li_scan", 10);
    timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50), std::bind(&LineDriveNode::timer_callback, this));
    line_laser_frame_id_ = this->get_parameter("line_laser_frame_id").as_string();
    line_laser_port_name_ = this->get_parameter("line_laser_port_name").as_string();
    line_laser_length_min_ = this->get_parameter("line_laser_length_min").as_double();
    line_laser_length_max_ = this->get_parameter("line_laser_length_max").as_double();
    RCLCPP_INFO(this->get_logger(), "LineDriveNode initialized");
}

void LineDriveNode::timer_callback()
{
    // 直接从类里读取数据，不涉及堵塞
    std::vector<std::tuple<double, double, uint8_t>> angles = lidar_serial_.readData();
    if (angles.empty()) {
        // 没有新帧则不发布，避免 RViz “闪一下空数据”
        return;
    }

    auto scan_msg = sensor_msgs::msg::LaserScan();
    scan_msg.header.stamp = this->now();
    scan_msg.header.frame_id = line_laser_frame_id_;

    // 从 SDK 读取 20N3 的 FOV 与点数，避免硬编码
    const size_t point_count = std::max<size_t>(2, lidar_serial_.totalPoints());
    const double fov = lidar_serial_.fovRadians();
    scan_msg.angle_min = -fov / 2.0;
    scan_msg.angle_max = +fov / 2.0;
    scan_msg.angle_increment =
      (scan_msg.angle_max - scan_msg.angle_min) / static_cast<double>(point_count - 1);

    scan_msg.time_increment = 0.0;
    scan_msg.scan_time = 0.05;
    scan_msg.range_min = line_laser_length_min_;
    scan_msg.range_max = line_laser_length_max_;
    scan_msg.ranges.assign(point_count, std::numeric_limits<float>::quiet_NaN());
    scan_msg.intensities.assign(point_count, 0.0f);
    for(const auto & angle : angles) {
        const int index =
          static_cast<int>((std::get<0>(angle) - scan_msg.angle_min) / scan_msg.angle_increment);
        if (index >= 0 && static_cast<size_t>(index) < point_count) {
            scan_msg.ranges[index] = std::get<1>(angle); // Assuming angle.second is the distance
            scan_msg.intensities[index] = static_cast<float>(std::get<2>(angle)); // Assuming angle.third is the intensity
        }
    }
    scan_publish_->publish(scan_msg);
}
