#ifndef _LINE_DRIVE_LIDAR_SERIAL_HPP_
#define _LINE_DRIVE_LIDAR_SERIAL_HPP_

#include "rtrnet.h"

class LidarSerial
{
public:
  LidarSerial(const std::string &laser_port_name, ldlidar_ssl::LDType type);
  ~LidarSerial()
  {
    if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_STOP)) {
      std::cout << "[ldrobot] send to PACK_STOP_DISTANCE_TRANS cmd fail" << std::endl;
    } else {
      std::cout << "[ldrobot] send to PACK_STOP_DISTANCE_TRANS cmd success" << std::endl;
    }
    cmd_port->Close();
    sleep(1);
    delete lidar_comm;
    sleep(1);
    lidar_comm = nullptr;
    sleep(1);
    delete cmd_port;
    sleep(1);
    cmd_port = nullptr;
  }

  void getParams();
  void modelSet();

  // 返回（角度rad，距离m，强度）
  std::vector<std::tuple<double, double, uint8_t>> readData();

  // 供 ROS 层动态构造 LaserScan 元信息
  size_t totalPoints() const { return static_cast<size_t>(lidar_comm->GetTotalPointNumberVal()); }
  double fovRadians() const { return lidar_comm->GetFovAngleVal() * (3.1415926 / 180.0); }

private:
  ldlidar_ssl::LDType type;
  ldlidar_ssl::RTRNet *lidar_comm;
  ldlidar_ssl::CmdInterfaceLinux *cmd_port;
  std::string line_lidar_port_name_;
};

#endif  // _LINE_DRIVE_LIDAR_SERIAL_HPP_


