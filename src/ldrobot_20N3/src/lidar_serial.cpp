#include"line_drive/lidar_serial.hpp"

constexpr double Trans2Pi = 3.1415926/180.0; // Convert degrees to radians

namespace {

ldlidar_ssl::LDType map_ssl_type_to_ldtype(uint16_t ssl_type)
{
  using ldlidar_ssl::LDType;
  using ldlidar_ssl::SSLTypeDef;

  switch (ssl_type) {
    case SSLTypeDef::SSL_20N3:
      return LDType::LD_SSL20_N3;
    case SSLTypeDef::SSL_20N:
      return LDType::LD_SSL20_N;
    case SSLTypeDef::SSL_20N2:
      return LDType::LD_SSL20_N2;
    default:
      return LDType::LD_SSL20_N3;
  }
}

}  // namespace

LidarSerial::LidarSerial(const std::string& laser_port_name, ldlidar_ssl::LDType type_in)
    : type(type_in),
      lidar_comm(new ldlidar_ssl::RTRNet()),
      cmd_port(new ldlidar_ssl::CmdInterfaceLinux()),
	  line_lidar_port_name_(laser_port_name)
{
	std::cout << "[ldrobot] SDK Pack Version is " << lidar_comm->GetSdkPackVersionNumber() << std::endl;
	
    std::string port_name = line_lidar_port_name_;
    if(!cmd_port->Open(port_name, ldlidar_ssl::STDBaudRateType::BAUD_921600)) {
		std::cout << "[ldrobot] open " << port_name << " device is fail" << std::endl;
		exit(EXIT_FAILURE);
	} else {
		std::cout << "[ldrobot] open " << port_name << " device is success" << std::endl;
	}

	// 5. 设置串口设备读数据处理回调
	cmd_port->SetReadCallback(std::bind(&ldlidar_ssl::RTRNet::CommReadCallback, lidar_comm, std::placeholders::_1, std::placeholders::_2));
	sleep(1);

  // 自动读取设备型号：发 PACK_VERSION，解析 LidarInfo.ssl_type
  if (type == ldlidar_ssl::LDType::LD_NO_TYPE) {
    std::cout << "[ldrobot] lidar_model=auto, detecting by PACK_VERSION..." << std::endl;
    lidar_comm->ResetVERSIONReady();
    // PACK_VERSION 需要指定设备地址（默认 0x01）
    (void)lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_VERSION);

    // 等待版本包，最多 2 秒
    const int timeout_ms = 2000;
    int waited = 0;
    while (!lidar_comm->IsVERSIONReady() && waited < timeout_ms) {
      usleep(10 * 1000);
      waited += 10;
    }

    if (lidar_comm->IsVERSIONReady()) {
      ldlidar_ssl::LidarInfo info;
      lidar_comm->GetLidarInfo(&info, LIDAR_DEVICE_01);
      type = map_ssl_type_to_ldtype(info.ssl_type);
      std::cout << "[ldrobot] detected ssl_type=0x" << std::hex << info.ssl_type << std::dec
                << " type_name=" << info.type_name
                << " fw=" << info.firmware_version << std::endl;
    } else {
      std::cout << "[ldrobot] PACK_VERSION timeout, fallback to SSL-20N3" << std::endl;
      type = ldlidar_ssl::LDType::LD_SSL20_N3;
    }
  }

  if (!lidar_comm->SetProductType(type)) {
    std::cout << "[ldrobot] set product type is fail" << std::endl;
    exit(EXIT_FAILURE);
  }

	getParams();
    modelSet();
};

void LidarSerial::getParams()
{
    int error = 0;
	std::cout << lidar_comm->IsParametersReady() << std::endl;
	
	while (!lidar_comm->IsParametersReady()) {
		if (!lidar_comm->SendCmd(cmd_port, 0, ldlidar_ssl::PACK_CONFIG_ADDRESS)) {
			std::cout << "[ldrobot] send to PACK_CONFIG_ADDRESS cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		}
		sleep(1);
		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_COE)) {
			std::cout << "[ldrobot] send to PACK_GET_COE cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		}
		sleep(1);
		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_VIDEO_SIZE)) {
			std::cout << "[ldrobot] send to PACK_VIDEO_SIZE cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		}
		sleep(1);

	//插值距离模式输出
		uint8_t send_parbuf = 0;
		send_parbuf = 0;			//1：开启插值模式，0：关闭插值模式
		if (!lidar_comm->sendbytes(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_COE_INTERPOLATION, &send_parbuf, 1, 0)) {
			std::cout << "[ldrobot] send to PACK_COE_INTERPOLATION cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		} else {
			std::cout << "[ldrobot] send to PACK_COE_INTERPOLATION cmd success" << std::endl;
		}
		lidar_comm->SetDistanceModule(send_parbuf);
		sleep(1);

		if (lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N) {
			uint8_t send_parbuf[256] = {0};
			uint32_t GroundDistance = 180;
			strcpy((char *)send_parbuf, "ground distance");
			memcpy(&send_parbuf[PACK_STRING_LEN], (uint8_t *)&GroundDistance, 4);
			if (!lidar_comm->sendWords(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_SET_GROUND_DISTANCE, (uint32_t *)send_parbuf, 4 + PACK_STRING_LEN, 0)) {
				std::cout << "[ldrobot] send to PACK_SET_GROUND_DISTANCE cmd fail" << std::endl;
				exit(EXIT_FAILURE);
			}
		}
		error++;
		if (error > 2) { /* Exit if the number of errors is more than 2*/
			std::cout << "[ldrobot] Error: get ssl20 lidar parameters fail" << std::endl;
			exit(EXIT_FAILURE);
		}
	}
	std::cout << "111" << std::endl;
	lidar_comm->ResetParametersReady();
	std::cout << "[ldrobot] get ssl20 lidar parameters success" << std::endl;
}

void LidarSerial::modelSet()
{
    if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_DISTANCE)) {
		std::cout << "[ldrobot] send to PACK_GET_DISTANCE cmd fail" << std::endl;
	} else {
		std::cout << "[ldrobot] send to PACK_GET_DISTANCE cmd success" << std::endl;
	}
}

std::vector<std::tuple<double, double, uint8_t>> LidarSerial::readData()
{
	std::vector<std::tuple<double, double, uint8_t>> points;
    if (lidar_comm->IsFrameReady()) { // 8. 判断激光扫描数据是否就绪
			lidar_comm->ResetFrameReady();// 清除就绪标志
			// 9. 获取激光扫描数据
			ldlidar_ssl::Points2D laserscan = lidar_comm->GetLaserScanData(); 
			for (auto point : laserscan) {
				double angle;
				if(point.angle >= 180.0)
				{
					angle = (point.angle - 360)*Trans2Pi; // Convert to range [-π, π]
				}
				else {angle = point.angle*Trans2Pi;}
				points.emplace_back(angle, point.distance / 1000.0, point.intensity);
			}
	}
	return points; // Return the points with angle, distance, and intensity
}
