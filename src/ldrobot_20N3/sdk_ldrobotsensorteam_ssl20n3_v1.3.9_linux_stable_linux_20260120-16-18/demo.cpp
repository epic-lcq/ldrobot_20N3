/**
 * @file main.cpp
 * @author LDRobot (support@ldrobot.com)
 * @brief  main process App
 *         This code is only applicable to LDROBOT LiDAR 
 * products sold by Shenzhen LDROBOT Co., LTD
 * @version 0.1
 * @date 2022-05-27
 *
 * @copyright Copyright (c) 2021  SHENZHEN LDROBOT CO., LTD. All rights
 * reserved. Licensed under the MIT License (the "License"); you may not use
 * this file except in compliance with the License. You may obtain a copy of the
 * License in the file LICENSE Unless required by applicable law or agreed to in
 * writing, software distributed under the License is distributed on an "AS IS"
 * BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
 * implied. See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "rtrnet.h"

#define get_VIDEO 	1  						//获取图片数据
#define SET_GROUND_DISTANCE_PARA 		1  	//写入地面距离参数（整机标定写入一次）
#define SET_GET_CUSTOMER_PARA 1 	//写入  读取用户88字节参数
#define isTrigMode 0
#define OTA_SWITCH				0			//OTA升级
#define OTA_FILE_PATH	"/mnt/d/my2024/workspace/SSL-20N3-SCO30IoT/SDK_20N3/sdk_ssl_n3/sdk_ssl/linux_app/SSL-20N3_FV200_SSL-20N3V13_APP_T02_251119.ifw"

#include <iostream>
#include <fstream>
#include <vector>


#include <fstream>
#include <vector>
#include <string>
#include <cerrno>
#include <cstring>
#include <cstdio>
#include <iomanip>
void saveGaryscaleCSV(const std::string& filename, const std::vector<std::vector<uint8_t>>& data);


// BMP文件头结构体
#pragma pack(push, 1)
struct BMPFileHeader {
    uint16_t fileType{0x4D42}; // 文件类型，必须是BM
    uint32_t fileSize{0};      // 文件大小
    uint16_t reserved1{0};     // 保留字段
    uint16_t reserved2{0};     // 保留字段
    uint32_t offsetData{0};    // 数据偏移量
};

struct BMPInfoHeader {
    uint32_t size{0x28};			 // 信息头大小
    int32_t width{0};          // 图像宽度
    int32_t height{0};         // 图像高度
    uint16_t planes{1};        // 颜色平面数
    uint16_t bitCount{8};      // 每像素位数（灰度图）
    uint32_t compression{0};   // 压缩方式
    uint32_t imageSize{0};     // 图像大小
    int32_t xPixelsPerMeter{0};// 水平分辨率
    int32_t yPixelsPerMeter{0};// 垂直分辨率
    uint32_t colorsUsed{256};    // 使用的颜色数
    uint32_t colorsImportant{0};// 重要颜色数
};
#pragma pack(pop)

void saveGaryscaleBMP(const std::string& filename, const std::vector<std::vector<uint8_t>>& data) {
    int width = data[0].size();
    int height = data.size();

    BMPFileHeader fileHeader;
    BMPInfoHeader infoHeader;

    fileHeader.fileSize = sizeof(BMPFileHeader) + sizeof(BMPInfoHeader) + 1024 + width * height;
    fileHeader.offsetData = sizeof(BMPFileHeader) + sizeof(BMPInfoHeader) + 1024;

    infoHeader.width = width;
    infoHeader.height = height;
    infoHeader.imageSize = width * height;

    std::ofstream ofs(filename, std::ios::binary);
    if (!ofs) {
        std::cerr << "无法打开文件: " << filename << std::endl;
        return;
    }

    ofs.write(reinterpret_cast<const char*>(&fileHeader), sizeof(fileHeader));
    ofs.write(reinterpret_cast<const char*>(&infoHeader), sizeof(infoHeader));

    // 写入调色板（灰度图需要256个条目的调色板）
    std::vector<uint8_t> palette(256 * 4, 0);
    for (int i = 0; i < 256; ++i) {
        palette[i * 4 + 0] = i; // Blue
        palette[i * 4 + 1] = i; // Green
        palette[i * 4 + 2] = i; // Red
        palette[i * 4 + 3] = 0; // Reserved
    }
    ofs.write(reinterpret_cast<const char*>(palette.data()), palette.size());

    // 写入图像数据
    for (int y = 1; y <= height; y++) {
        ofs.write(reinterpret_cast<const char*>(data[height - y].data()), width);
		}

    ofs.close();
}





int main(int argc, char **argv) {

	if (argc != 3) {
		std::cout << "please input:" << std::endl;
		std::cout << "./ldlidar_ssl <product_type> <port_name>" << std::endl;
		std::cout << "example: " << std::endl;
		std::cout << "./ldlidar_ssl SSL20L /dev/ttyUSB0" << std::endl;
		std::cout << "./ldlidar_ssl SSL20N /dev/ttyUSB0" << std::endl;
		std::cout << "./ldlidar_ssl SSL20P /dev/ttyUSB0" << std::endl;
		std::cout << "./ldlidar_ssl LD07N  /dev/ttyUSB0" << std::endl;
		std::cout << "./ldlidar_ssl SSL20L2 /dev/ttyUSB0" << std::endl;
		std::cout << "./ldlidar_ssl SSL20N2 /dev/ttyUSB0" << std::endl;
		std::cout << "./ldlidar_ssl SSL20N3 /dev/ttyUSB0" << std::endl;
		exit(EXIT_FAILURE);
	}
	
	// 1. 激光雷达数据处理类实例化
	ldlidar_ssl::RTRNet* lidar_comm = new ldlidar_ssl::RTRNet();
	// 2. 串口应用类实例化
	ldlidar_ssl::CmdInterfaceLinux* cmd_port = new ldlidar_ssl::CmdInterfaceLinux();

	std::cout << "[ldrobot] SDK Pack Version is " << lidar_comm->GetSdkPackVersionNumber() << std::endl;

	ldlidar_ssl::LDType type;
	std::string product_type(argv[1]);
	std::string port_name(argv[2]);
	ldlidar_ssl::LidarInfo lidarInfo;

	if ("SSL20L" == product_type) {
		type = ldlidar_ssl::LDType::LD_SSL20_L;
	}else if ("SSL20N" == product_type) {
		type = ldlidar_ssl::LDType::LD_SSL20_N;
	}else if ("SSL20P" == product_type) {
		type = ldlidar_ssl::LDType::LD_SSL20_P;
	}else if ("LD07N" == product_type) {
		type = ldlidar_ssl::LDType::LD_07N;
	}else if ("SSL20L2" == product_type) {
		type = ldlidar_ssl::LDType::LD_SSL20_L2;
	}else if ("SSL20N2" == product_type) {
		type = ldlidar_ssl::LDType::LD_SSL20_N2;
	}else if ("SSL20N3" == product_type) {
		type = ldlidar_ssl::LDType::LD_SSL20_N3;
	}else {
		type = ldlidar_ssl::LDType::LD_NO_TYPE;
	}
	// 3. 设置产品型号
	if (!lidar_comm->SetProductType(type)) {
		std::cout << "[ldrobot] set product type is fail" << std::endl;
		exit(EXIT_FAILURE);
	}
	// 4. 打开激光雷达对应的串口设备
	if(!cmd_port->Open(port_name, ldlidar_ssl::STDBaudRateType::BAUD_921600)) {
		std::cout << "[ldrobot] open " << port_name << " device is fail" << std::endl;
		exit(EXIT_FAILURE);
	} else {
		std::cout << "[ldrobot] open " << port_name << " device is success" << std::endl;
	}
	// 5. 设置串口设备读数据处理回调
	cmd_port->SetReadCallback(std::bind(&ldlidar_ssl::RTRNet::CommReadCallback, lidar_comm, std::placeholders::_1, std::placeholders::_2));
	// if (!lidar_comm->SendCmd(cmd_port, 0, ldlidar_ssl::PACK_RESET_SYSTEM)) {
	// 		std::cout << "[ldrobot] send to PACK_CONFIG_ADDRESS cmd fail" << std::endl;
	// 		exit(EXIT_FAILURE);
	// }

	// 6. 发送命令并获取激光雷达参数
	int error = 0;
	while (!lidar_comm->IsParametersReady()) {
		if (!lidar_comm->SendCmd(cmd_port, 0, ldlidar_ssl::PACK_CONFIG_ADDRESS)) {
			std::cout << "[ldrobot] send to PACK_CONFIG_ADDRESS cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		}
		if (lidar_comm->WaitData(THIS_DEVICE_ADDREESS, 1000, ldlidar_ssl::PACK_CONFIG_ADDRESS)) {
			std::cout << "[ldrobot]  config address succeed" << std::endl;
		} else {
			std::cout << "[ldrobot]  config address faild" << std::endl;
			exit(EXIT_FAILURE);
		}
		
		

		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_VERSION)) {
			std::cout << "[ldrobot] [DEVICE_01] send to PACK_VERSION cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		} 

		if (lidar_comm->WaitData(THIS_DEVICE_ADDREESS, 1000, ldlidar_ssl::PACK_VERSION)) {
			std::cout << "[ldrobot]  recieve version data" << std::endl;
		} else {
			std::cout << "[ldrobot]  no recieve version data" << std::endl;
			exit(EXIT_FAILURE);
		}



		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_COE)) {
			std::cout << "[ldrobot] send to PACK_GET_COE cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		}
		if (lidar_comm->WaitData(THIS_DEVICE_ADDREESS, 1000, ldlidar_ssl::PACK_GET_COE)) {
			std::cout << "[ldrobot]  recieve coe data" << std::endl;
		} else {
			std::cout << "[ldrobot]  no recieve coe data" << std::endl;
			exit(EXIT_FAILURE);
		}



		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_VIDEO_SIZE)) {
			std::cout << "[ldrobot] send to PACK_VIDEO_SIZE cmd fail" << std::endl;
			exit(EXIT_FAILURE);
		}
		if (lidar_comm->WaitData(THIS_DEVICE_ADDREESS, 1000, ldlidar_ssl::PACK_VIDEO_SIZE)) {
			std::cout << "[ldrobot]  recieve video size data" << std::endl;
		} else {
			std::cout << "[ldrobot]  no recieve video size data" << std::endl;
			exit(EXIT_FAILURE);
		}

		
	lidar_comm->GetLidarInfo(&lidarInfo, THIS_DEVICE_ADDREESS) ;
	if(OTA_SWITCH) {
		if(lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N2)
		{
			if(lidarInfo.firmware_version[1] != '1')
			{
				std::cout << "[ldrobot]Update firmware start. Please waiting..." << std::endl;
				if(lidar_comm->FirmwareUpdate(cmd_port, THIS_DEVICE_ADDREESS, OTA_FILE_PATH)) {
					std::cout << "[ldrobot]Update firmware success" << std::endl;
				}
				else {
					std::cout << "[ldrobot] Error: Update firmware fail" << std::endl;
				}
				usleep(500*1000);		//等待重新启动
			}
			else
			{
				std::cout << "[ldrobot] Old firmware not  support update!" << std::endl;
			}
		}else
		{
			std::cout << "[ldrobot]Update firmware start. Please waiting..." << std::endl;
			if(lidar_comm->FirmwareUpdate(cmd_port, THIS_DEVICE_ADDREESS, OTA_FILE_PATH)) {
				std::cout << "[ldrobot]Update firmware success" << std::endl;
			}
			else {
				std::cout << "[ldrobot] Error: Update firmware fail" << std::endl;
			}
			usleep(500*1000);		//等待重新启动
		}

	}

	//插值距离模式输出
	if (lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N )
	{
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
	}

	#if SET_GROUND_DISTANCE_PARA
		//设置打地距离
		if (lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N 
					|| lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N2)
	    {
			uint8_t send_parbuf[256] = {0};
			uint32_t GroundDistance = 220;
			strcpy((char *)send_parbuf, "ground distance");
			memcpy(&send_parbuf[PACK_STRING_LEN], (uint8_t *)&GroundDistance, 4);
			if (!lidar_comm->sendWords(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_SET_GROUND_DISTANCE, (uint32_t *)send_parbuf, 4 + PACK_STRING_LEN, 0)) {
				std::cout << "[ldrobot] send to PACK_SET_GROUND_DISTANCE cmd fail" << std::endl;
				exit(EXIT_FAILURE);
			}
		}
		else if (lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N3)
	    {
			uint8_t send_parbuf[256] = {0};
			uint32_t GroundDistance = 250;
			strcpy((char *)send_parbuf, "ground distance");
			memcpy(&send_parbuf[PACK_STRING_LEN], (uint8_t *)&GroundDistance, 4);
			if (!lidar_comm->sendWords(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_SET_GROUND_DISTANCE, (uint32_t *)send_parbuf, 4 + PACK_STRING_LEN, 0)) {
				std::cout << "[ldrobot] send to PACK_SET_GROUND_DISTANCE cmd fail" << std::endl;
				exit(EXIT_FAILURE);
			}
			strcpy((char *)send_parbuf, "grounddistanceL");
			memcpy(&send_parbuf[PACK_STRING_LEN], (uint8_t *)&GroundDistance, 4);
			if (!lidar_comm->sendWords(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_SET_GROUND_DISTANCE, (uint32_t *)send_parbuf, 4 + PACK_STRING_LEN, 0)) {
				std::cout << "[ldrobot] send to PACK_SET_GROUND_DISTANCE cmd fail" << std::endl;
				exit(EXIT_FAILURE);
			}
			strcpy((char *)send_parbuf, "grounddistanceR");
			memcpy(&send_parbuf[PACK_STRING_LEN], (uint8_t *)&GroundDistance, 4);
			if (!lidar_comm->sendWords(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_SET_GROUND_DISTANCE, (uint32_t *)send_parbuf, 4 + PACK_STRING_LEN, 0)) {
				std::cout << "[ldrobot] send to PACK_SET_GROUND_DISTANCE cmd fail" << std::endl;
				exit(EXIT_FAILURE);
			}
			
		}
	#endif
		
	// 请求并获取打地距离（左 中 右）
		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_GROUND_DISTANCE)) {
			std::cout << "[ldrobot] send PACK_GET_GROUND_DISTANCE fail" << std::endl;
		} else {
			const uint32_t wait_ms = 2000;
			if (lidar_comm->WaitForPackage(ldlidar_ssl::PACK_GET_GROUND_DISTANCE, wait_ms)) {
				auto ground_distances = lidar_comm->GetGroundDistances();
				if (ground_distances.size() >= 3) {
					std::cout << "[ldrobot] ground distances L,C,R: " << ground_distances[0] << ", " << ground_distances[1] << ", " << ground_distances[2] << std::endl;
				} else {
					std::cout << "[ldrobot] ground distances returned but size unexpected: " << ground_distances.size() << std::endl;
				}
			} else {
				std::cout << "[ldrobot] Warning: no PACK_GET_GROUND_DISTANCE response within " << wait_ms << " ms" << std::endl;
			}
		}


		error++;
		if (error > 2) { /* Exit if the number of errors is more than 2*/
			std::cout << "[ldrobot] Error: get ssl20 lidar parameters fail" << std::endl;
			exit(EXIT_FAILURE);
		}
	}
	lidar_comm->ResetParametersReady();
	std::cout << "[ldrobot] get ssl20 lidar parameters success" << std::endl;

	// 获取并打印激光雷达固件版本等信息
	if (lidar_comm->IsVERSIONReady()) {
		lidar_comm->GetLidarInfo(&lidarInfo, THIS_DEVICE_ADDREESS);
		 std::cout << "[ldrobot] current_firmware_version: " <<lidarInfo.firmware_version
		 					 << " ssl_type: " << lidarInfo.ssl_type 
							 << " SN: " << lidarInfo.sn 	
							 << " PITCH: " << lidarInfo.pitch 
							 << " ROLL: " << lidarInfo.roll << std::endl;
		lidar_comm->ResetVERSIONReady();	
	}

	

		// 7. 获取图像数据
	const int VIDEO_READY_DELAY_MS = 200;    // 基础等待时间（原200ms）
	std::cout << "[ldrobot] Waiting for video mode ready (" << VIDEO_READY_DELAY_MS << "ms)..." << std::endl;
	usleep(VIDEO_READY_DELAY_MS * 1000);  // 先等待基础时间

	// 获取图像分辨率（高度+宽度），并校验有效性
	int img_height = lidar_comm->GetVideoHeight(THIS_DEVICE_ADDREESS);
	int img_width = lidar_comm->GetVideowidth(THIS_DEVICE_ADDREESS);

	// 完整初始化图像缓存（高度+宽度均初始化）
	std::vector<std::vector<uint8_t>> tmp_pic;
	try {
			tmp_pic.resize(img_height);  // 初始化外层向量（行数=图像高度）
			for (int i = 0; i < img_height; ++i) {
					tmp_pic[i].resize(img_width, 0);  // 初始化内层向量（每行长度=图像宽度，默认值0）
			}
	} catch (const std::bad_alloc& e) {  // 捕获内存分配失败（如分辨率过大导致内存不足）
			std::cerr << "[ldrobot] Fail to initialize image buffer: " << e.what() 
								<< " (resolution " << img_width << "×" << img_height << " may be too large)" << std::endl;
			exit(EXIT_FAILURE);
	}

#if get_VIDEO //获取保存图像数据
	//进入视频模式
	if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_REAL_VIDEO)) {
		std::cout << "[ldrobot] send to PACK_GET_REAL_VIDEO cmd fail" << std::endl;
		exit(EXIT_FAILURE);
	}
	
	usleep(2000 * 1000);//延时2秒采集,sensor重新配置启动时间 + 曝光延迟2帧生效
	//设置缓存,开始缓存图像
	if(!lidar_comm->GetPictureStart(THIS_DEVICE_ADDREESS, tmp_pic))
	{
		std::cout << "[ldrobot] get picture start fail" << std::endl;
		exit(EXIT_FAILURE);
	}

	//获取图像进度,等待图像缓存完成,状态查询反馈0-100缓存进度
  do
  {
    usleep(200 * 1000);
    std::cout << lidar_comm->GetPictureStatus(THIS_DEVICE_ADDREESS) << "%" << std::endl;
  }while(lidar_comm->GetPictureStatus(THIS_DEVICE_ADDREESS) != 100);

	//清除缓存,如果需要重新获取一张图像,必须清除后重新设置
	if(!lidar_comm->GetPictureEnd(THIS_DEVICE_ADDREESS))
	{
		std::cout << "[ldrobot] get picture end fail" << std::endl;
		exit(EXIT_FAILURE);
	}

	//停止输出图像数据
	if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_STOP)) {
		std::cout << "[ldrobot] send to PACK_STOP cmd fail" << std::endl;
		exit(EXIT_FAILURE);
	}

	//保存灰度图
	saveGaryscaleBMP("output_picture.bmp", tmp_pic);

	//保存CSV
	saveGaryscaleCSV("output_data.csv",tmp_pic);

#endif

//写入&读取用户参数
#if SET_GET_CUSTOMER_PARA
	//设置用户参数88字节
	if (lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N2
				|| lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N3)
	    {
			uint8_t send_parbuf[CUSTOMER_PARA_LEN] = {0};
			for(uint8_t i = 0;i < CUSTOMER_PARA_LEN; i++)
			{
				send_parbuf[i] = i+3;
			}
			if (!lidar_comm->sendWords(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_SET_CUSTOMER_DATA, (uint32_t *)send_parbuf, 88, 0)) {
				std::cout << "[ldrobot] set user para cmd fail" << std::endl;
				exit(EXIT_FAILURE);
			}
		}
	sleep(1);

	// 发送获取用户参数命令并等待设备返回（轮询，最多 2 秒）
	if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_CUSTOMER_DATA)) {
		std::cout << "[ldrobot] get user para cmd fail" << std::endl;
		exit(EXIT_FAILURE);
	} else {
		std::cout << "[ldrobot] PACK_GET_CUSTOMER_DATA sent successfully" << std::endl;
		// 使用 RTRNet::WaitForCustomerPara 等待驱动确认已收到数据
		const uint32_t wait_ms = 2000;
		if (lidar_comm->WaitForCustomerPara(wait_ms)) {
			std::vector<uint8_t> recv = lidar_comm->GetCustomerPara();
			std::ostringstream ossr;
			ossr << std::hex << std::setfill('0');
			for (size_t i = 0; i < recv.size(); ++i) {
				ossr << std::setw(2) << (int)recv[i];
				if (i + 1 < recv.size()) ossr << ",";
			}
			std::cout << "[ldrobot] recv customer_para size=" << recv.size()
				  << " values(hex): " << ossr.str() << std::dec << std::endl;
		} else {
			std::cout << "[ldrobot] Warning: no customer_para response within " << wait_ms << " ms" << std::endl;
		}
	}
	
		

#endif

	

	sleep(1);

	// 7. 发送启动激光雷达扫描命令
#if (!isTrigMode)
	// 7.1 连续测量模式
	if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_DISTANCE)) {
		std::cout << "[ldrobot] send to PACK_GET_DISTANCE cmd fail" << std::endl;
	} else {
		std::cout << "[ldrobot] send to PACK_GET_DISTANCE cmd success" << std::endl;
	}
#else 
	if (lidar_comm->GetProductType() == ldlidar_ssl::LDType::LD_SSL20_N) {
		// 7.2 硬件触发测量模式
		if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_GET_DISTANCE_TRIG_MODE)) {
			std::cout << "[ldrobot] send to PACK_GET_DISTANCE_TRIG_MODE cmd fail" << std::endl;
		} else {
			std::cout << "[ldrobot] send to PACK_GET_DISTANCE_TRIG_MODE cmd success" << std::endl;
		}
	}
#endif

	auto last_time = std::chrono::steady_clock::now();
	while (1) {
		if (lidar_comm->IsFrameReady()) { // 8. 判断激光扫描数据是否就绪
			lidar_comm->ResetFrameReady();// 清除就绪标志
			last_time = std::chrono::steady_clock::now();
			// 9. 获取激光扫描数据
			ldlidar_ssl::Points2D laserscan = lidar_comm->GetLaserScanData(); 
			// 计算并格式化当前帧时间字符串，循环内复用以减少重复开销
			char frame_time_str[64] = {0};
			{
				auto now_sys = std::chrono::system_clock::now();
				auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now_sys.time_since_epoch()) % 1000;
				std::time_t t = std::chrono::system_clock::to_time_t(now_sys);
				std::tm local_tm = *std::localtime(&t);
				if (std::strftime(frame_time_str, sizeof(frame_time_str), "%Y-%m-%d %H:%M:%S", &local_tm)) {
					char msbuf[8] = {0};
					std::snprintf(msbuf, sizeof(msbuf), ".%03lld", static_cast<long long>(ms.count()));
					std::strncat(frame_time_str, msbuf, sizeof(frame_time_str) - std::strlen(frame_time_str) - 1);
				} else {
					std::snprintf(frame_time_str, sizeof(frame_time_str), "(time_fmt_err)");
				}
			}

			// 获取 RTRNet 中提取的串口数据开始发送时间并打印
			uint32_t serial_start_time = 0;
			uint32_t Exptime = 0;
			uint8_t valid = 0;
			uint8_t filtering = 0;
			uint8_t luma = 0;
			uint16_t row = 0;
			uint32_t expTime = 0;
			uint32_t devicetime = 0;

			serial_start_time = lidar_comm->GetLastSerialStartTime();
			devicetime = lidar_comm->GetLastDeviceTime();
			Exptime = lidar_comm->GetLastExptime();
			expTime = Exptime;

			// 打印解析到的 N3BF 原始点信息（如果有）
			auto n3pts = lidar_comm->GetN3bfPoints();
			// use protocol-provided gray/expTime/width fields
			int gary = (int)lidar_comm->GetLastGary();
			uint32_t expTimeField = lidar_comm->GetLastExpTimeField();
			int width = (int)lidar_comm->GetLastWidth();
			// convert expTimeField (lines) to microseconds using line length = 40.66 us
			const float LINE_US = 40.66f; // microseconds per line
			float exp_time_us = (float)expTimeField * LINE_US / 2;//实际曝光时间 = 曝光行数 * 每行时间 /2
			char expbuf[32] = {0};
			snprintf(expbuf, sizeof(expbuf), "%.1f", exp_time_us);
			if (!n3pts.empty()) {
				// std::cout << "[ldrobot] N3BF points count: " << n3pts.size() << std::endl;
				// std::cout << "[ldrobot] devicetime:" << devicetime << " Exptime:" << Exptime << " expTime:" << expTimeField << " gary:" << gary << " width:" << width << std::endl;
				for (size_t idx = 0; idx < n3pts.size(); ++idx) {
					auto &p = n3pts[idx];

						// print x,y scaled by 10 with one decimal
						float xf = (float)p.x / 10.0f;
						float yf = (float)p.y / 10.0f;
						char xb[32] = {0}, yb[32] = {0};
						snprintf(xb, sizeof(xb), "%.1f", xf);
						snprintf(yb, sizeof(yb), "%.1f", yf);

						std::cout << "[ldrobot] loctime:" << frame_time_str << " devicetime:" << devicetime
						<< " Exptime: " << Exptime
						<< " valid: " << (int)p.valid  << " filtering: " << (int)p.filter_out
						<< " x: " << xb << " y: " << yb << " luma: " << (int)p.luma
						<< " row: " << (int)p.row << " gary: " << (int)gary	
						//<< " expTime: " << expTimeField 	//曝光行数
						<< " expTime: " << expbuf 			//曝光时间
						//<< " width: " << width			//中心线宽	
						<< std::endl;
				}
						
			}
			else
			{
				for (auto point : laserscan) {

					std::cout << "[ldrobot] angle: " << point.angle << " distance[mm]: " << point.distance 
										<< " intensity: " << (int)point.intensity << std::endl;
				}
			}
				std::cout << "====" << std::endl;
		}

		// if (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-last_time).count() > 1000) { 
		// 	// 数据发布超时或者串口设备拔出处理
		// 	std::cout << "[ldrobot] lidar pub data is time out, please check lidar device" << std::endl;
		// 	// exit(EXIT_FAILURE);
		// }

		usleep(10*1000);
	}

	// 10. 发送停止激光雷达扫描命令
	if (!lidar_comm->SendCmd(cmd_port, THIS_DEVICE_ADDREESS, ldlidar_ssl::PACK_STOP)) {
		std::cout << "[ldrobot] send to PACK_STOP_DISTANCE_TRANS cmd fail" << std::endl;
	} else {
		std::cout << "[ldrobot] send to PACK_STOP_DISTANCE_TRANS cmd success" << std::endl;
	}
	// 11. 关闭串口设备
	cmd_port->Close();

	delete lidar_comm;
	lidar_comm = nullptr;
	delete cmd_port;
	cmd_port = nullptr;

	return 0;
}


// 将灰度图像数据保存为CSV文件
void saveGaryscaleCSV(const std::string& filename, const std::vector<std::vector<uint8_t>>& data) {
    // 检查数据是否为空
    if (data.empty()) {
        std::cerr << "错误: 图像数据为空，无法保存为CSV文件" << std::endl;
        return;
    }
    
    // 获取图像宽度和高度
    int height = data.size();
    int width = data[0].size();
    
    // 检查所有行的长度是否一致
    for (int i = 0; i < height; ++i) {
        if (data[i].size() != static_cast<size_t>(width)) {
            std::cerr << "错误: 图像数据行长度不一致，第" << i << "行长度为" 
                      << data[i].size() << "，预期为" << width << std::endl;
            return;
        }
    }
    
    // 打开文件流
    std::ofstream ofs(filename);
    if (!ofs) {
        std::cerr << "无法打开文件 '" << filename << "': " << std::strerror(errno) << std::endl;
        return;
    }
    
    // 写入CSV数据
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            // 写入像素值
            ofs << static_cast<int>(data[y][x]);
            
            // 除了最后一个元素外，每个元素后添加逗号
            if (x != width - 1) {
                ofs << ",";
            }
        }
        // 每行结束添加换行符
        ofs << "\n";
    }
    
    // 关闭文件
    ofs.close();
    
    // 验证文件是否成功关闭
    if (ofs.fail()) {
        std::cerr << "写入文件 '" << filename << "' 时发生错误" << std::endl;
    } else {
        std::cout << "成功将 " << width << "x" << height << " 的图像数据保存到 " << filename << std::endl;
    }
}


/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF
 * FILE ********/