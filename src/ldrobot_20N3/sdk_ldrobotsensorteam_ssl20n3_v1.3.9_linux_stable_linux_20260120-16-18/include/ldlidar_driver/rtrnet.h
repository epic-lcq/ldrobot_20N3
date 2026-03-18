/**
 * @file rtrnet.h
 * @author LDRobot (support@ldrobot.com)
 * @brief  LiDAR data protocol processing App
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
#ifndef _R_TR_NET_H
#define _R_TR_NET_H

#include <chrono>
#include <iostream>
#include <fstream>
#include <sstream> // 包含此文件以使用 std::stringstream
#include <iomanip>
#include "cmd_interface_linux.h"
#include "sslbf.h"
#include "trnet.h"
#include "pointdata.h"
#include <sstream>
#include <string>

namespace ldlidar_ssl {

// Debug logging for N3BF parser. Default disabled. Enable by -DN3BF_DEBUG=1 or define here to 1.
#ifndef N3BF_DEBUG
#define N3BF_DEBUG 0
#endif

#if N3BF_DEBUG
#define N3BF_LOG(x) do { std::cout << "[N3BF_DEBUG] " << x << std::endl; } while(0)
#else
#define N3BF_LOG(x) do { } while(0)
#endif

	typedef enum {

	SSL_20L				= 0x01,
	SSL_20N				= 0x02,
	LD07N				= 0x03,
	SSL_20P				= 0x04,
	SSL_20PL			= 0x05,
	SSL_20LB2			= 0x06,
	SSL_20NB2			= 0x07,
	LD07BH				= 0x08,
	SSL_20PT1			= 0x09,
	SSL_20L2			= 0x0A,
	SSL_20N2			= 0x0B,
  SSL_20N3			= 0x14,									
}SSLTypeDef;

typedef enum {
	PACK_NULL						= 0x00,		/*Null Frame ID*/
	PACK_GET_VIDEO					= 0x01,		/*Frame ID of video data*/
	PACK_GET_DISTANCE 				= 0x02,		/*Frame ID of distance data*/
	PACK_LASER_TOGGLE				= 0x05,		/*Frame ID of laser control*/
	PACK_UPGRADE_START 				= 0x0A,		/*Frame ID of start upgrade*/
    PACK_UPGRADE_TRANSMIT_DATA 		= 0x0B,		/*Frame ID of upgrade transmit data*/
    PACK_UPGRADE_COMPLETE 			= 0x0C,		/*Frame ID of upgrade complete*/
	PACK_RESET_SYSTEM			 	= 0x0D,		/*Frame ID of distance reset system*/
	PACK_STOP 						= 0x0F,		/*Frame ID of stop distance data transmission*/
	PACK_COE_INTERPOLATION 			= 0x0E,		/*使能角度标定参数插值*/
	PACK_ACK 						= 0x10,		/*Frame ID of ACK*/
	PACK_CONFIG_REGISTER			= 0x11,		/*Frame ID of configure register*/
	PACK_GET_COE 					= 0x12,		/*Frame ID of Get parameters*/
	PACK_VERSION 					= 0x14,		/*Frame ID of Get Machine version*/
	PACK_VIDEO_SIZE 				= 0x15,		/*Frame ID of Get camera resolution*/
	PACK_CONFIG_ADDRESS				= 0x16,		/*Frame ID of Configure address*/
	PACK_GET_SN						= 0x21,		/*Frame ID of Get SN*/
	PACK_GET_DISTANCE_TRIG_MODE 	= 0x26,     /*Frame ID of trig distance data*/
	PACK_SET_GROUND_DISTANCE 		= 0x28, 		/*Frame ID of set ground distance*/
	PACK_GET_GROUND_DISTANCE		= 0x29,                /*Frame ID of get ground distance*/
	PACK_SYNC 						= 0x2A,		/*Frame ID of set soft sync*/	
	PACK_GET_REAL_VIDEO       = 0x35,				//获取计算的数据
	PACK_SET_CUSTOMER_DATA			=0x39,				//客户数据写入MCU FLASH的命令
  PACK_GET_CUSTOMER_DATA			= 0x3A,				//客户数据从MCU FLASH读取的命令

}PackageIDTypeDef;

#define SENSOR_MAX_NUM 3

#define CUSTOMER_PARA_LEN 88

#define PACK_STRING_LEN 16
#define THIS_DEVICE_ADDREESS 0x01 /*Device address*/

#define LIDAR_DEVICE_01 0x01    // b0001
#define LIDAR_DEVICE_02 0x02    // b0010
#define LIDAR_DEVICE_03 0x04    // b0100

struct TRData {
	uint8_t device_address;
	uint8_t pack_id;
	uint16_t chunk_offset;
	std::vector<uint8_t> data;
};

struct LidarInfo
{
	std::string firmware_version;
	uint16_t ssl_type;
	std::string type_name;
	std::string sn;
	float pitch;
	float roll;
};

struct AckInfo {
	bool rev_ack;
	uint8_t device_address;
	PackageIDTypeDef type;
	bool ack;
};

struct WaitDataInfo {
	bool rev_data;
	uint8_t device_address;
	PackageIDTypeDef type;
};

// N3BF raw point structure
struct N3Point {
	int16_t x;        // signed 14-bit
	uint16_t y;       // 12-bit
	bool valid;
	bool filter_out;
	uint8_t luma;
	uint16_t row;
	N3Point(): x(0), y(0), valid(false), filter_out(false), luma(0), row(0) {}
};


class RTRNet {
public:
	RTRNet();
	~RTRNet();
	
	std::string GetSdkPackVersionNumber(void);
	bool SetProductType(LDType type_number);
	LDType GetProductType(void);
	double GetFovAngleVal(void);
	double GetTotalPointNumberVal(void);

	bool SendCmd(CmdInterfaceLinux* port, uint8_t address, uint8_t id);
	bool sendbytes(CmdInterfaceLinux* port, uint8_t address, uint8_t id, uint8_t *data, uint32_t len, uint16_t offset);
	bool sendWords(CmdInterfaceLinux* port, uint8_t address, uint8_t id, uint32_t *data, uint32_t len, uint16_t offset);
	bool SendStopDistanceTransmitCmd(CmdInterfaceLinux* port);
	void ResetFrameReady(void);
	bool IsFrameReady(void); 
	void ResetParametersReady(void);
	bool IsParametersReady(void);
	bool Pack(const TRData &in, std::vector<uint8_t> &out);
	bool FindLeadingCode(const uint8_t *buff); //make sure buffer size bigger than 4
	uint32_t GetParseDataLen() { return parse_data_len_; }
	bool UnpackData(const uint8_t *data, uint32_t len);
	/**
   * @brief 串口通讯接收回调处理， serial communication read callback
  */
  void CommReadCallback(const char *byte, size_t len);
	/**
	 * @brief 获取激光雷达扫描一帧的点云数据
	*/
	Points2D GetLaserScanData(void);

	// Get last parsed N3BF points
	std::vector<N3Point> GetN3bfPoints(void);

	void SetDistanceModule(uint8_t data);
	uint8_t GetDistanceModule();	
	bool FirmwareUpdate(CmdInterfaceLinux* port, uint8_t address, const char* path) ;

	void GetLidarInfo(ldlidar_ssl::LidarInfo* info, uint8_t address);	
	void SetFilter(bool filter);
	bool GetFilter();	

	bool WaitOtaAck(uint32_t delay_ms, uint32_t cmd_id);
	bool WaitAck(uint8_t dev_address, int timeout, PackageIDTypeDef type);
	bool WaitData(uint8_t dev_address, int timeout, PackageIDTypeDef type);
	bool IsVERSIONReady(void);
	void ResetVERSIONReady(void);
	void SetCmdAckReady(void);
	void SetCmdAckData(uint32_t cmd, uint32_t ack);
	bool IsCmdAckReady(void);
	void ResetCmdAckReady(void); 
	bool GetCmdAckData(uint32_t* cmd, uint32_t* ack);

	// 获取最近一帧所携带的串口数据开始发送时间（从TR包内提取的位段）
	uint32_t GetLastSerialStartTime(void) { return last_serial_start_time_; }

	// 获取最近一帧 N3BF payload 中的时间戳
	uint32_t GetLastDeviceTime(void) { return last_device_time_; }
	uint32_t GetLastExptime(void) { return last_exptime_; }

	// 获取最近一帧 N3BF payload 中的灰度、曝光时间与宽度字段
	uint8_t GetLastGary(void) { return last_gary_; }
	uint32_t GetLastExpTimeField(void) { return last_expTime_field_; }
	uint8_t GetLastWidth(void) { return last_width_; }

	// Get customer parameters (COPY)
	std::vector<uint8_t> GetCustomerPara(void);

	// Get last reported ground distances: left, center, right (COPY)
	std::vector<uint32_t> GetGroundDistances(void);

	// Wait for an arbitrary package type to be received, up to timeout_ms milliseconds
	// Returns true if the specified package type was received within timeout
	bool WaitForPackage(uint32_t package_id, uint32_t timeout_ms);

	// Check if customer parameters have been received (set when PACK_GET_CUSTOMER_DATA handled)
	bool IsCustomerParaReady(void);

	// Wait for customer parameters to be received, up to timeout_ms milliseconds
	// Returns true if received within timeout, false otherwise
	bool WaitForCustomerPara(uint32_t timeout_ms);

	// Reset the customer-parameter-ready flag (consumer has read the data)
	void ResetCustomerParaReady(void);

	/**
	 * @brief 获得图像大小参数
	*/
	uint32_t GetVideoSize(uint8_t address);
	uint32_t GetVideowidth(uint8_t address);
	uint32_t GetVideoHeight(uint8_t address);


	/**
	 * @brief 获取图像
	*/
	bool GetPictureStart(uint8_t address, std::vector<std::vector<uint8_t>>& data);
	bool GetPictureEnd(uint8_t address);
	uint16_t GetPictureStatus(uint8_t address);

protected:
	TRData tr_unpack_data_;
private:
	std::string sdk_pack_version_number_;
	LDType product_type_number_;
	bool frame_ready_;
	bool parameters_ready_;
	uint16_t coe_u_[SENSOR_MAX_NUM];
	uint16_t coe_v_[SENSOR_MAX_NUM];
	std::vector<bool> coe_map_bit_[SENSOR_MAX_NUM];
	std::vector<std::vector<uint8_t>>* video_buffer_[SENSOR_MAX_NUM];
	uint8_t customer_para[CUSTOMER_PARA_LEN];
  double fov_angle_;
	double total_point_number_;
	const TRData* tr_data_;
	uint32_t coe_[35];
	std::vector<uint8_t> data_tmp_;
	// raw serial buffer for detecting direct N3BF frames (no TR wrapper)
	std::vector<uint8_t> serial_raw_buf_;
	Points2D  laser_scan_data_;
	std::mutex mutex_lock1_;
	std::mutex mutex_lock2_;
	std::mutex mutex_lock3_;
	std::mutex mutex_lock4_;
	std::mutex mutex_lock5_;
	std::mutex mutex_lock6_;

	uint32_t cmd_;
	uint32_t ack_;
	bool cmd_ack_ready_;
	bool com_err_;
	bool version_ready_;

	const uint32_t LEADING_CODE = 0xAAAAAAAA;
	const uint32_t HEADER_LEN = 4; //device_address , pack_id , chunk_offset len
	const uint32_t EXTRA_LEN = 11;

	uint32_t parse_data_len_;
	uint8_t	distance_module;
	bool is_filter_;

	// parsed N3BF points (last frame)
	std::vector<N3Point> n3bf_points_;

	// 从TR包中提取的串口数据开始发送时间（位段 8..24）
	uint32_t last_serial_start_time_ = 0;

	// last parsed N3BF payload timestamps (device time and exposure time)
	uint32_t last_device_time_ = 0;
	uint32_t last_exptime_ = 0;

	// fields from N3BF tail (protocol-provided)
	uint8_t last_gary_ = 0;
	uint32_t last_expTime_field_ = 0;
	uint8_t last_width_ = 0;

  	LidarInfo lidarInfo_01;
	LidarInfo lidarInfo_02;

	// ground distance values returned by device (filled when PACK_GET_GROUND_DISTANCE handled)
	uint32_t ground_distance_left_ = 0;
	uint32_t ground_distance_center_ = 0;
	uint32_t ground_distance_right_ = 0;

	AckInfo ack_info;
	WaitDataInfo wait_data_info;

	uint8_t CalCheckSum(const uint8_t *data, uint16_t len);
	bool Transform(const TRData *tr_data);			   /*transform raw data to stantard data */
	// Parse N3BF frame (new distance protocol)
	// payload_offset: start index of N3BF payload inside tr_data->data (0 if raw payload, 4 if timestamp prefix)
	bool ParseN3bfFrame(const TRData *tr_data, size_t payload_offset = 4);
	void SetFrameReady(void);
	void SetParametersReady(void);
	void SetVERSIONReady(void);
	void SetLaserScanData(Points2D& src);
	void SetLidarInfo(ldlidar_ssl::LidarInfo* info, uint8_t address);
	uint8_t ParseAddr2Index(uint8_t pack_id);
	
	const TRData *Unpack(const uint8_t *data, uint32_t len);
	bool AnalysisTRNetByte(uint8_t byte);
};

}

#endif // _TR_NET_H
/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF
 * FILE ********/