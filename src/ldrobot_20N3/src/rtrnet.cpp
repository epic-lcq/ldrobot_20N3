/**
 * @file rtrnet.cpp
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
#include "rtrnet.h"

namespace ldlidar_ssl {

RTRNet::RTRNet(): sdk_pack_version_number_("v1.3.9"),
  product_type_number_(LDType::LD_NO_TYPE),
  frame_ready_(false),
  parameters_ready_(false),
  fov_angle_(0),
  total_point_number_(0),
  tr_data_(nullptr), 
  parse_data_len_(0),
  distance_module(0),
  is_filter_(false) {

}

RTRNet::~RTRNet() {

}

void RTRNet::CommReadCallback(const char *byte, size_t len) {
  this->UnpackData((uint8_t *)byte, len);
}
//data analysis 
bool RTRNet::Pack(const TRData &in, std::vector<uint8_t> &out) {
  out.resize(EXTRA_LEN + in.data.size());
  uint8_t *p = out.data();
  *(uint32_t *)p = LEADING_CODE;
  p += 4;
  *p++ = in.device_address;
  *p++ = in.pack_id;
  *(uint16_t *)p = in.chunk_offset;
  p += 2;
  *(uint16_t *)p = in.data.size();
  p += 2;
  std::memcpy(p, in.data.data(), in.data.size());
  uint8_t checksum = CalCheckSum(out.data() + 4, out.size() - 5);
  
  out.back() = checksum;

  return true;
}

bool RTRNet::FindLeadingCode(const uint8_t *buff) {
  uint32_t code = *(uint32_t *)buff;
  
  return (code == LEADING_CODE);
}
//check data sum
uint8_t RTRNet::CalCheckSum(const uint8_t *data, uint16_t len) {
  uint8_t checksum = 0;

  for (uint16_t i = 0; i < len; i++) {
    checksum += *data++;
  }

  return checksum;
}

//unpack the pack 
const TRData *RTRNet::Unpack(const uint8_t *data, uint32_t len) {
  if (data == nullptr || len < EXTRA_LEN) {
    return nullptr;
  }

  const uint8_t *p = data;
  uint32_t code = *(uint32_t *)data;

  if (code != LEADING_CODE) {
    return nullptr;
  }

  p += 8;
  uint16_t data_len = *(uint16_t *)p;

  if (data_len > (len - EXTRA_LEN)) {
    return nullptr;
  }

  p += 2;

  uint8_t checksum = CalCheckSum(data + 4, 6 + data_len);

  p += data_len;

  if (checksum == *p) {
    p = data;
    p += 4;
    tr_unpack_data_.device_address = *p++;
    tr_unpack_data_.pack_id = *p++;
    tr_unpack_data_.chunk_offset = *(uint16_t *)p;
    p += 2;
    if (tr_unpack_data_.data.size() < data_len) {
      tr_unpack_data_.data.resize(data_len);
    }
    p += 2;
    std::memcpy(tr_unpack_data_.data.data(), p, data_len);
    parse_data_len_ = data_len + EXTRA_LEN;

    return &tr_unpack_data_;
  }

  return nullptr;
}

bool RTRNet::AnalysisTRNetByte(uint8_t byte) {
  static enum {
    HEADER1,
    HEADER2,
    HEADER3,
    HEADER4,
    LENS,
    DATA,
  } state = HEADER1;
  static uint16_t count = 0;
  static uint8_t tmp[500] = {0};
  static uint16_t pkg_count = 0;

  switch (state) {
    case HEADER1:
      if (byte == 0xAA) {
        tmp[count++] = byte;
        state = HEADER2;
      }
      break;
    case HEADER2:
      if (byte == 0xAA) {
        tmp[count++] = byte;
        state = HEADER3;
      } else {
        state = HEADER1;
        count = 0;
      }
      break;
    case HEADER3:
      if (byte == 0xAA) {
        tmp[count++] = byte;
        state = HEADER4;
      } else {
        state = HEADER1;
        count = 0;
      }
      break;
    case HEADER4:
      if (byte == 0xAA) {
        tmp[count++] = byte;
        state = LENS;
      } else {
        state = HEADER1;
        count = 0;
      }
      break;
    case LENS:
      tmp[count++] = byte;
      if (count == 10) {       
        uint16_t data_lens_val = ((tmp[9] << 8) | tmp[8]);
        uint16_t check_len = 484;
        if (GetDistanceModule()) 
        {
          check_len = check_len + 40;
        }
        if (data_lens_val > check_len) {
          state = HEADER1;
          count = 0;
        } else {
          pkg_count = data_lens_val + 11;
          state = DATA;
        }
      }
      break;
    case DATA:
      tmp[count++] = byte;
      if (count >= pkg_count) {
        state = HEADER1;
        count = 0;
        tr_data_ = Unpack(tmp, pkg_count);
        
        if ((tr_data_ != nullptr)) {        
          return true;
        } else {
          return false;
        }
      }
      break;
    default:
      break;
  }

  return false; 
}

uint8_t RTRNet::ParseAddr2Index(uint8_t address) {
  uint8_t index = 0;
  // sensor address suppose to be 0x1 | 0x1<<1 | 0x1<<2 |...
  if (address == 0x0) {
    return 0;
  } 

  while ((address&0x1) == 0) {
    index++;
    address = address >> 1;
  }

  return (index >= SENSOR_MAX_NUM) ? (SENSOR_MAX_NUM - 1) : index;
}

bool RTRNet::UnpackData(const uint8_t *data, uint32_t len) {
  // Append incoming bytes to raw serial buffer for direct N3BF detection
  serial_raw_buf_.insert(serial_raw_buf_.end(), data, data + len);

  // Scan for raw N3BF frames starting with 0xAA55 (little-endian on wire)
  size_t scan_idx = 0;
  while (true) {
    bool found = false;
    size_t found_idx = 0;
    for (size_t i = scan_idx; i + 1 < serial_raw_buf_.size(); ++i) {
      // Frame header on wire is little-endian 0xAA55 -> bytes [0]=0x55, [1]=0xAA
      if (serial_raw_buf_[i] == 0x55 && serial_raw_buf_[i + 1] == 0xAA) {
        found = true; found_idx = i; break;
      }
    }
    if (!found) break;
    // need at least 4 bytes to read param_h (payload[3])
    if (serial_raw_buf_.size() < found_idx + 4) break;
    uint8_t param_h = serial_raw_buf_[found_idx + 3];
    size_t expected_payload = 28 + (size_t)7 * param_h;
    if (serial_raw_buf_.size() < found_idx + expected_payload) break; // wait for more bytes

    // we have a full raw N3BF payload — assemble temporary TRData and parse
    TRData tmp_tr;
    tmp_tr.data.assign(serial_raw_buf_.begin() + found_idx, serial_raw_buf_.begin() + found_idx + expected_payload);
    N3BF_LOG("Found raw N3BF candidate at serial buffer pos=" << found_idx << " expected_payload=" << expected_payload);
    if (ParseN3bfFrame(&tmp_tr, 0)) {
      // remove consumed bytes up to end of this frame
      serial_raw_buf_.erase(serial_raw_buf_.begin(), serial_raw_buf_.begin() + found_idx + expected_payload);
      return true; // parsed and frame ready
    } else {
      // parsing failed — drop the first byte to resync and continue
      serial_raw_buf_.erase(serial_raw_buf_.begin(), serial_raw_buf_.begin() + found_idx + 1);
      scan_idx = 0;
      continue;
    }
  }

  // Fallback: also drive existing TR wrapper parser byte-by-byte
  for (uint32_t i = 0; i < len; i++) {
    if (AnalysisTRNetByte(data[i])) {
      switch (tr_data_->pack_id) {
        case PACK_GET_VIDEO: {
          // std::cout << "[ldrobot] get PACK_GET_VIDEO " << std::endl; 
          uint16_t rows = tr_data_->chunk_offset;
          uint16_t data_len = tr_data_->data.size();
          uint8_t index = ParseAddr2Index(tr_data_->device_address);
          if((video_buffer_[index] != 0) && (coe_map_bit_[index].size() != 0) && (rows < coe_map_bit_[index].size()) && (data_len == coe_u_[index]))// 
          {
            (*video_buffer_[index])[rows] = tr_data_->data;
            coe_map_bit_[index][rows] = true;
          }
          break;
        }
        case PACK_GET_DISTANCE: {
          // std::cout << "[ldrobot] get PACK_GET_DISTANCE " << std::endl; 
          Transform(tr_data_);
          break;
        }
        case PACK_GET_COE: {
          std::cout << "[ldrobot] get PACK_GET_COE " << std::endl; 
          memcpy(coe_, tr_data_->data.data(),sizeof(coe_));
          wait_data_info.rev_data = true;
          wait_data_info.device_address = tr_data_->device_address;
          wait_data_info.type = (PackageIDTypeDef)tr_data_->pack_id;
          break;
        }

        case PACK_VERSION: {
          std::cout << "[ldrobot] get PACK_VERSION " << std::endl; 
          // if (tr_data_->device_address == THIS_DEVICE_ADDREESS) {
          //   break;
          // }
          {
          ldlidar_ssl::LidarInfo lidarInfo;
          std::ostringstream oss;
          oss << "v" << (int)tr_data_->data[3] << "." << (int)tr_data_->data[2] << "." << (int)tr_data_->data[1];
          lidarInfo.firmware_version = oss.str();
          lidarInfo.ssl_type = (tr_data_->data[7] << 8) + tr_data_->data[6];
          lidarInfo.pitch = (float)(*(int32_t *)(tr_data_->data.data() + 32))/100000.0;
          lidarInfo.roll = (float)(*(int32_t *)(tr_data_->data.data() + 36))/100000.0;
          lidarInfo.sn.clear();
          // uint16_t data_len = tr_data_->data.size();
          // std::cout << data_len << std::endl;
          if(tr_data_->data.size() == 88 || tr_data_->data.size() == 89)
          {
            for(int i = 0; i < 32; i++)
            {
                lidarInfo.sn += tr_data_->data.data()[i + 56];
            }
            lidarInfo.sn.erase(0, lidarInfo.sn.find_first_not_of(" "));
          }
          else if(tr_data_->data.size() == 56)
          {
            for(int i = 0; i < 16; i++)
            {
                lidarInfo.sn += tr_data_->data.data()[i + 16];
            }
          }
          //std::cout << "[ldrobot] firmware_version: " << lidarInfo.firmware_version << " ssl_type: " << (int)lidarInfo.ssl_type << " device_address:" << (int)tr_data_->device_address << std::endl;
          //std::cout << "[ldrobot] pitch: " << lidarInfo.pitch << " roll: " <<  lidarInfo.roll << " sn: " << lidarInfo.sn << std::endl;
          SetLidarInfo(&lidarInfo,tr_data_->device_address);
          SetVERSIONReady();
          wait_data_info.rev_data = true;
          wait_data_info.device_address = tr_data_->device_address;
          wait_data_info.type = (PackageIDTypeDef)tr_data_->pack_id;
        }
          break;
        }
        case PACK_VIDEO_SIZE: {
          std::cout << "[ldrobot] get PACK_VIDEO_SIZE " << std::endl;
          // coe_u_ = *(uint16_t *)(tr_data_->data.data());
          // coe_v_ = *(uint16_t *)(tr_data_->data.data() + 2);
          // std::cout << "[ldrobot] Picture pixels: " << coe_u_ << "*" << coe_v_ << std::endl;

          uint8_t index = ParseAddr2Index(tr_data_->device_address);
          coe_u_[index] = *(uint16_t *)(tr_data_->data.data());
          coe_v_[index] = *(uint16_t *)(tr_data_->data.data() + 2);

          std::cout << "[ldrobot] device Picture pixels: " << coe_u_[index] << "*" << coe_v_[index] << std::endl;

          //计算固定大小 200*180
          coe_u_[index] = 200;
          coe_v_[index] = 180;
          std::cout << "[ldrobot] device small Picture pixels: " << coe_u_[index] << "*" << coe_v_[index] << std::endl;
          SetParametersReady();
          wait_data_info.rev_data = true;
          wait_data_info.device_address = tr_data_->device_address;
          wait_data_info.type = (PackageIDTypeDef)tr_data_->pack_id;
          break;
        }
        case PACK_GET_CUSTOMER_DATA: {
          std::cout << "[ldrobot] get user para " << std::endl;

          for(int i = 0; i < CUSTOMER_PARA_LEN; i++)
          {
            customer_para[i] = *(uint8_t *)(tr_data_->data.data() + i);
          }
            // customer_para 已保存到成员变量，打印交由上层 demo 处理
            // 标记已收到此类型数据，供等待/同步逻辑查询
            wait_data_info.rev_data = true;
            wait_data_info.device_address = tr_data_->device_address;
            wait_data_info.type = (PackageIDTypeDef)tr_data_->pack_id;
          break;
        }
        case PACK_GET_GROUND_DISTANCE: {
          std::cout << "[ldrobot] get PACK_GET_GROUND_DISTANCE" << std::endl;
          if (tr_data_->data.size() >= 12) {
            ground_distance_left_ = *(uint32_t *)(tr_data_->data.data() + 0);
            ground_distance_center_ = *(uint32_t *)(tr_data_->data.data() + 4);
            ground_distance_right_ = *(uint32_t *)(tr_data_->data.data() + 8);
            //std::cout << "[ldrobot] ground distances (L,C,R): " << ground_distance_left_ << ", " << ground_distance_center_ << ", " << ground_distance_right_ << std::endl;
          } else {
            std::cout << "[ldrobot] PACK_GET_GROUND_DISTANCE payload too short: " << tr_data_->data.size() << std::endl;
          }
          wait_data_info.rev_data = true;
          wait_data_info.device_address = tr_data_->device_address;
          wait_data_info.type = (PackageIDTypeDef)tr_data_->pack_id;
          break;
        }
        case PACK_ACK: {
          
          uint8_t cmd = *tr_data_->data.data();
          uint8_t ack = *(tr_data_->data.data()+1);
          SetCmdAckData(cmd,ack);
          std::cout << "[ldrobot] ACK RSP cmd: "<< (int)cmd << " ,ack:" << (int)ack << std::endl;
          ack_info.rev_ack = true;
          ack_info.device_address = tr_data_->device_address;
          ack_info.type = (PackageIDTypeDef)cmd;
          ack_info.ack = ack; 
          break;
        }
        case PACK_CONFIG_ADDRESS: {
          std::cout << "[ldrobot] get PACK_CONFIG_ADDRESS " << std::endl; 
          wait_data_info.rev_data = true;
          wait_data_info.device_address = tr_data_->device_address;
          wait_data_info.type = (PackageIDTypeDef)tr_data_->pack_id;          
          break;
        }

        default: {
          break;
        }
      }
    }
  }

  return true;
}

bool RTRNet::Transform(const TRData *tr_data) {
  Points2D tmp,filter_tmp;
  // Detect N3BF new distance protocol (header 0xAA55, little-endian on wire)
  if (tr_data != nullptr) {
    // Try payload at offset 4 (TR timestamp prefix)
    if (tr_data->data.size() >= 8) {
      uint16_t possible_header = (uint16_t)tr_data->data[4] | ((uint16_t)tr_data->data[5] << 8);
      if (possible_header == 0xAA55) {
        N3BF_LOG("Detected N3BF header at payload offset=4, tr_data_len=" << tr_data->data.size());
        if (ParseN3bfFrame(tr_data, 4)) {
          return true;
        } else {
          N3BF_LOG("ParseN3bfFrame failed for payload offset=4");
        }
      }
    }
    // Try payload at offset 0 (raw payload captured directly)
    if (tr_data->data.size() >= 2) {
      uint16_t possible_header0 = (uint16_t)tr_data->data[0] | ((uint16_t)tr_data->data[1] << 8);
      if (possible_header0 == 0xAA55) {
        N3BF_LOG("Detected N3BF header at payload offset=0, tr_data_len=" << tr_data->data.size());
        if (ParseN3bfFrame(tr_data, 0)) {
          return true;
        } else {
          N3BF_LOG("ParseN3bfFrame failed for payload offset=0");
        }
      }
    }
  }
  /*Packet length minus 4-byte timestamp*/
  int data_amount = tr_data->data.size() - 4; 
  int n = 0;
  bool angel_transform_flag = false;            //false: 非全画幅转换格式， true:全画幅转换格式
  TransData trans_data;

  ldlidar_ssl::LidarInfo lidarInfo;
  GetLidarInfo(&lidarInfo, (int)tr_data_->device_address);

  // 提取 tr_data->chunk_offset第 8 到第 24 位作为串口数据开始发送时间
  if (tr_data != nullptr) {
    uint32_t timestamp = tr_data->chunk_offset;
    // 取第8到第24位（包含），共17位
    uint32_t serial_start_time = (timestamp >> 8) & 0xFFFF;
    last_serial_start_time_ = serial_start_time;
  }
  if(lidarInfo.ssl_type == SSL_20N2 && lidarInfo.firmware_version[1] != '1')
  {
    angel_transform_flag = true;
  }
  
  if (GetDistanceModule()) {        //角度插值模式
      data_amount = data_amount - 40;  //插值模式多40个字节
  }

  for (int i = 0; i < data_amount; i += 2, n++) {
    /*Acquired distance information data*/
    uint16_t value = *(uint16_t *)(tr_data->data.data() + i + 4);
    uint16_t confidence = 0;
    uint16_t center_dis = 0;
    uint8_t  center_kb = 0;

    uint8_t angle_offset = 0;   //计算角度字节偏移量
    uint8_t angle_offset_value = 0;
    uint8_t angle_interpolation_value = 0;

    if (GetDistanceModule()) {        //角度插值模式
      angle_offset = n / 4;            //计算角度字节偏移量
      angle_offset_value = *(uint8_t *)(tr_data->data.data() + angle_offset + 324);
      angle_interpolation_value = 0;
    }

    //get the distance,center_value,cofidence
    if(GetProductType() == LDType::LD_SSL20_P){
      confidence = (((value >> 11) & 0x003) << 6);  //confidence [12:10]   the value need to multiply by 64
      center_dis = (value & 0x7ff);                 //distance   [10:0]    same as
      center_kb  = ((value >> 13) & 0x007);         //kb range   [15:13]   high FOV,need this,because of the camera distortion
    }
    else if(GetProductType() == LDType::LD_SSL20_L2 || GetProductType() == LDType::LD_SSL20_N2){
      confidence = (((value >> 9) & 0x007) << 5);   //confidence [11:9]    the value need to multiply by 32
      center_dis = (value & 0x1ff);                 //distance   [8:0]     same as 
      center_kb  = ((value >> 12) & 0x00f);         //kb range   [15:12]   high FOV,need this,because of the camera distortion  
    }
    else if(GetProductType() == LDType::LD_SSL20_N3){
      confidence = (((value >> 9) & 0x007) << 5);   //confidence [11:9]    the value need to multiply by 32
      center_dis = (value & 0x1ff);                 //distance   [8:0]     same as 
      center_kb  = ((value >> 12) & 0x00f);         //kb range   [15:12]   high FOV,need this,because of the camera distortion  
    }
    else{
      confidence = (((value >> 10) & 0x007) << 5);  //confidence [12:10]   the value need to multiply by 32
      center_dis = (value & 0x3ff);                 //distance   [9:0]     same as
      center_kb  = ((value >> 13) & 0x007);         //kb range   [15:13]   high FOV,need this,because of the camera distortion      
    }
    
    if (center_dis > 0 && GetProductType() != LDType::LD_SSL20_N3) {
      if(GetProductType() == LDType::LD_SSL20_L2 || GetProductType() == LDType::LD_SSL20_N2){
        if (!trans_data.TransformSignlePointSub(coe_, 35, center_dis, n, center_kb, confidence, tmp,angel_transform_flag)) {
          std::cout << "[ldrobot] trans data error" << std::endl;
        }
      } else if(GetProductType() == LDType::LD_SSL20_N3){
        if (!trans_data.TransformSignlePointSub2(coe_, 35, center_dis, n, center_kb, confidence, tmp,angel_transform_flag)) {
          std::cout << "[ldrobot] trans data error" << std::endl;
        }
      }else {
        if (GetDistanceModule()) {          //角度插值模式
          angle_interpolation_value = ((angle_offset_value >> (i % 8)) & 0x03 );   //获取角度插值
          
          if (!trans_data.TransformSignlePoint(coe_, 35, center_dis, n * 2, center_kb, confidence, tmp,angle_interpolation_value)) {
            std::cout << "[ldrobot] trans data error" << std::endl;
          }

        } else {
          if (!trans_data.TransformSignlePoint(coe_, 35, center_dis, n * 2, center_kb, confidence, tmp)) {
            std::cout << "[ldrobot] trans data error" << std::endl;
          }
        }
      }
    }

    
      if(GetProductType() == LDType::LD_SSL20_N3){
        if(center_dis == 0){
          confidence = 0;
        }
        if (!trans_data.TransformSignlePointSub2(coe_, 35, center_dis, n, center_kb, confidence, tmp,angel_transform_flag)) {
          std::cout << "[ldrobot] trans data error" << std::endl;
        }
      }


  }
  Sslbf outlier_point(fov_angle_, total_point_number_);
  if (GetFilter()) {
    filter_tmp = outlier_point.OutlierFilter(tmp);
  } else {
    filter_tmp = tmp;
  }
  SetLaserScanData(filter_tmp);
  SetFrameReady();

  return true;
}

std::string RTRNet::GetSdkPackVersionNumber(void) {
  return sdk_pack_version_number_;
}

bool RTRNet::SetProductType(LDType type_number) {
  product_type_number_ = type_number;
  switch (type_number) {
    case LDType::LD_SSL20_L:
      fov_angle_ = 110;
      total_point_number_ = 160;
      return true;
      break;
    case LDType::LD_SSL20_N:
      fov_angle_ = 115;
      total_point_number_ = 160;
      return true;
      break;
    case LDType::LD_SSL20_P:
      fov_angle_ = 115;
      total_point_number_ = 160;
      return true;
      break;
    case LDType::LD_07N:
      fov_angle_ = 110;
      total_point_number_ = 160;
      return true;
      break;
    case LDType::LD_SSL20_L2:
      fov_angle_ = 120;
      total_point_number_ = 240;
      return true;
      break;
    case LDType::LD_SSL20_N2:
      fov_angle_ = 120;
      total_point_number_ = 240;
      return true;
      break;
    case LDType::LD_SSL20_N3:
      fov_angle_ = 115;
      total_point_number_ = 200;
      return true;
      break;
    default:
      return false;
      break;
  }
}

LDType RTRNet::GetProductType(void) {
  return product_type_number_;
}

double RTRNet::GetFovAngleVal(void) {
  return fov_angle_;
}

double RTRNet::GetTotalPointNumberVal(void) {
  return total_point_number_;
}

bool RTRNet::SendCmd(CmdInterfaceLinux* port, uint8_t address, uint8_t id) {
  
  std::vector<uint8_t> out;
  TRData out_data;
  uint32_t len = 0;
  out_data.device_address = address;
  out_data.pack_id = id;
  out_data.chunk_offset = 0;
  Pack(out_data, out);
  ack_info.rev_ack = false;
  wait_data_info.rev_data = false;

  if (port->WriteToIo((const uint8_t *)out.data(), out.size(), &len)) {
    return true;
  } else {
    return false;
  }

}

bool RTRNet::sendbytes(CmdInterfaceLinux* port, uint8_t address, uint8_t id, uint8_t *data, uint32_t len, uint16_t offset) {
  
  std::vector<uint8_t> out;
  TRData out_data;
  out_data.device_address = address;
  out_data.pack_id = id;
  out_data.chunk_offset = offset;
  out_data.data.resize(len);
  memcpy(out_data.data.data(), data, len);
  Pack(out_data, out);

  if (port->WriteToIo((const uint8_t *)out.data(), out.size(), &len)) {
    return true;
  } else {
    return false;
  }
}

bool RTRNet::sendWords(CmdInterfaceLinux* port, uint8_t address, uint8_t id, uint32_t *data, uint32_t len, uint16_t offset) {
  
  std::vector<uint8_t> out;
  TRData out_data;
  out_data.device_address = address;
  out_data.pack_id = id;
  out_data.chunk_offset = offset;
  out_data.data.resize(len);
  memcpy(out_data.data.data(), data, len);
  Pack(out_data, out);

  if (port->WriteToIo((const uint8_t *)out.data(), out.size(), &len)) {
    return true;
  } else {
    return false;
  }
}

bool RTRNet::SendStopDistanceTransmitCmd(CmdInterfaceLinux* port) {
  uint32_t len = 0;
  uint8_t tx_buf[11] = {0xaa,0xaa,0xaa,0xaa,0x01,0x0f,0x00,0x00,0x00,0x00,0x10};
  if (port->WriteToIo(tx_buf,sizeof(tx_buf),&len)) {
    return true;
  } else {
    return false;
  }
}

void RTRNet::ResetFrameReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock1_);
  frame_ready_ = false;
}

void RTRNet::SetFrameReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock1_);
  frame_ready_ = true;
}

bool RTRNet::IsFrameReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock1_);
  return frame_ready_; 
} 

bool RTRNet::IsVERSIONReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock4_);
  return version_ready_; 
}

void RTRNet::ResetVERSIONReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock4_);
  version_ready_ = false ; 
}

void RTRNet::SetVERSIONReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock4_);
  version_ready_ = true ; 
}

void RTRNet::ResetParametersReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock2_);
  parameters_ready_ = false;
}

void RTRNet::SetParametersReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock2_);
  parameters_ready_ = true;
}

bool RTRNet::IsParametersReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock2_);
  return parameters_ready_; 
}

Points2D RTRNet::GetLaserScanData(void) {
  std::lock_guard<std::mutex> lg(mutex_lock3_);
  return laser_scan_data_;
}

void RTRNet::SetLaserScanData(Points2D& src) {
  std::lock_guard<std::mutex> lg(mutex_lock3_);
  laser_scan_data_ = src;
}


bool RTRNet::IsCmdAckReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock5_);
  return cmd_ack_ready_; 
} 

void RTRNet::SetCmdAckReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock5_);
  cmd_ack_ready_ = true ; 
}

void RTRNet::ResetCmdAckReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock5_);
  cmd_ack_ready_ = false ; 
}

void RTRNet::SetCmdAckData(uint32_t cmd, uint32_t ack) {
  cmd_ = cmd;
  ack_ = ack;
  SetCmdAckReady();
}

bool RTRNet::GetCmdAckData(uint32_t* cmd, uint32_t* ack) {
  if(IsCmdAckReady()) {
    *cmd = cmd_;
    *ack = ack_;
    ResetCmdAckReady();
    return true;
  }
  else {
    return false;
  }
}

bool RTRNet::WaitAck(uint8_t dev_address, int timeout, PackageIDTypeDef type) {
  int sleep_time_count = 0;
  while(sleep_time_count <= timeout)
  {
    if(ack_info.rev_ack)
    {
      ack_info.rev_ack = false;
      if((ack_info.device_address == dev_address) && (ack_info.type == type) && ack_info.ack)
      {
        ack_info.device_address = 0;
        ack_info.type = PACK_NULL;
        ack_info.ack = false;
        return true;
      }
      else
      {
        ack_info.device_address = 0;
        ack_info.type = PACK_NULL;
        ack_info.ack = false;
        return false;
      }
    }
    usleep(10 * 1000);
    sleep_time_count += 10;
  }
  return false;
}

bool RTRNet::WaitData(uint8_t dev_address, int timeout, PackageIDTypeDef type) {
  int sleep_time_count = 0;
  while(sleep_time_count <= timeout)
  {
    if(wait_data_info.rev_data)
    {
      wait_data_info.rev_data = false;
      if((wait_data_info.device_address == dev_address) && (wait_data_info.type == type))
      {
        wait_data_info.device_address = 0;
        wait_data_info.type = PACK_NULL;
        return true;
      }
      else
      {
        wait_data_info.device_address = 0;
        wait_data_info.type = PACK_NULL;
        return false;
      }
    }
    usleep(10 * 1000);
    sleep_time_count += 10;
  }
  return false;
}

bool RTRNet::WaitOtaAck(uint32_t delay_ms, uint32_t cmd_id) {
  uint32_t time_cnt = 0;
  uint32_t cmd = 0, ack = 0;
  while (time_cnt <= delay_ms)
  {
    if(GetCmdAckData(&cmd, &ack)) {
      if(cmd == cmd_id) {
        return true;
      }
    }
    usleep(1000);
    time_cnt++;
  }
  return false;
}

// Parse N3BF frame implementation
bool RTRNet::ParseN3bfFrame(const TRData *tr_data, size_t payload_offset) {
  if (tr_data == nullptr) return false;
  const std::vector<uint8_t> &buf = tr_data->data;
  size_t len = buf.size();
  if (len < payload_offset + 28) return false; // minimum total size including payload offset

  const uint8_t *payload = buf.data() + payload_offset;
  size_t payload_len = len - payload_offset;

  // Log header bytes and param_h for easier diagnosis
  N3BF_LOG("ParseN3bfFrame: payload_len=" << payload_len << " head0=0x" << std::hex << (int)payload[0] << " head1=0x" << (int)payload[1] << std::dec);

  // header already checked by caller at offset 4, re-check
  uint16_t header = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8);
  if (header != 0xAA55) return false;

  uint8_t id = payload[2];
  uint8_t param_h = payload[3]; // number of points

  size_t expected_payload = 28 + (size_t)7 * param_h; // N3BF payload length
  if (payload_len < expected_payload) return false;

  // checksum: unsigned short sum of all payload bytes except last two
  unsigned short usSum = 0;
  for (size_t i = 0; i < expected_payload - 2; i++) {
    usSum += payload[i];
  }
  unsigned short recv_sum = (unsigned short)payload[expected_payload - 2] | ((unsigned short)payload[expected_payload - 1] << 8);
  if (usSum != recv_sum) {
    N3BF_LOG("Checksum mismatch: calc=0x" << std::hex << usSum << " recv=0x" << recv_sum << std::dec);
    // optionally dump first 16 bytes of payload for debug
    N3BF_LOG("payload_len=" << payload_len << " expected_payload=" << expected_payload);
    N3BF_LOG("payload head bytes:");
    {
      std::ostringstream oss;
      oss << std::hex << std::setfill('0');
      for (size_t i = 0; i < std::min((size_t)16, payload_len); ++i) {
        oss << std::setw(2) << (int)payload[i] << " ";
      }
      N3BF_LOG(oss.str());
    }
    return false;
  }

  N3BF_LOG("Checksum OK: calc=0x" << std::hex << usSum << " recv=0x" << recv_sum << std::dec);

  // parse timestamps in payload if needed (payload[4..7], payload[8..11])
  uint32_t devicetime = (uint32_t)payload[4] | ((uint32_t)payload[5] << 8) | ((uint32_t)payload[6] << 16) | ((uint32_t)payload[7] << 24);
  uint32_t Exptime = (uint32_t)payload[8] | ((uint32_t)payload[9] << 8) | ((uint32_t)payload[10] << 16) | ((uint32_t)payload[11] << 24);

  // store into members for external access
  last_device_time_ = devicetime;
  last_exptime_ = Exptime;

  // parse points
  n3bf_points_.clear();
  n3bf_points_.reserve(param_h);
  size_t off = 12;
  for (uint8_t i = 0; i < param_h; i++) {
    if (off + 7 > expected_payload - 2) { // ensure we don't read checksum
      break;
    }
    uint16_t w1 = (uint16_t)payload[off] | ((uint16_t)payload[off + 1] << 8);
    uint16_t w2 = (uint16_t)payload[off + 2] | ((uint16_t)payload[off + 3] << 8);
    uint8_t luma = payload[off + 4];
    uint16_t row = (uint16_t)payload[off + 5] | ((uint16_t)payload[off + 6] << 8);
    off += 7;

    uint16_t x_raw = w1 & 0x3FFF; // 14 bits
    int16_t x;
    if (x_raw & (1 << 13)) { // sign bit
      x = (int16_t)(x_raw - (1 << 14));
    } else {
      x = (int16_t)x_raw;
    }
    bool valid = ((w1 >> 14) & 0x1) != 0;
    bool filter_out = ((w1 >> 15) & 0x1) != 0;
    uint16_t y = w2 & 0x0FFF;

    N3Point p;
    p.x = x;
    p.y = y;
    p.valid = valid;
    p.filter_out = filter_out;
    p.luma = luma;
    p.row = row;
    n3bf_points_.push_back(p);
  }

  // After points, protocol includes tail fields: gary(1), expTime(4), width(1), reserve0(4), reserve1(4), checksum(2)
  size_t tail_off = off;
  if (tail_off + 1 + 4 + 1 <= expected_payload - 2) {
    // extract gary
    last_gary_ = payload[tail_off];
    // extract expTime (4 bytes little-endian)
    last_expTime_field_ = (uint32_t)payload[tail_off + 1] | ((uint32_t)payload[tail_off + 2] << 8) | ((uint32_t)payload[tail_off + 3] << 16) | ((uint32_t)payload[tail_off + 4] << 24);
    // extract width
    last_width_ = payload[tail_off + 5];
  } else {
    last_gary_ = 0;
    last_expTime_field_ = 0;
    last_width_ = 0;
  }

  // store parse length and mark frame ready
  parse_data_len_ = (uint32_t)expected_payload;
  N3BF_LOG("Parsed N3BF frame: id=" << (int)id << " points=" << n3bf_points_.size());
  SetFrameReady();
  return true;
}

std::vector<N3Point> RTRNet::GetN3bfPoints(void) {
  std::lock_guard<std::mutex> lg(mutex_lock3_);
  return n3bf_points_;
}

std::vector<uint8_t> RTRNet::GetCustomerPara(void) {
  std::vector<uint8_t> out;
  out.reserve(CUSTOMER_PARA_LEN);
  for (int i = 0; i < CUSTOMER_PARA_LEN; ++i) {
    out.push_back(customer_para[i]);
  }
  return out;
}

bool RTRNet::IsCustomerParaReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock2_);
  return wait_data_info.rev_data && (wait_data_info.type == PACK_GET_CUSTOMER_DATA);
}

bool RTRNet::WaitForCustomerPara(uint32_t timeout_ms) {
  uint32_t time_cnt = 0;
  while (time_cnt <= timeout_ms) {
    {
      std::lock_guard<std::mutex> lg(mutex_lock2_);
      if (wait_data_info.rev_data && (wait_data_info.type == PACK_GET_CUSTOMER_DATA)) {
        // 自动清除 ready 标志，表示消费者已知悉并消费该事件
        wait_data_info.rev_data = false;
        wait_data_info.type = (PackageIDTypeDef)0;
        return true;
      }
    }
    usleep(1000); // 1 ms
    time_cnt++;
  }
  return false;
}

void RTRNet::ResetCustomerParaReady(void) {
  std::lock_guard<std::mutex> lg(mutex_lock2_);
  wait_data_info.rev_data = false;
  wait_data_info.device_address = 0;
  wait_data_info.type = (PackageIDTypeDef)0;
}

std::vector<uint32_t> RTRNet::GetGroundDistances(void) {
  std::lock_guard<std::mutex> lg(mutex_lock2_);
  std::vector<uint32_t> out;
  out.reserve(3);
  out.push_back(ground_distance_left_);
  out.push_back(ground_distance_center_);
  out.push_back(ground_distance_right_);
  return out;
}

bool RTRNet::WaitForPackage(uint32_t package_id, uint32_t timeout_ms) {
  uint32_t time_cnt = 0;
  while (time_cnt <= timeout_ms) {
    {
      std::lock_guard<std::mutex> lg(mutex_lock2_);
      if (wait_data_info.rev_data && (uint32_t)wait_data_info.type == package_id) {
        // consume
        wait_data_info.rev_data = false;
        wait_data_info.type = (PackageIDTypeDef)0;
        return true;
      }
    }
    usleep(1000); // 1 ms
    time_cnt++;
  }
  return false;
}


bool RTRNet::FirmwareUpdate(CmdInterfaceLinux* port, uint8_t address, const char* path) {
  // const std::string filePath = "/home/ld/workspace/sjh/sdk_ssl/linux_app/SSL-20N2_FV100_SSL-20N2V10_APP_T43_241022.ifw"; // 请替换为您的文件路径
  const std::string filePath = path; // 请替换为您的文件路径
  const char *cFilePath = filePath.c_str();
  int filePathLen = strlen(cFilePath);

  //检查文件名 
  if ((filePathLen < 4) || (strncmp(cFilePath + filePathLen - 4, ".ifw", 4) != 0)) {
      std::cout << "Error: File name is error " << filePath << std::endl;
      return false; // 返回非零值表示错误
  }

  std::ifstream inputFile(filePath); // 创建输入文件流
  // 检查文件是否成功打开
  if (!inputFile) {
      std::cout << "Error: Could not open file " << filePath << std::endl;
      return false; // 返回非零值表示错误
  }

  std::stringstream buffer;                       // 使用 stringstream 读取整个文件内容
  buffer << inputFile.rdbuf();                    // 将文件内容读取到 buffer 中
  std::string fileContent = buffer.str();         // 将内容转换为字符串

  uint32_t length = fileContent.size();
  uint8_t* firmware_data = new uint8_t[length]; 

  // 将字符串内容复制到 uint8_t 数组中
  std::memcpy(firmware_data, fileContent.c_str(), length);

  uint8_t block_size = 64;                        //单次输出的数据量
  uint8_t* send_buf = new uint8_t[block_size*2];

  memset(send_buf, 0, block_size*2);
  memcpy(send_buf,"start download",PACK_STRING_LEN);
  sendbytes(port, address, PACK_UPGRADE_START, send_buf, PACK_STRING_LEN, 0);       //开始升级
               
  usleep(2*1000*1000);                                                                          //两次回复，等带完成

  if(!WaitOtaAck(10000,PACK_UPGRADE_START)) {                                              //等待flash擦除完毕,接收PACK_UPGRADE_START回复命令
    std::cout << "Error: PACK_UPGRADE_START FAIL " << std::endl;
    return false;
  }
  // else {
  //   std::cout << "PACK_UPGRADE_START SUCCESS " << std::endl;
  // }
  //发送升级文件
  uint32_t split = length / block_size;                                                                   //分割成小块发送，MCU端的缓存区较小。
  uint32_t split_mod = length % block_size;
  uint32_t i= 0;
  for(i = 0; i < split; i++)                                                                              
  {
      memset(send_buf, 0, block_size*2);
      memcpy(send_buf,"encrypting",PACK_STRING_LEN);
      memcpy(send_buf + PACK_STRING_LEN,firmware_data + i * block_size,block_size);
      sendbytes(port, address, PACK_UPGRADE_TRANSMIT_DATA, send_buf, PACK_STRING_LEN + block_size, i * block_size);  //传输数据
      if(!WaitOtaAck(10000,PACK_UPGRADE_TRANSMIT_DATA))                                            
      {
        std::cout << "Error: PACK_UPGRADE_TRANSMIT_DATA FAIL i = " << (int)i <<std::endl;
        return false;
      }
  }
  if(split_mod != 0)
  {
    memset(send_buf, 0, block_size*2);
    memcpy(send_buf,"encrypting",PACK_STRING_LEN);
    memcpy(send_buf + PACK_STRING_LEN,firmware_data + i * block_size,split_mod);
    sendbytes(port, address, PACK_UPGRADE_TRANSMIT_DATA, send_buf, PACK_STRING_LEN + split_mod, i * block_size);    //传输剩余数据
    if(!WaitOtaAck(10000,PACK_UPGRADE_TRANSMIT_DATA))                                            
    {
      std::cout << "Error: PACK_UPGRADE_TRANSMIT_DATA FAIL i = " << (int)i <<std::endl;
      return false;
    }
  }

  //升级完成，发送校验数据
  uint8_t data_crc = 0;
  for(i = 0; i < length; i++)
  {
    data_crc += *(firmware_data + i);
  }
  memset(send_buf, 0, block_size*2);
  memcpy(send_buf,"complete",PACK_STRING_LEN);
  memcpy(send_buf + PACK_STRING_LEN,(uint8_t *)&data_crc, 1);
  sendbytes(port, address, PACK_UPGRADE_COMPLETE, send_buf, PACK_STRING_LEN + 1, 0);                                //传输结束校验数据

  if(!WaitOtaAck(20000,PACK_UPGRADE_COMPLETE))                                            
  {
    std::cout << "Error: PACK_UPGRADE_COMPLETE FAIL"<<std::endl;
    return false;
  }

  delete[] send_buf;
  delete[] firmware_data;
  inputFile.close(); // 关闭文件流

  return true;
}

void RTRNet::GetLidarInfo(ldlidar_ssl::LidarInfo* info, uint8_t address) {
  std::lock_guard<std::mutex> lg(mutex_lock6_);
  if(address == LIDAR_DEVICE_01) {
    *info = lidarInfo_01;
    // memcpy((uint8_t *)info, (uint8_t *)&lidarInfo_01, sizeof(lidarInfo_01));
  } 
  else if(address == LIDAR_DEVICE_02) {
    *info = lidarInfo_02;
    // memcpy((uint8_t *)info, (uint8_t *)&lidarInfo_02, sizeof(lidarInfo_02));
  }
}

void RTRNet::SetLidarInfo(ldlidar_ssl::LidarInfo* info, uint8_t address) {
  std::lock_guard<std::mutex> lg(mutex_lock6_);
  switch (info->ssl_type)
  {
    case SSL_20L:
      info->type_name = "SSL-20L";
      break;
    case SSL_20N:
      info->type_name = "SSL-20N";
      break;
    case LD07N:
      info->type_name = "LD07N";
      break;
    case SSL_20P:
      info->type_name = "SSL-20P";
      break;
    case SSL_20PL:
      info->type_name = "SSL-20PL";
      break;
    case SSL_20LB2:
      info->type_name = "SSL-20LB2";
      break;
    case SSL_20NB2:
      info->type_name = "SSL-20NB2";
      break;
    case LD07BH:
      info->type_name = "LD07BH";
      break;
    case SSL_20PT1:
      info->type_name = "SSL-20PT1";
      break;
    case SSL_20L2:
      info->type_name = "SSL-20L2";
      break;
    case SSL_20N2:
      info->type_name = "SSL-20N2";
      break;
		case SSL_20N3:
      info->type_name = "SSL-20N3";
      break;
    default:
      info->type_name = "ERROR";
      break;
  }

  if(address == LIDAR_DEVICE_01) {
    lidarInfo_01 = *info;
    //memcpy(&lidarInfo_01, info, sizeof(info));
    //std::cout << "[ldrobot] SetLidarInfo firmware_version: " << lidarInfo_01.firmware_version << " ssl_type:" << (int)lidarInfo_01.ssl_type << " device_address:" << (int)address << " " << lidarInfo_01.type_name << std::endl;     
  }
  else if(address == LIDAR_DEVICE_02) {
    lidarInfo_02 = *info;
    //memcpy(&lidarInfo_02, info, sizeof(info));
    //std::cout << "[ldrobot] SetLidarInfo firmware_version: " << lidarInfo_02.firmware_version << " ssl_type:" << (int)lidarInfo_02.ssl_type << " device_address:" << (int)address << " " << lidarInfo_02.type_name << std::endl;     
  }
}

void RTRNet::SetDistanceModule(uint8_t data) {
  
  distance_module = data;
}

uint8_t RTRNet::GetDistanceModule(void) {
  
  return distance_module;
}
void RTRNet::SetFilter(bool filter) {
  
  is_filter_ = filter;
}

bool RTRNet::GetFilter(void) {
  
  return is_filter_;
}

uint32_t RTRNet::GetVideoSize(uint8_t address)
{
  uint8_t index = ParseAddr2Index(address);
  return coe_u_[index] * coe_v_[index];
}

uint32_t RTRNet::GetVideowidth(uint8_t address)
{
  uint8_t index = ParseAddr2Index(address);
  return coe_u_[index];
}

uint32_t RTRNet::GetVideoHeight(uint8_t address)
{
  uint8_t index = ParseAddr2Index(address);
  return coe_v_[index];
}

bool RTRNet::GetPictureStart(uint8_t address, std::vector<std::vector<uint8_t>>& data)
{
  uint16_t width;
  uint16_t height;
  uint8_t index = ParseAddr2Index(address);
  width = coe_u_[index];
  height = coe_v_[index];

  if (width == 0 || height == 0)
    return false;

  // 指定缓存区和缓存标志,有效后开始缓存图像
  video_buffer_[index] = &data;
  coe_map_bit_[index].resize(height);

  return true;
}

bool RTRNet::GetPictureEnd(uint8_t address)
{
  uint8_t index = ParseAddr2Index(address);

  // 缓存图像完毕,清空缓存区和缓存标志
  video_buffer_[index] = NULL;
  coe_map_bit_[index].resize(0);

  return true;
}

uint16_t RTRNet::GetPictureStatus(uint8_t address)
{
  uint8_t index = ParseAddr2Index(address);
  uint16_t valid_rows = 0;
  uint16_t all_rows = coe_map_bit_[index].size();

  if((all_rows > 0) && (all_rows == coe_v_[index]))
  {
    for(uint16_t row = 0; row < all_rows; row++)
    {
      if(coe_map_bit_[index][row])
        valid_rows++;
    }
    
    if(valid_rows == all_rows)
      return 100;
    else
      return valid_rows * 100 / all_rows;
  }

  return false;
}

}

/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF
 * FILE ********/