/*
 * @Author: shijunhui shijunhui@ldrobot.com
 * @Date: 2025-05-21 20:00:19
 * @LastEditors: shijunhui shijunhui@ldrobot.com
 * @LastEditTime: 2025-05-22 22:16:07
 * @FilePath: /sdk_ssl20/ldlidar_driver/include/trnet.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/**
 * @file trnet.cpp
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
#ifndef _TR_NET_H
#define _TR_NET_H

#include "pointdata.h"

namespace ldlidar_ssl {


class TransData {
 public:
  TransData();
	~TransData();
	bool TransformSignlePoint(uint32_t* coe, uint8_t coe_size, 
	  uint16_t dist, int n,int center_kb, uint8_t confidence, Points2D& dst);
	bool TransformSignlePointSub(uint32_t* coe, uint8_t coe_size, 
	  uint16_t dist, int n,int center_kb, uint8_t confidence, Points2D& dst, bool transform_flag);
	bool TransformSignlePoint(uint32_t* coe, uint8_t coe_size, 
		uint16_t dist, int n,int center_kb, uint8_t confidence, Points2D& dst,uint8_t angle_offset);
	bool TransformSignlePointSub2(uint32_t* coe, uint8_t coe_size, 
		uint16_t dist, int n,int center_kb, uint8_t confidence, Points2D& dst, bool transform_flag);
};

}

#endif // _TR_NET_H

/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF
 * FILE ********/