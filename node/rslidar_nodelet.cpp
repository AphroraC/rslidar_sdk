/*********************************************************************************************************************
Copyright (c) 2020 RoboSense
All rights reserved

By downloading, copying, installing or using the software you agree to this
license. If you do not agree to this license, do not download, install, copy or
use the software.

License Agreement
For RoboSense LiDAR SDK Library
(3-clause BSD License)

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation and/or
other materials provided with the distribution.

3. Neither the names of the RoboSense, nor Suteng Innovation Technology, nor the
names of other contributors may be used to endorse or promote products derived
from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*********************************************************************************************************************/

#include "manager/node_manager.hpp"

#include <rs_driver/macro/version.hpp>
#include <signal.h>

#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>
#include <ros/package.h>
#include <ros/ros.h>

using namespace robosense::lidar;

namespace rslidar {

class RslidarNodelet : public nodelet::Nodelet {
public:
  RslidarNodelet() = default;
  virtual ~RslidarNodelet() = default;

private:
  virtual void onInit() {
    RS_TITLE << "********************************************************"
             << RS_REND;
    RS_TITLE << "**********                                    **********"
             << RS_REND;
    RS_TITLE << "**********    RSLidar_SDK Version: v" << RSLIDAR_VERSION_MAJOR
             << "." << RSLIDAR_VERSION_MINOR << "." << RSLIDAR_VERSION_PATCH
             << "     **********" << RS_REND;
    RS_TITLE << "**********                                    **********"
             << RS_REND;
    RS_TITLE << "********************************************************"
             << RS_REND;

    // ros::NodeHandle &nh = getNodeHandle();
    ros::NodeHandle &priv_nh = getPrivateNodeHandle();

    // 默认配置路径：包内 config/config.yaml
    std::string config_path;
    config_path = ros::package::getPath("rslidar_sdk");
    config_path += "/config/config.yaml";

    // 参数覆盖
    std::string path_param;
    priv_nh.param("config_path", path_param, std::string(""));
    if (!path_param.empty()) {
      config_path = path_param;
    }

    YAML::Node config;
    try {
      config = YAML::LoadFile(config_path);
      RS_INFO << "--------------------------------------------------------"
              << RS_REND;
      RS_INFO << "Config loaded from PATH:" << RS_REND;
      RS_INFO << config_path << RS_REND;
      RS_INFO << "--------------------------------------------------------"
              << RS_REND;
    } catch (...) {
      RS_ERROR << "The format of config file " << config_path
               << " is wrong. Please check (e.g. indentation)." << RS_REND;
      throw std::runtime_error("Failed to load rslidar config file.");
    }

    node_manager_ptr_ = std::make_shared<NodeManager>();
    node_manager_ptr_->init(config);
    node_manager_ptr_->start();

    RS_MSG << "RoboSense-LiDAR-Driver nodelet is running....." << RS_REND;
  }

  std::shared_ptr<NodeManager> node_manager_ptr_;
};

} // namespace rslidar

PLUGINLIB_EXPORT_CLASS(rslidar::RslidarNodelet, nodelet::Nodelet)
