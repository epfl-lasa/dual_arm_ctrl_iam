/**
 *
 * @file ObjectRos.cpp
 * @brief Handles the ROS communication between the robotic arms and the vision systems.
 *
 * @author [Michael Bombile] - michael.bombile@epfl.ch/micbombile@gmail.com
 * @author [Elise Jeandupeux] - elise.jeandupeux@gmail.com
 *
 * @website: lasa.epfl.ch
 * @copyright Copyright (C) 2021-2023 Learning Algorithms and Systems Laboratory, EPFL, Switzerland
 *
 * @details
 * This file is part of dual_arm_control.
 * This work was supported by the European Community's Horizon 2020 Research and Innovation
 * programme (call: H2020-ICT-09-2019-2020, RIA), grant agreement 871899 Impact-Aware Manipulation.
 * dual_arm_control is free software: you can redistribute it and/or modify  it under the terms
 * of the GNU General Public License as published by  the Free Software Foundation,
 * either version 3 of the License, or  (at your option) any later version.
 * dual_arm_control is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "ObjectRos.h"

ObjectRos::ObjectRos(ros::NodeHandle& nh, double frequency, std::string yamlROSFileName, std::string yamlCtrlFileName) :
    nh_(nh), ObjectState(frequency, yamlCtrlFileName) {

  try {
    std::string yamlPath = YamlTools::getYamlPath(yamlROSFileName, std::string(DUAL_ARM_ROS_INTERFACE));
    YAML::Node config = YAML::LoadFile(yamlPath)["object"];

    // ROS Subscribers
    std::string poseTopic = config["pose_topic"].as<std::string>();
    subPose_ =
        nh_.subscribe(poseTopic, 1, &ObjectRos::poseCallback, this, ros::TransportHints().reliable().tcpNoDelay());
  }
  catch (const YAML::Exception& e) {
    ROS_ERROR_STREAM("[ObjectRos] - Error loading YAML file: " << e.what());
  }
}

void ObjectRos::poseCallback(const geometry_msgs::Pose::ConstPtr& msg) {
  Eigen::Vector3f pos(msg->position.x, msg->position.y, msg->position.z);
  Eigen::Quaternionf quat(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
  // std::cout << "[ObjectRos] - Pos Callback: " << pos.transpose() << std::endl;

  setPose(pos, quat);
}
