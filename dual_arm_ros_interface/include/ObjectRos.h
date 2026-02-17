/**
 * 
 * @file ObjectRos.h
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

#pragma once

#include <Eigen/Dense>
#include <geometry_msgs/Pose.h>
#include <iostream>
#include <ros/ros.h>
#include <vector>

#include "ObjectState.h"

#include "yaml_tools.h"

class ObjectRos : public ObjectState {
public:
  ObjectRos(ros::NodeHandle& nh, double frequency, std::string yamlROSFileName, std::string yamlCtrlFileName);

private:
  void poseCallback(const geometry_msgs::Pose::ConstPtr& msg);

  std::vector<int> getSGFParam(const std::string& yamlFileName, const std::string& type);

  ros::NodeHandle nh_;
  ros::Subscriber subPose_;
};
