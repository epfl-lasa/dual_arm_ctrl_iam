/**
 * 
 * @file DebugTool.h
 * @brief Publish objects and useful point for visualisation in RVIZ
 * 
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
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <ros/ros.h>
#include <vector>
#include <visualization_msgs/Marker.h>

#include "DualArmController.h"
#include "ObjectState.h"
#include "RobotState.h"
#include "yaml_tools.h"

class DebugTool {
public:
  DebugTool(std::string yamlFileName,
            std::shared_ptr<DualArmController> ctrl,
            std::shared_ptr<RobotState> robotRight,
            std::shared_ptr<RobotState> robotLeft,
            std::shared_ptr<ObjectState> object,
            ros::NodeHandle& nh);

  void sendMarkerPose();

private:
  std::shared_ptr<RobotState> robotRight_;
  std::shared_ptr<RobotState> robotLeft_;
  std::shared_ptr<ObjectState> object_;
  std::shared_ptr<DualArmController> ctrl_;

  ros::NodeHandle nh_;

  ros::Publisher pubObjectPose_;
  ros::Publisher pubObjectDesPose_;
  ros::Publisher pubGraspPointLeft_;
  ros::Publisher pubGraspPointRight_;
  ros::Publisher pubxtLeft_;
  ros::Publisher pubxtRight_;
  ros::Publisher pubEEPosLeft_;
  ros::Publisher pubEEPosRight_;
  ros::Publisher pubEEDesVelLeft_;
  ros::Publisher pubEEDesVelRight_;
  ros::Publisher pubDesVelImpactLeft_;
  ros::Publisher pubDesVelImpactRight_;
  ros::Publisher pubmodRadLeft_;
  ros::Publisher pubmodRadRight_;
  ros::Publisher pubContactState_;
  ros::Publisher pubWrenchLeft_;
  ros::Publisher pubWrenchRight_;
  ros::Publisher pubTiltingPointLeft_;
  ros::Publisher pubTiltingPointRight_;
  ros::Publisher pubTiltingAuxPointLeft_;
  ros::Publisher pubTiltingAuxPointRight_;
  ros::Publisher pubTiltingDesPoseLeft_;
  ros::Publisher pubTiltingDesPoseRight_;
  ros::Publisher pubTiltingAuxSidePointLeft_;
  ros::Publisher pubTiltingAuxSidePointRight_;
  ros::Publisher pubRegrabPointLeft_;
  ros::Publisher pubRegrabPointRight_;
  ros::Publisher pubRetractPointLeft_;
  ros::Publisher pubRetractPointRight_;

  void sendObjectPose();
  void sendObjectDesPose();
  void sendGraspPoints();
  void sendXtNormalPoints();
  void sendEEPoints();
  void sendEEDesVel();
  void sendImpactDir();
  void sendModActivations();
  void sendContactState();
  void sendDesWrenchInVel();

  void sendTiltPoints();
  void sendTiltAuxPoints();
  void sendTiltDesPose();
  void sendTiltAuxSidePoints();
  void sendObjectDesTiltPose();
  void sendRetractPoints();
  void sendDesRegrabPoints();
};
