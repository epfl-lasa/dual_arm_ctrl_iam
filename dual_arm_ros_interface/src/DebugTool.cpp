/**
 *
 * @file DebugTool.cpp
 * @brief Publish objects and useful point for visualisation in RVIZ.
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

#include "DebugTool.h"

DebugTool::DebugTool(std::string yamlFileName,
                     std::shared_ptr<DualArmController> ctrl,
                     std::shared_ptr<RobotState> robotRight,
                     std::shared_ptr<RobotState> robotLeft,
                     std::shared_ptr<ObjectState> object,
                     ros::NodeHandle& nh) :
    ctrl_(ctrl), robotRight_(robotRight), robotLeft_(robotLeft), object_(object), nh_(nh) {
  try {
    // Load parameters from YAML file
    std::string yamlPath = YamlTools::getYamlPath(yamlFileName, std::string(DUAL_ARM_ROS_INTERFACE));
    YAML::Node config = YAML::LoadFile(yamlPath);

    // ROS Publishers
    std::string objVisTopic = YamlTools::loadYamlValue<std::string>(config, "object/pose");
    pubObjectPose_ = nh_.advertise<visualization_msgs::Marker>(objVisTopic, 10);

    std::string objDesVisTopic = YamlTools::loadYamlValue<std::string>(config, "object/des_pose");
    pubObjectDesPose_ = nh_.advertise<visualization_msgs::Marker>(objDesVisTopic, 10);

    std::string grapPointLeftTopic = YamlTools::loadYamlValue<std::string>(config, "object/grasp_point_left");
    pubGraspPointLeft_ = nh_.advertise<geometry_msgs::PointStamped>(grapPointLeftTopic, 10);
    std::string grapPointRightTopic = YamlTools::loadYamlValue<std::string>(config, "object/grasp_point_right");
    pubGraspPointRight_ = nh_.advertise<geometry_msgs::PointStamped>(grapPointRightTopic, 10);

    std::string xtLeftTopic = YamlTools::loadYamlValue<std::string>(config, "object/xt_left");
    pubxtLeft_ = nh_.advertise<geometry_msgs::PointStamped>(xtLeftTopic, 10);
    std::string xtRightTopic = YamlTools::loadYamlValue<std::string>(config, "object/xt_right");
    pubxtRight_ = nh_.advertise<geometry_msgs::PointStamped>(xtRightTopic, 10);

    std::string eeLeftTopic = YamlTools::loadYamlValue<std::string>(config, "ee/pose/robot_left");
    pubEEPosLeft_ = nh_.advertise<visualization_msgs::Marker>(eeLeftTopic, 10);
    std::string eeRightTopic = YamlTools::loadYamlValue<std::string>(config, "ee/pose/robot_right");
    pubEEPosRight_ = nh_.advertise<visualization_msgs::Marker>(eeRightTopic, 10);

    std::string eeDesVelLeftTopic = YamlTools::loadYamlValue<std::string>(config, "ee/des_vel/robot_left");
    pubEEDesVelLeft_ = nh_.advertise<visualization_msgs::Marker>(eeDesVelLeftTopic, 10);
    std::string eeDesVelRightTopic = YamlTools::loadYamlValue<std::string>(config, "ee/des_vel/robot_right");
    pubEEDesVelRight_ = nh_.advertise<visualization_msgs::Marker>(eeDesVelRightTopic, 10);

    std::string desVelImpactLeftTopic = YamlTools::loadYamlValue<std::string>(config, "ee/des_vel_impact/robot_left");
    pubDesVelImpactLeft_ = nh_.advertise<visualization_msgs::Marker>(desVelImpactLeftTopic, 10);
    std::string desVelImpactRightTopic = YamlTools::loadYamlValue<std::string>(config, "ee/des_vel_impact/robot_right");
    pubDesVelImpactRight_ = nh_.advertise<visualization_msgs::Marker>(desVelImpactRightTopic, 10);

    std::string modRadLeftTopic = YamlTools::loadYamlValue<std::string>(config, "modulation/radial/robot_left");
    pubmodRadLeft_ = nh_.advertise<visualization_msgs::Marker>(modRadLeftTopic, 10);
    std::string modRadLRightTopic = YamlTools::loadYamlValue<std::string>(config, "modulation/radial/robot_right");
    pubmodRadRight_ = nh_.advertise<visualization_msgs::Marker>(modRadLRightTopic, 10);

    std::string contactStateTopic = YamlTools::loadYamlValue<std::string>(config, "contact/state");
    pubContactState_ = nh_.advertise<visualization_msgs::Marker>(contactStateTopic, 10);

    std::string wrenchLeftTopic = YamlTools::loadYamlValue<std::string>(config, "ee/wrench/robot_left");
    pubWrenchLeft_ = nh_.advertise<visualization_msgs::Marker>(wrenchLeftTopic, 10);
    std::string wrenchRightTopic = YamlTools::loadYamlValue<std::string>(config, "ee/wrench/robot_right");
    pubWrenchRight_ = nh_.advertise<visualization_msgs::Marker>(wrenchRightTopic, 10);

    std::string tiltingPointLeftTopic = YamlTools::loadYamlValue<std::string>(config, "tilt/tiling_point/robot_left");
    pubTiltingPointLeft_ = nh_.advertise<visualization_msgs::Marker>(tiltingPointLeftTopic, 10);
    std::string tiltingPointRighTopic = YamlTools::loadYamlValue<std::string>(config, "tilt/tiling_point/robot_right");
    pubTiltingPointRight_ = nh_.advertise<visualization_msgs::Marker>(tiltingPointRighTopic, 10);

    std::string tiltingAuxPointLeftTopic =
        YamlTools::loadYamlValue<std::string>(config, "tilt/tiling_aux_point/robot_left");
    pubTiltingAuxPointLeft_ = nh_.advertise<visualization_msgs::Marker>(tiltingAuxPointLeftTopic, 10);
    std::string tiltingAuxPointRighTopic =
        YamlTools::loadYamlValue<std::string>(config, "tilt/tiling_aux_point/robot_right");
    pubTiltingAuxPointRight_ = nh_.advertise<visualization_msgs::Marker>(tiltingAuxPointRighTopic, 10);

    std::string tiltingAuxSidePointLeftTopic =
        YamlTools::loadYamlValue<std::string>(config, "tilt/tiling_aux_side_point/robot_left");
    pubTiltingAuxSidePointLeft_ = nh_.advertise<visualization_msgs::Marker>(tiltingAuxSidePointLeftTopic, 10);
    std::string tiltingAuxSidePointRighTopic =
        YamlTools::loadYamlValue<std::string>(config, "tilt/tiling_aux_side_point/robot_right");
    pubTiltingAuxSidePointRight_ = nh_.advertise<visualization_msgs::Marker>(tiltingAuxSidePointRighTopic, 10);

    std::string pubTiltingDesPoseLeftTopic =
        YamlTools::loadYamlValue<std::string>(config, "tilt/tilting_des_pose/robot_left");
    pubTiltingDesPoseLeft_ = nh_.advertise<visualization_msgs::Marker>(pubTiltingDesPoseLeftTopic, 10);
    std::string pubTiltingDesPoseRightTopic =
        YamlTools::loadYamlValue<std::string>(config, "tilt/tilting_des_pose/robot_right");
    pubTiltingDesPoseRight_ = nh_.advertise<visualization_msgs::Marker>(pubTiltingDesPoseRightTopic, 10);

    std::string pubRegrabPointLeftTopic =
        YamlTools::loadYamlValue<std::string>(config, "regrab/regrab_points/robot_left");
    pubRegrabPointLeft_ = nh_.advertise<visualization_msgs::Marker>(pubRegrabPointLeftTopic, 10);
    std::string pubRegrabPointRightTopic =
        YamlTools::loadYamlValue<std::string>(config, "regrab/regrab_points/robot_right");
    pubRegrabPointRight_ = nh_.advertise<visualization_msgs::Marker>(pubRegrabPointRightTopic, 10);

    std::string pubRetractPointLeftTopic =
        YamlTools::loadYamlValue<std::string>(config, "regrab/retract_points/robot_left");
    pubRetractPointLeft_ = nh_.advertise<visualization_msgs::Marker>(pubRetractPointLeftTopic, 10);
    std::string pubRetractPointRightTopic =
        YamlTools::loadYamlValue<std::string>(config, "regrab/retract_points/robot_right");
    pubRetractPointRight_ = nh_.advertise<visualization_msgs::Marker>(pubRetractPointRightTopic, 10);
  }
  catch (const YAML::Exception& e) {
    std::cerr << "[DebugTool] - Error loading YAML file: " << e.what() << std::endl;
  }
}

void DebugTool::sendMarkerPose() {

  // PREGRAB
  if (ctrl_->getState() == 1) {
    sendTiltPoints();
    sendTiltAuxPoints();
    sendTiltAuxSidePoints();
    sendTiltDesPose();
    sendObjectDesTiltPose();
    sendRetractPoints();
    sendDesRegrabPoints();
  } else {

    sendObjectDesPose();
    sendXtNormalPoints();
    sendImpactDir();
    sendModActivations();
    sendDesWrenchInVel();
  }
  sendObjectPose();
  sendGraspPoints();
  sendEEPoints();
  sendEEDesVel();
  sendContactState();
}

void DebugTool::sendObjectPose() {
  visualization_msgs::Marker objPose;
  objPose.header.frame_id = "world";
  objPose.header.stamp = ros::Time::now();
  objPose.ns = "object";
  objPose.id = 0;
  objPose.type = visualization_msgs::Marker::CUBE;
  // objPose.action = visualization_msgs::Marker::ADD;
  Eigen::Matrix4f worldToObj = object_->getWorldToObj();
  Eigen::Quaternionf quatObj(worldToObj.block<3, 3>(0, 0));
  Eigen::Vector3f objDim = object_->getobjectDim();
  objPose.pose.position.x = worldToObj(0, 3);
  objPose.pose.position.y = worldToObj(1, 3);
  objPose.pose.position.z = worldToObj(2, 3);
  objPose.pose.orientation.x = quatObj.x();
  objPose.pose.orientation.y = quatObj.y();
  objPose.pose.orientation.z = quatObj.z();
  objPose.pose.orientation.w = quatObj.w();
  objPose.scale.x = objDim[0];
  objPose.scale.y = objDim[1];
  objPose.scale.z = objDim[2];
  objPose.color.a = 0.5;
  objPose.color.r = 0.0;
  objPose.color.g = 1.0;
  objPose.color.b = 0.0;
  objPose.lifetime = ros::Duration(0.5);
  pubObjectPose_.publish(objPose);
}

void DebugTool::sendObjectDesPose() {
  visualization_msgs::Marker objPose;
  objPose.header.frame_id = "world";
  objPose.header.stamp = ros::Time::now();
  objPose.ns = "object_des";
  objPose.id = 0;
  objPose.type = visualization_msgs::Marker::CUBE;
  // objPose.action = visualization_msgs::Marker::ADD;
  Eigen::Matrix4f worldToObjDes = object_->getWorldToDesPose();
  Eigen::Quaternionf quatObj(worldToObjDes.block<3, 3>(0, 0));
  Eigen::Vector3f objDim = object_->getobjectDim();
  objPose.pose.position.x = worldToObjDes(0, 3);
  objPose.pose.position.y = worldToObjDes(1, 3);
  objPose.pose.position.z = worldToObjDes(2, 3);
  objPose.pose.orientation.x = quatObj.x();
  objPose.pose.orientation.y = quatObj.y();
  objPose.pose.orientation.z = quatObj.z();
  objPose.pose.orientation.w = quatObj.w();
  objPose.scale.x = objDim[0];
  objPose.scale.y = objDim[1];
  objPose.scale.z = objDim[2];
  objPose.color.a = 0.2;
  objPose.color.r = 0.0;
  objPose.color.g = 1.0;
  objPose.color.b = 0.5;
  objPose.lifetime = ros::Duration(0.5);
  pubObjectDesPose_.publish(objPose);
}

void DebugTool::sendGraspPoints() {
  std::array<Eigen::Matrix4f, ObjectState::NB_GRASP_POSE> graspPose = object_->getWorldToGraspPose();
  for (int i = 0; i < ObjectState::NB_GRASP_POSE; i++) {
    geometry_msgs::PointStamped graspPoint;
    graspPoint.header.frame_id = "world";
    graspPoint.header.stamp = ros::Time::now();
    graspPoint.point.x = graspPose[i](0, 3);
    graspPoint.point.y = graspPose[i](1, 3);
    graspPoint.point.z = graspPose[i](2, 3);
    if (i == ObjectState::LEFT) {
      pubGraspPointLeft_.publish(graspPoint);
    } else {
      pubGraspPointRight_.publish(graspPoint);
    }
  }
}

void DebugTool::sendXtNormalPoints() {
  std::array<Eigen::Vector3f, DualArmController::NB_ROBOTS> xtNormal = ctrl_->getXtNormal();
  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    geometry_msgs::PointStamped xtPoint;
    xtPoint.header.frame_id = "world";
    xtPoint.header.stamp = ros::Time::now();
    xtPoint.point.x = xtNormal[i](0);
    xtPoint.point.y = xtNormal[i](1);
    xtPoint.point.z = xtNormal[i](2);
    if (i == DualArmController::LEFT) {
      pubxtLeft_.publish(xtPoint);
    } else {
      pubxtRight_.publish(xtPoint);
    }
  }
}

void DebugTool::sendEEPoints() {
  Eigen::Matrix4f eeRight = robotRight_->getWorldToEE();
  Eigen::Matrix4f eeLeft = robotLeft_->getWorldToEE();
  Eigen::Vector3f objDim = object_->getobjectDim();

  visualization_msgs::Marker eePointRight;
  eePointRight.header.frame_id = "world";
  eePointRight.header.stamp = ros::Time::now();
  eePointRight.ns = "ee_pose_right";
  eePointRight.id = 0;
  eePointRight.type = visualization_msgs::Marker::CYLINDER;
  // objPose.action = visualization_msgs::Marker::ADD;
  Eigen::Quaternionf quatEERight(eeRight.block<3, 3>(0, 0));
  eePointRight.pose.position.x = eeRight(0, 3);
  eePointRight.pose.position.y = eeRight(1, 3);
  eePointRight.pose.position.z = eeRight(2, 3);
  eePointRight.pose.orientation.x = quatEERight.x();
  eePointRight.pose.orientation.y = quatEERight.y();
  eePointRight.pose.orientation.z = quatEERight.z();
  eePointRight.pose.orientation.w = quatEERight.w();
  eePointRight.scale.x = objDim[0] / 3;
  eePointRight.scale.y = objDim[1] / 3;
  eePointRight.scale.z = objDim[2] / 3;
  eePointRight.color.a = 1.0;
  eePointRight.color.r = 0.0;
  eePointRight.color.g = 0.0;
  eePointRight.color.b = 1.0;
  eePointRight.lifetime = ros::Duration(0.5);
  pubEEPosRight_.publish(eePointRight);

  visualization_msgs::Marker eePointLeft;
  eePointLeft.header.frame_id = "world";
  eePointLeft.header.stamp = ros::Time::now();
  eePointLeft.ns = "ee_pose_left";
  eePointLeft.id = 0;
  eePointLeft.type = visualization_msgs::Marker::CYLINDER;
  // objPose.action = visualization_msgs::Marker::ADD;
  Eigen::Quaternionf quatEELeft(eeLeft.block<3, 3>(0, 0));
  eePointLeft.pose.position.x = eeLeft(0, 3);
  eePointLeft.pose.position.y = eeLeft(1, 3);
  eePointLeft.pose.position.z = eeLeft(2, 3);
  eePointLeft.pose.orientation.x = quatEELeft.x();
  eePointLeft.pose.orientation.y = quatEELeft.y();
  eePointLeft.pose.orientation.z = quatEELeft.z();
  eePointLeft.pose.orientation.w = quatEELeft.w();
  eePointLeft.scale.x = objDim[0] / 3;
  eePointLeft.scale.y = objDim[1] / 3;
  eePointLeft.scale.z = objDim[2] / 3;
  eePointLeft.color.a = 1.0;
  eePointLeft.color.r = 0.0;
  eePointLeft.color.g = 0.0;
  eePointLeft.color.b = 1.0;
  eePointLeft.lifetime = ros::Duration(0.5);
  pubEEPosLeft_.publish(eePointLeft);
}

void DebugTool::sendEEDesVel() {
  std::array<Eigen::Matrix<float, 6, 1>, DualArmController::NB_ROBOTS> desEEVel = ctrl_->getVelDesEE();
  //   desEEVel[DualArmController::LEFT] = desEEVel[DualArmController::LEFT].normalized();
  //   desEEVel[DualArmController::RIGHT] = desEEVel[DualArmController::RIGHT].normalized();
  float scale_factor = 1.0;
  Eigen::Matrix4f eeRight = robotRight_->getWorldToEE();
  Eigen::Matrix4f eeLeft = robotLeft_->getWorldToEE();

  visualization_msgs::Marker eeDesVelLeft;
  eeDesVelLeft.header.stamp = ros::Time::now();
  eeDesVelLeft.header.frame_id = "world";
  eeDesVelLeft.ns = "ee_des_vel_left";
  eeDesVelLeft.id = 0;
  eeDesVelLeft.type = visualization_msgs::Marker::ARROW;
  //   eeDesVelLeft.action = visualization_msgs::Marker::ADD;
  // Start point of the arrow
  geometry_msgs::Point p1Left;
  p1Left.x = eeLeft(0, 3);
  p1Left.y = eeLeft(1, 3);
  p1Left.z = eeLeft(2, 3);
  // End point of the arrow (scaled by scale_factor)
  geometry_msgs::Point p2Left;
  p2Left.x = eeLeft(0, 3) + scale_factor * desEEVel[DualArmController::LEFT](0);
  p2Left.y = eeLeft(1, 3) + scale_factor * desEEVel[DualArmController::LEFT](1);
  p2Left.z = eeLeft(2, 3) + scale_factor * desEEVel[DualArmController::LEFT](2);
  eeDesVelLeft.points.push_back(p1Left);
  eeDesVelLeft.points.push_back(p2Left);
  // Arrow scale (thickness and arrowhead size)
  eeDesVelLeft.scale.x = 0.025;// Shaft diameter
  eeDesVelLeft.scale.y = 0.05; // Head diameter
  eeDesVelLeft.scale.z = 0.05; // Head length
  // Color (Red)
  eeDesVelLeft.color.r = 1.0;
  eeDesVelLeft.color.g = 0.0;
  eeDesVelLeft.color.b = 0.0;
  eeDesVelLeft.color.a = 1.0;
  eeDesVelLeft.lifetime = ros::Duration(0.5);
  pubEEDesVelLeft_.publish(eeDesVelLeft);

  visualization_msgs::Marker eeDesVelRight;
  eeDesVelRight.header.stamp = ros::Time::now();
  eeDesVelRight.header.frame_id = "world";
  eeDesVelRight.ns = "ee_des_vel_right";
  eeDesVelRight.id = 0;
  eeDesVelRight.type = visualization_msgs::Marker::ARROW;
  //   eeDesVelLeft.action = visualization_msgs::Marker::ADD;
  // Start point of the arrow
  geometry_msgs::Point p1Right;
  p1Right.x = eeRight(0, 3);
  p1Right.y = eeRight(1, 3);
  p1Right.z = eeRight(2, 3);
  // End point of the arrow (scaled by scale_factor)
  geometry_msgs::Point p2Right;
  p2Right.x = eeRight(0, 3) + scale_factor * desEEVel[DualArmController::RIGHT](0);
  p2Right.y = eeRight(1, 3) + scale_factor * desEEVel[DualArmController::RIGHT](1);
  p2Right.z = eeRight(2, 3) + scale_factor * desEEVel[DualArmController::RIGHT](2);
  eeDesVelRight.points.push_back(p1Right);
  eeDesVelRight.points.push_back(p2Right);
  // Arrow scale (thickness and arrowhead size)
  eeDesVelRight.scale.x = 0.025;// Shaft diameter
  eeDesVelRight.scale.y = 0.05; // Head diameter
  eeDesVelRight.scale.z = 0.05; // Head length
  // Color (Red)
  eeDesVelRight.color.r = 1.0;
  eeDesVelRight.color.g = 0.0;
  eeDesVelRight.color.b = 0.0;
  eeDesVelRight.color.a = 1.0;
  eeDesVelRight.lifetime = ros::Duration(0.5);
  pubEEDesVelRight_.publish(eeDesVelRight);
}

void DebugTool::sendImpactDir() {
  std::array<Eigen::Vector3f, DualArmController::NB_ROBOTS> desVelImpact = ctrl_->getDesVelImpact();
  std::array<Eigen::Matrix4f, ObjectState::NB_GRASP_POSE> graspPose = object_->getWorldToGraspPose();
  float scaleFactor = 1.0;

  visualization_msgs::Marker impactDirLeft;
  impactDirLeft.header.stamp = ros::Time::now();
  impactDirLeft.header.frame_id = "world";
  impactDirLeft.ns = "impact_dir_left";
  impactDirLeft.id = 0;
  impactDirLeft.type = visualization_msgs::Marker::ARROW;
  //   eeDesVelLeft.action = visualization_msgs::Marker::ADD;
  // Start point of the arrow
  geometry_msgs::Point p1Left;
  p1Left.x = graspPose[DualArmController::LEFT](0, 3) - scaleFactor * desVelImpact[DualArmController::LEFT](0);
  p1Left.y = graspPose[DualArmController::LEFT](1, 3) - scaleFactor * desVelImpact[DualArmController::LEFT](1);
  p1Left.z = graspPose[DualArmController::LEFT](2, 3) - scaleFactor * desVelImpact[DualArmController::LEFT](2);
  // End point of the arrow (scaled by scale_factor)
  geometry_msgs::Point p2Left;
  p2Left.x = graspPose[DualArmController::LEFT](0, 3);
  p2Left.y = graspPose[DualArmController::LEFT](1, 3);
  p2Left.z = graspPose[DualArmController::LEFT](2, 3);
  impactDirLeft.points.push_back(p1Left);
  impactDirLeft.points.push_back(p2Left);
  // Arrow scale (thickness and arrowhead size)
  impactDirLeft.scale.x = 0.025;// Shaft diameter
  impactDirLeft.scale.y = 0.05; // Head diameter
  impactDirLeft.scale.z = 0.05; // Head length
  // Color (Red)
  impactDirLeft.color.r = 1.0;
  impactDirLeft.color.g = 0.0;
  impactDirLeft.color.b = 1.0;
  impactDirLeft.color.a = 1.0;
  impactDirLeft.lifetime = ros::Duration(0.5);
  pubDesVelImpactLeft_.publish(impactDirLeft);

  visualization_msgs::Marker impactDirRight;
  impactDirRight.header.stamp = ros::Time::now();
  impactDirRight.header.frame_id = "world";
  impactDirRight.ns = "impact_dir_left";
  impactDirRight.id = 0;
  impactDirRight.type = visualization_msgs::Marker::ARROW;
  //   eeDesVelLeft.action = visualization_msgs::Marker::ADD;
  // Start point of the arrow
  geometry_msgs::Point p1Right;
  p1Right.x = graspPose[DualArmController::RIGHT](0, 3) - scaleFactor * desVelImpact[DualArmController::RIGHT](0);
  p1Right.y = graspPose[DualArmController::RIGHT](1, 3) - scaleFactor * desVelImpact[DualArmController::RIGHT](1);
  p1Right.z = graspPose[DualArmController::RIGHT](2, 3) - scaleFactor * desVelImpact[DualArmController::RIGHT](2);
  // End point of the arrow (scaled by scale_factor)
  geometry_msgs::Point p2Right;
  p2Right.x = graspPose[DualArmController::RIGHT](0, 3);
  p2Right.y = graspPose[DualArmController::RIGHT](1, 3);
  p2Right.z = graspPose[DualArmController::RIGHT](2, 3);
  impactDirRight.points.push_back(p1Right);
  impactDirRight.points.push_back(p2Right);
  // Arrow scale (thickness and arrowhead size)
  impactDirRight.scale.x = 0.025;// Shaft diameter
  impactDirRight.scale.y = 0.05; // Head diameter
  impactDirRight.scale.z = 0.05; // Head length
  // Color (Red)
  impactDirRight.color.r = 1.0;
  impactDirRight.color.g = 0.0;
  impactDirRight.color.b = 1.0;
  impactDirRight.color.a = 1.0;
  impactDirRight.lifetime = ros::Duration(0.5);
  pubDesVelImpactRight_.publish(impactDirRight);
}

void DebugTool::sendModActivations() {
  std::array<Eigen::Vector3f, DualArmController::NB_ROBOTS> centerRad = ctrl_->getXtRadialRobot();
  float scale = ctrl_->getDeltaModulationRobot()[0];

  visualization_msgs::Marker modRadLeft;
  modRadLeft.header.frame_id = "world";
  modRadLeft.header.stamp = ros::Time::now();
  modRadLeft.ns = "mod_act_radial_left";
  modRadLeft.id = 0;
  modRadLeft.type = visualization_msgs::Marker::SPHERE;
  // objPose.action = visualization_msgs::Marker::ADD;
  modRadLeft.pose.position.x = centerRad[0](0);
  modRadLeft.pose.position.y = centerRad[0](1);
  modRadLeft.pose.position.z = centerRad[0](2);
  modRadLeft.scale.x = 2 * scale;
  modRadLeft.scale.y = 2 * scale;
  modRadLeft.scale.z = 2 * scale;
  modRadLeft.color.a = 0.5;
  modRadLeft.color.r = 0.0;
  modRadLeft.color.g = 1.0;
  modRadLeft.color.b = 0.0;
  modRadLeft.lifetime = ros::Duration(0.5);
  pubmodRadLeft_.publish(modRadLeft);

  visualization_msgs::Marker modRadRight;
  modRadRight.header.frame_id = "world";
  modRadRight.header.stamp = ros::Time::now();
  modRadRight.ns = "mod_act_radial_right";
  modRadRight.id = 0;
  modRadRight.type = visualization_msgs::Marker::SPHERE;
  // objPose.action = visualization_msgs::Marker::ADD;
  modRadRight.pose.position.x = centerRad[1](0);
  modRadRight.pose.position.y = centerRad[1](1);
  modRadRight.pose.position.z = centerRad[1](2);
  modRadRight.scale.x = 2 * scale;
  modRadRight.scale.y = 2 * scale;
  modRadRight.scale.z = 2 * scale;
  modRadRight.color.a = 0.5;
  modRadRight.color.r = 0.0;
  modRadRight.color.g = 1.0;
  modRadRight.color.b = 0.0;
  modRadRight.lifetime = ros::Duration(0.5);
  pubmodRadRight_.publish(modRadRight);
}

void DebugTool::sendContactState() {
  visualization_msgs::Marker marker;
  marker.header.stamp = ros::Time::now();
  marker.header.frame_id = "world";
  marker.ns = "contact_state";
  marker.id = 0;
  marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  //   marker.action = visualization_msgs::Marker::ADD;

  // Position of the text
  Eigen::Matrix4f worldToObj = object_->getWorldToObj();
  marker.pose.position.x = worldToObj(0, 3);
  marker.pose.position.y = worldToObj(1, 3);
  marker.pose.position.z = worldToObj(2, 3) + 0.2;

  // Text content
  marker.text = "CONTACT";

  // Scale (text size)
  marker.scale.z = 0.05;// Height of the text in meters

  // Color (White)
  marker.color.r = 1.0;
  marker.color.g = 0.0;
  marker.color.b = 0.0;

  if (ctrl_->getIsContact()) {
    marker.color.a = 1.0;
  } else {
    marker.color.a = 0.0;
  }
  marker.lifetime = ros::Duration(0.5);
  pubContactState_.publish(marker);
}

void DebugTool::sendDesWrenchInVel() {
  std::array<Eigen::Vector3f, DualArmController::NB_ROBOTS> desWrenchInVel =
      ctrl_->getAppliedLinForceInVelSpaceDualCtrl();
  std::array<Eigen::Matrix4f, ObjectState::NB_GRASP_POSE> graspPose = object_->getWorldToGraspPose();
  float scaleFactor = 1.0;

  visualization_msgs::Marker wrenchMsgLeft;
  wrenchMsgLeft.header.stamp = ros::Time::now();
  wrenchMsgLeft.header.frame_id = "world";
  wrenchMsgLeft.ns = "wrench_des_left";
  wrenchMsgLeft.id = 0;
  wrenchMsgLeft.type = visualization_msgs::Marker::ARROW;
  //   eeDesVelLeft.action = visualization_msgs::Marker::ADD;
  // Start point of the arrow
  geometry_msgs::Point p1Left;
  p1Left.x = graspPose[DualArmController::LEFT](0, 3) - scaleFactor * desWrenchInVel[DualArmController::LEFT](0);
  p1Left.y = graspPose[DualArmController::LEFT](1, 3) - scaleFactor * desWrenchInVel[DualArmController::LEFT](1);
  p1Left.z = graspPose[DualArmController::LEFT](2, 3) - scaleFactor * desWrenchInVel[DualArmController::LEFT](2);
  // End point of the arrow (scaled by scale_factor)
  geometry_msgs::Point p2Left;
  p2Left.x = graspPose[DualArmController::LEFT](0, 3);
  p2Left.y = graspPose[DualArmController::LEFT](1, 3);
  p2Left.z = graspPose[DualArmController::LEFT](2, 3);
  wrenchMsgLeft.points.push_back(p1Left);
  wrenchMsgLeft.points.push_back(p2Left);
  // Arrow scale (thickness and arrowhead size)
  wrenchMsgLeft.scale.x = 0.025;// Shaft diameter
  wrenchMsgLeft.scale.y = 0.05; // Head diameter
  wrenchMsgLeft.scale.z = 0.05; // Head length
  // Color (Red)
  wrenchMsgLeft.color.r = 0.5;
  wrenchMsgLeft.color.g = 0.0;
  wrenchMsgLeft.color.b = 0.0;
  wrenchMsgLeft.color.a = 0.5;
  wrenchMsgLeft.lifetime = ros::Duration(0.5);
  pubWrenchLeft_.publish(wrenchMsgLeft);

  visualization_msgs::Marker wrenchMsgRight;
  wrenchMsgRight.header.stamp = ros::Time::now();
  wrenchMsgRight.header.frame_id = "world";
  wrenchMsgRight.ns = "wrench_des_right";
  wrenchMsgRight.id = 0;
  wrenchMsgRight.type = visualization_msgs::Marker::ARROW;
  //   eeDesVelLeft.action = visualization_msgs::Marker::ADD;
  // Start point of the arrow
  geometry_msgs::Point p1Right;
  p1Right.x = graspPose[DualArmController::RIGHT](0, 3) - scaleFactor * desWrenchInVel[DualArmController::RIGHT](0);
  p1Right.y = graspPose[DualArmController::RIGHT](1, 3) - scaleFactor * desWrenchInVel[DualArmController::RIGHT](1);
  p1Right.z = graspPose[DualArmController::RIGHT](2, 3) - scaleFactor * desWrenchInVel[DualArmController::RIGHT](2);
  // End point of the arrow (scaled by scale_factor)
  geometry_msgs::Point p2Right;
  p2Right.x = graspPose[DualArmController::RIGHT](0, 3);
  p2Right.y = graspPose[DualArmController::RIGHT](1, 3);
  p2Right.z = graspPose[DualArmController::RIGHT](2, 3);
  wrenchMsgRight.points.push_back(p1Right);
  wrenchMsgRight.points.push_back(p2Right);
  // Arrow scale (thickness and arrowhead size)
  wrenchMsgRight.scale.x = 0.025;// Shaft diameter
  wrenchMsgRight.scale.y = 0.05; // Head diameter
  wrenchMsgRight.scale.z = 0.05; // Head length
  // Color (Red)
  wrenchMsgRight.color.r = 0.5;
  wrenchMsgRight.color.g = 0.0;
  wrenchMsgRight.color.b = 0.0;
  wrenchMsgRight.color.a = 0.5;
  wrenchMsgRight.lifetime = ros::Duration(0.5);
  pubWrenchRight_.publish(wrenchMsgRight);
}

void DebugTool::sendTiltPoints() {
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> objTiltingPoints = ctrl_->getWorldToPregrabTiltPoint();
  Eigen::Vector3f objDim = object_->getobjectDim();

  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    visualization_msgs::Marker tiltPoint;
    tiltPoint.header.frame_id = "world";
    tiltPoint.header.stamp = ros::Time::now();
    tiltPoint.id = 0;
    tiltPoint.type = visualization_msgs::Marker::CYLINDER;
    // objPose.action = visualization_msgs::Marker::ADD;
    Eigen::Quaternionf oriTiltPoint(objTiltingPoints[i].block<3, 3>(0, 0));
    tiltPoint.pose.position.x = objTiltingPoints[i](0, 3);
    tiltPoint.pose.position.y = objTiltingPoints[i](1, 3);
    tiltPoint.pose.position.z = objTiltingPoints[i](2, 3);
    tiltPoint.pose.orientation.x = oriTiltPoint.x();
    tiltPoint.pose.orientation.y = oriTiltPoint.y();
    tiltPoint.pose.orientation.z = oriTiltPoint.z();
    tiltPoint.pose.orientation.w = oriTiltPoint.w();
    tiltPoint.scale.x = objDim[0] / 3;
    tiltPoint.scale.y = objDim[1] / 3;
    tiltPoint.scale.z = objDim[2] / 3;
    tiltPoint.color.a = 0.5;
    tiltPoint.color.r = 255 / 255.0;
    tiltPoint.color.g = 213 / 255.0;
    tiltPoint.color.b = 0.0;
    tiltPoint.lifetime = ros::Duration(0.5);
    if (i == DualArmController::LEFT) {
      tiltPoint.ns = "ObjTiltPointLeft";
      pubTiltingPointLeft_.publish(tiltPoint);
    } else {
      tiltPoint.ns = "ObjTiltPointRight";
      pubTiltingPointRight_.publish(tiltPoint);
    }
  }
}

void DebugTool::sendTiltAuxPoints() {
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> objTiltingAuxPoints =
      ctrl_->getWorldToPregrabTiltAuxPoint();
  Eigen::Vector3f objDim = object_->getobjectDim();

  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    visualization_msgs::Marker tiltPoint;
    tiltPoint.header.frame_id = "world";
    tiltPoint.header.stamp = ros::Time::now();
    tiltPoint.id = 0;
    tiltPoint.type = visualization_msgs::Marker::CYLINDER;
    // objPose.action = visualization_msgs::Marker::ADD;
    Eigen::Quaternionf oriTiltPoint(objTiltingAuxPoints[i].block<3, 3>(0, 0));
    tiltPoint.pose.position.x = objTiltingAuxPoints[i](0, 3);
    tiltPoint.pose.position.y = objTiltingAuxPoints[i](1, 3);
    tiltPoint.pose.position.z = objTiltingAuxPoints[i](2, 3);
    tiltPoint.pose.orientation.x = oriTiltPoint.x();
    tiltPoint.pose.orientation.y = oriTiltPoint.y();
    tiltPoint.pose.orientation.z = oriTiltPoint.z();
    tiltPoint.pose.orientation.w = oriTiltPoint.w();
    tiltPoint.scale.x = objDim[0] / 3;
    tiltPoint.scale.y = objDim[1] / 3;
    tiltPoint.scale.z = objDim[2] / 3;
    tiltPoint.color.a = 0.5;
    tiltPoint.color.r = 255 / 255.0;
    tiltPoint.color.g = 140 / 255.0;
    tiltPoint.color.b = 0.0;
    tiltPoint.lifetime = ros::Duration(0.5);
    if (i == DualArmController::LEFT) {
      tiltPoint.ns = "ObjTiltAuxPointLeft";
      pubTiltingAuxPointLeft_.publish(tiltPoint);
    } else {
      tiltPoint.ns = "ObjTiltAuxPointRight";
      pubTiltingAuxPointRight_.publish(tiltPoint);
    }
  }
}

void DebugTool::sendTiltAuxSidePoints() {
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> objTiltingAuxSidePoints =
      ctrl_->getWorldToPregrabTiltAuxSidePoint();
  Eigen::Vector3f objDim = object_->getobjectDim();

  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    visualization_msgs::Marker tiltPoint;
    tiltPoint.header.frame_id = "world";
    tiltPoint.header.stamp = ros::Time::now();
    tiltPoint.id = 0;
    tiltPoint.type = visualization_msgs::Marker::CYLINDER;
    // objPose.action = visualization_msgs::Marker::ADD;
    Eigen::Quaternionf oriTiltPoint(objTiltingAuxSidePoints[i].block<3, 3>(0, 0));
    tiltPoint.pose.position.x = objTiltingAuxSidePoints[i](0, 3);
    tiltPoint.pose.position.y = objTiltingAuxSidePoints[i](1, 3);
    tiltPoint.pose.position.z = objTiltingAuxSidePoints[i](2, 3);
    tiltPoint.pose.orientation.x = oriTiltPoint.x();
    tiltPoint.pose.orientation.y = oriTiltPoint.y();
    tiltPoint.pose.orientation.z = oriTiltPoint.z();
    tiltPoint.pose.orientation.w = oriTiltPoint.w();
    tiltPoint.scale.x = objDim[0] / 3;
    tiltPoint.scale.y = objDim[1] / 3;
    tiltPoint.scale.z = objDim[2] / 3;
    tiltPoint.color.a = 0.5;
    tiltPoint.color.r = 255 / 255.0;
    tiltPoint.color.g = 120 / 255.0;
    tiltPoint.color.b = 0.0;
    tiltPoint.lifetime = ros::Duration(0.5);
    if (i == DualArmController::LEFT) {
      tiltPoint.ns = "ObjTiltAuxPointLeft";
      pubTiltingAuxSidePointLeft_.publish(tiltPoint);
    } else {
      tiltPoint.ns = "ObjTiltAuxPointRight";
      pubTiltingAuxSidePointRight_.publish(tiltPoint);
    }
  }
}

void DebugTool::sendTiltDesPose() {
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> objTiltingDesPose = ctrl_->getDesPose();
  Eigen::Vector3f objDim = object_->getobjectDim();

  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    visualization_msgs::Marker tiltPoint;
    tiltPoint.header.frame_id = "world";
    tiltPoint.header.stamp = ros::Time::now();
    tiltPoint.id = 0;
    tiltPoint.type = visualization_msgs::Marker::CYLINDER;
    // objPose.action = visualization_msgs::Marker::ADD;
    Eigen::Quaternionf oriTiltPoint(objTiltingDesPose[i].block<3, 3>(0, 0));
    tiltPoint.pose.position.x = objTiltingDesPose[i](0, 3);
    tiltPoint.pose.position.y = objTiltingDesPose[i](1, 3);
    tiltPoint.pose.position.z = objTiltingDesPose[i](2, 3);
    tiltPoint.pose.orientation.x = oriTiltPoint.x();
    tiltPoint.pose.orientation.y = oriTiltPoint.y();
    tiltPoint.pose.orientation.z = oriTiltPoint.z();
    tiltPoint.pose.orientation.w = oriTiltPoint.w();
    tiltPoint.scale.x = objDim[0] / 3;
    tiltPoint.scale.y = objDim[1] / 3;
    tiltPoint.scale.z = objDim[2] / 3;
    tiltPoint.color.a = 1.0;
    tiltPoint.color.r = 255 / 255.0;
    tiltPoint.color.g = 130 / 255.0;
    tiltPoint.color.b = 0.0;
    tiltPoint.lifetime = ros::Duration(0.5);
    if (i == DualArmController::LEFT) {
      tiltPoint.ns = "ObjTiltDesPoseLeft";
      pubTiltingDesPoseLeft_.publish(tiltPoint);
    } else {
      tiltPoint.ns = "ObjTiltDesPoseRight";
      pubTiltingDesPoseRight_.publish(tiltPoint);
    }
  }
}

void DebugTool::sendObjectDesTiltPose() {
  visualization_msgs::Marker objPose;
  objPose.header.frame_id = "world";
  objPose.header.stamp = ros::Time::now();
  objPose.ns = "object_des";
  objPose.id = 0;
  objPose.type = visualization_msgs::Marker::CUBE;
  // objPose.action = visualization_msgs::Marker::ADD;
  Eigen::Matrix4f worldToTiltFrame = ctrl_->getWorldToTiltFrame();
  Eigen::Vector3f objDim = object_->getobjectDim();
  float desTheta = ctrl_->getDesTiltAngle();
  Eigen::Vector3f tiltPoint = worldToTiltFrame.block<3, 1>(0, 3) - Eigen::Vector3f(objDim[0] / 2.0, 0, objDim[2] / 2.0);
  Eigen::Matrix3f rotTheta = Eigen::AngleAxisf(desTheta, Eigen::Vector3f::UnitY()).toRotationMatrix();
  Eigen::Vector3f comTilted = tiltPoint + rotTheta * Eigen::Vector3f(objDim[0] / 2.0, 0, objDim[2] / 2.0);

  Eigen::Quaternionf quatObj(rotTheta);

  objPose.pose.position.x = comTilted[0];
  objPose.pose.position.y = comTilted[1];
  objPose.pose.position.z = comTilted[2];
  objPose.pose.orientation.x = quatObj.x();
  objPose.pose.orientation.y = quatObj.y();
  objPose.pose.orientation.z = quatObj.z();
  objPose.pose.orientation.w = quatObj.w();
  objPose.scale.x = objDim[0];
  objPose.scale.y = objDim[1];
  objPose.scale.z = objDim[2];
  objPose.color.a = 0.2;
  objPose.color.r = 0.0;
  objPose.color.g = 1.0;
  objPose.color.b = 0.5;
  objPose.lifetime = ros::Duration(0.5);
  pubObjectDesPose_.publish(objPose);
}

void DebugTool::sendDesRegrabPoints() {
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> regrabPoints = ctrl_->getRegrabPose();
  Eigen::Vector3f objDim = object_->getobjectDim();

  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    visualization_msgs::Marker regrabPoint;
    regrabPoint.header.frame_id = "world";
    regrabPoint.header.stamp = ros::Time::now();
    regrabPoint.id = 0;
    regrabPoint.type = visualization_msgs::Marker::CYLINDER;
    // objPose.action = visualization_msgs::Marker::ADD;
    Eigen::Quaternionf oriRegrabPoint(regrabPoints[i].block<3, 3>(0, 0));
    regrabPoint.pose.position.x = regrabPoints[i](0, 3);
    regrabPoint.pose.position.y = regrabPoints[i](1, 3);
    regrabPoint.pose.position.z = regrabPoints[i](2, 3);
    regrabPoint.pose.orientation.x = oriRegrabPoint.x();
    regrabPoint.pose.orientation.y = oriRegrabPoint.y();
    regrabPoint.pose.orientation.z = oriRegrabPoint.z();
    regrabPoint.pose.orientation.w = oriRegrabPoint.w();
    regrabPoint.scale.x = objDim[0] / 3;
    regrabPoint.scale.y = objDim[1] / 3;
    regrabPoint.scale.z = objDim[2] / 3;
    regrabPoint.color.a = 0.5;
    regrabPoint.color.b = 255 / 255.0;
    regrabPoint.color.g = 120 / 255.0;
    regrabPoint.color.r = 0.0;
    regrabPoint.lifetime = ros::Duration(0.5);
    if (i == DualArmController::LEFT) {
      regrabPoint.ns = "regrabPointLeft";
      pubRegrabPointLeft_.publish(regrabPoint);
    } else {
      regrabPoint.ns = "regrabPointRight";
      pubRegrabPointRight_.publish(regrabPoint);
    }
  }
}

void DebugTool::sendRetractPoints() {
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> regrabPoints = ctrl_->getRetractPose();
  Eigen::Vector3f objDim = object_->getobjectDim();

  for (int i = 0; i < DualArmController::NB_ROBOTS; i++) {
    visualization_msgs::Marker retractPoint;
    retractPoint.header.frame_id = "world";
    retractPoint.header.stamp = ros::Time::now();
    retractPoint.id = 0;
    retractPoint.type = visualization_msgs::Marker::CYLINDER;
    // objPose.action = visualization_msgs::Marker::ADD;
    Eigen::Quaternionf oriRetractPoint(regrabPoints[i].block<3, 3>(0, 0));
    retractPoint.pose.position.x = regrabPoints[i](0, 3);
    retractPoint.pose.position.y = regrabPoints[i](1, 3);
    retractPoint.pose.position.z = regrabPoints[i](2, 3);
    retractPoint.pose.orientation.x = oriRetractPoint.x();
    retractPoint.pose.orientation.y = oriRetractPoint.y();
    retractPoint.pose.orientation.z = oriRetractPoint.z();
    retractPoint.pose.orientation.w = oriRetractPoint.w();
    retractPoint.scale.x = objDim[0] / 3;
    retractPoint.scale.y = objDim[1] / 3;
    retractPoint.scale.z = objDim[2] / 3;
    retractPoint.color.a = 0.5;
    retractPoint.color.b = 255 / 255.0;
    retractPoint.color.g = 120 / 255.0;
    retractPoint.color.r = 0.0;
    retractPoint.lifetime = ros::Duration(0.5);
    if (i == DualArmController::LEFT) {
      retractPoint.ns = "retractPointLeft";
      pubRetractPointLeft_.publish(retractPoint);
    } else {
      retractPoint.ns = "retractPointRight";
      pubRetractPointRight_.publish(retractPoint);
    }
  }
}
