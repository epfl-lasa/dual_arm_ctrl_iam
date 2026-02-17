/**
 *
 * @file RobotRos.cpp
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

#include "RobotRos.h"

RobotRos::RobotRos(ros::NodeHandle& nh,
                   double frequency,
                   std::string yamlROSFileName,
                   std::string yamlCtrlFileName,
                   std::string robotName) :
    nh_(nh), frequency_(frequency), robotName_(robotName), RobotState(yamlCtrlFileName, robotName) {
  try {
    // Load parameters from YAML file
    std::string yamlPath = YamlTools::getYamlPath(yamlROSFileName, std::string(DUAL_ARM_ROS_INTERFACE));
    YAML::Node config = YAML::LoadFile(yamlPath)[robotName_];

    // Params
    nbSampleBiasWrench = config["nb_sample_bias_wrench"].as<int>();

    // ROS Subscribers
    std::string basePoseTopic = config["base_pose_topic"].as<std::string>();
    subBasePose_ = nh_.subscribe(basePoseTopic,
                                 1,
                                 &RobotRos::basePoseCallback,
                                 this,
                                 ros::TransportHints().reliable().tcpNoDelay());
    std::string eePoseTopic = config["ee_pose_topic"].as<std::string>();
    subEEPose_ =
        nh_.subscribe(eePoseTopic, 1, &RobotRos::eePoseCallback, this, ros::TransportHints().reliable().tcpNoDelay());

    std::string eeTwistTopic = config["ee_twist_topic"].as<std::string>();
    subEETwist_ =
        nh_.subscribe(eeTwistTopic, 1, &RobotRos::eeTwistCallback, this, ros::TransportHints().reliable().tcpNoDelay());

    eeWrenchTopic_ = config["ee_wrench_topic"].as<std::string>();
    subEEWrench_ = nh_.subscribe(eeWrenchTopic_,
                                 1,
                                 &RobotRos::eeWrenchCallback,
                                 this,
                                 ros::TransportHints().reliable().tcpNoDelay());

    std::string jointsTopic = config["joints_topic"].as<std::string>();
    subjoints_ =
        nh_.subscribe(jointsTopic, 1, &RobotRos::jointsCallback, this, ros::TransportHints().reliable().tcpNoDelay());

    // ROS Publishers
    std::string desTwistTopic = config["send_desired_twist_topic"].as<std::string>();
    pubDesiredTwist_ = nh_.advertise<geometry_msgs::TwistStamped>(desTwistTopic, 10);

    std::string desWrenchTopic = config["send_desired_wrench_topic"].as<std::string>();
    pubDesiredWrench_ = nh_.advertise<geometry_msgs::WrenchStamped>(desWrenchTopic, 10);
  }
  catch (const YAML::Exception& e) {
    ROS_ERROR_STREAM("[RobotRos] - Error loading YAML file: " << e.what());
  }

  // TODO set wrench bias when at home position ?
  // TODO Function initRobotHome before init dualArmControl inside main loop?
  ros::Rate rate = frequency_;
  ROS_INFO("[RobotRos] - Computing wrench bias %s", robotName_.c_str());
  while (isComputeWrenchBias_ && nh_.ok()) {
    ros::spinOnce();
    computeWrenchBias(eeWrenchTopic_);
  }
  setWrenchBias(wrenchBiasComputing_);
  ROS_INFO("[RobotRos] - Wrench bias computed %s", robotName_.c_str());
}

void RobotRos::computeWrenchBias(const std::string eeWrenchTopic) {
  auto msg = ros::topic::waitForMessage<geometry_msgs::WrenchStamped>(eeWrenchTopic, nh_);

  Eigen::Matrix<float, 6, 1> raw;
  raw << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z, msg->wrench.torque.x, msg->wrench.torque.y,
      msg->wrench.torque.z;

  Eigen::Vector3f loadForce = getEERotMx().transpose() * getToolMass() * Eigen::Vector3f(0.0, 0.0, -9.81);
  wrenchBiasComputing_.segment(0, 3) -= loadForce;
  wrenchBiasComputing_.segment(3, 3) -= getToolComPosFromSensor().cross(loadForce);
  wrenchBiasComputing_ += raw;
  wrenchCount_++;

  if (wrenchCount_ == nbSampleBiasWrench) {
    wrenchBiasComputing_ /= nbSampleBiasWrench;
    isComputeWrenchBias_ = false;
  }
}

void RobotRos::basePoseCallback(const geometry_msgs::Pose::ConstPtr& msg) {
  Eigen::Vector3f pos = Eigen::Vector3f(msg->position.x, msg->position.y, msg->position.z);
  Eigen::Quaternionf quat =
      Eigen::Quaternionf(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);

  setBasePose(pos, quat);
}

void RobotRos::eePoseCallback(const geometry_msgs::Pose::ConstPtr& msg) {
  Eigen::Vector3f pos;
  Eigen::Quaternionf quat;
  pos = Eigen::Vector3f(msg->position.x, msg->position.y, msg->position.z);
  quat = Eigen::Quaternionf(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);

  setEEPose(pos, quat);
}

void RobotRos::eeTwistCallback(const geometry_msgs::Twist::ConstPtr& msg) {
  Eigen::Matrix<float, 6, 1> eeTwist;
  eeTwist.head(3) = Eigen::Vector3f(msg->linear.x, msg->linear.y, msg->linear.z);
  eeTwist.tail(3) = Eigen::Vector3f(msg->angular.x, msg->angular.y, msg->angular.z);

  setToolTwist(eeTwist);
}

void RobotRos::eeWrenchCallback(const geometry_msgs::WrenchStamped::ConstPtr& msg) {

  Eigen::Matrix<float, 6, 1> raw;
  raw << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z, msg->wrench.torque.x, msg->wrench.torque.y,
      msg->wrench.torque.z;

  setWrench(raw);
}

void RobotRos::jointsCallback(const sensor_msgs::JointState::ConstPtr& msg) {
  Eigen::Matrix<float, 7, 1> jointsPos, jointsVel, jointsTorque;
  for (int i = 0; i < nbJoints; i++) {
    jointsPos(i) = (float) msg->position[i];
    jointsVel(i) = (float) msg->velocity[i];
    jointsTorque(i) = (float) msg->effort[i];
  }
  setJoints(jointsPos, jointsVel, jointsTorque);
}

void RobotRos::sendDesiredEETwist(const Eigen::Matrix<float, 6, 1> desTwist) {
  geometry_msgs::TwistStamped msgDesTwist;

  msgDesTwist.header.stamp = ros::Time::now();
  // msgDesTwist.header.frame_id = "base_link"; // TODO

  msgDesTwist.twist.linear.x = desTwist[0];
  msgDesTwist.twist.linear.y = desTwist[1];
  msgDesTwist.twist.linear.z = desTwist[2];
  msgDesTwist.twist.angular.x = desTwist[3];
  msgDesTwist.twist.angular.y = desTwist[4];
  msgDesTwist.twist.angular.z = desTwist[5];
  pubDesiredTwist_.publish(msgDesTwist);
}

void RobotRos::sendDesiredEEWrench(const Eigen::Matrix<float, 6, 1> desWrench) {
  geometry_msgs::WrenchStamped msgDesWrench;

  msgDesWrench.header.stamp = ros::Time::now();
  // msgDesWrench.header.frame_id = "base_link"; // TODO

  msgDesWrench.wrench.force.x = desWrench[0];
  msgDesWrench.wrench.force.y = desWrench[1];
  msgDesWrench.wrench.force.z = desWrench[2];
  msgDesWrench.wrench.torque.x = desWrench[3];
  msgDesWrench.wrench.torque.y = desWrench[4];
  msgDesWrench.wrench.torque.z = desWrench[5];
  pubDesiredWrench_.publish(msgDesWrench);
}
