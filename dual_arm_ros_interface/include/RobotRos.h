/**
 *
 * @file RobotRos.h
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

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <iostream>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>

#include "RobotState.h"

#include "math_tools.h"
#include "yaml_tools.h"

class RobotRos : public RobotState {

public:
  RobotRos(ros::NodeHandle& nh,
           double frequency,
           std::string yamlROSFileName,
           std::string yamlCtrlFileName,
           std::string robotName);

  ~RobotRos() {};

  /**
   * @brief Send desired Twist to robot.
   * @param desTwist linear velocity, angular velocity.
   */
  void sendDesiredEETwist(const Eigen::Matrix<float, 6, 1> desTwist);

  /**
   * @brief Send desired Wrench to robot.
   * @param desWrench .
   */
  void sendDesiredEEWrench(const Eigen::Matrix<float, 6, 1> desWrench);

private:
  // ---- ROS
  ros::NodeHandle nh_;
  double frequency_;
  int nbJoints = 7;

  std::string robotName_;

  bool isComputeWrenchBias_ = true;
  int nbSampleBiasWrench = 0;
  int wrenchCount_ = 0;
  float wrenchFilteredGain_ = 0.9f;
  std::string eeWrenchTopic_;

  Eigen::Matrix<float, 6, 1> wrenchBiasComputing_ = Eigen::Matrix<float, 6, 1>::Zero();

  ros::Subscriber subBasePose_; /** Subscriber for robot base position and orientation. */
  ros::Subscriber subEEPose_;   /** Subscriber for EE position and orientation. */
  ros::Subscriber subEETwist_;  /** Subscriber for EE twist. */
  ros::Subscriber subEEWrench_; /** Subscriber for EE wrench. */
  ros::Subscriber subjoints_;   /** Subscriber for joint. */

  ros::Publisher pubDesiredTwist_;  /** Publisher for desired Twist. */
  ros::Publisher pubDesiredWrench_; /** Publisher for desired Wrench. */

  /**
   * @brief Callback function for robot base pose subscriber.
   * @param msg geometry_msgs/Pose message.
   */
  void basePoseCallback(const geometry_msgs::Pose::ConstPtr& msg);

  /**
   * @brief Callback function for EE pose subscriber.
   * @param msg geometry_msgs/Pose message.
   */
  void eePoseCallback(const geometry_msgs::Pose::ConstPtr& msg);

  /**
   * @brief Callback function for EE twist subscriber.
   * @param msg geometry_msgs/Twist message.
   */
  void eeTwistCallback(const geometry_msgs::Twist::ConstPtr& msg);

  /**
   * @brief Callback function for EE wrench subscriber.
   * @param msg geometry_msgs/WrenchStamped message.
   */
  void eeWrenchCallback(const geometry_msgs::WrenchStamped::ConstPtr& msg);

  /**
   * @brief Callback function for joint subscriber.
   * @param msg sensor_msgs/JointState message.
   */
  void jointsCallback(const sensor_msgs::JointState::ConstPtr& msg);

  /**
   * @brief Get wrench message and compute wrench bias.
   * Needs to be called nbSampleBiasWrench times for the bias to be correctly computed.
   * @param eeWrenchTopic topic to geometry_msgs/WrenchStamped message.
   */
  void computeWrenchBias(const std::string eeWrenchTopic);
};
