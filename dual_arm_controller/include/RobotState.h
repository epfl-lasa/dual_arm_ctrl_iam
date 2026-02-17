/**
 *
 * @file RobotState.h
 * @brief State of the Object.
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
#include <deque>
#include <iostream>
#include <vector>

#include "DataLogger.h"
#include "math_tools.h"
#include "yaml_tools.h"

class RobotState {

public:
  RobotState(std::string yamlCtrlFileName, std::string robotName);

  /**
   * @brief Update end-effector (EE) position and quaternion.
   * @param pos 
   * @param quat Quaternionf 
   */
  void setEEPose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat);
  /**
   * @brief Update robot base position and quaternion.
   * @param pos 
   * @param quat
   */
  void setBasePose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat);
  /**
   * @brief Update tool velocity twist.
   * @param eeTwist twist at the EE, the conversion for the twist at the tool is taken care of
   */
  void setToolTwist(const Eigen::Matrix<float, 6, 1> eeTwist);
  /**
   * @brief Update wrench. WrenchBias_ is substracted. FilteredWrench and World wrench are computed here
   * @param wrench
   */
  void setWrench(Eigen::Matrix<float, 6, 1> wrench);
  /**
   * @brief Update joints pos, vel and torque.
   * @param jointsPos
   * @param jointsVel
   * @param jointsTorque
   */
  void setJoints(Eigen::Matrix<float, 7, 1> jointsPos,
                 Eigen::Matrix<float, 7, 1> jointsVel,
                 Eigen::Matrix<float, 7, 1> jointsTorque);
  /**
   * @brief set wrenchBias. Used when wrench is updated
   * @param wrenchBias
   */
  void setWrenchBias(Eigen::Matrix<float, 6, 1> wrenchBias);

  Eigen::Matrix3f getEERotMx() { return eeRotMx_; }
  Eigen::Vector3f getToolComPosFromSensor() { return toolComPosFromSensor_; }
  float getToolMass() { return toolMass_; }
  Eigen::Matrix4f getWorldToEE() { return worldToEE_; }
  Eigen::Matrix4f getWorldToBase() { return worldToBase_; }
  Eigen::Matrix4f getBaseToStandby() { return baseToStandby_; }
  Eigen::Matrix4f getWorldToStandby() { return worldToBase_ * baseToStandby_; }
  float getLimitVelLin() { return limitVelLin_; }
  float getLimitVelAng() { return limitVelAng_; }
  Eigen::Vector3f getToolVectDist() { return toolVectDist_; }
  std::pair<bool, bool> isNormalForceDetected(Eigen::Vector3f normalGraspObjFace);

  std::vector<std::string> getDataToLog();

private:
  Eigen::Vector3f eePos_ = Eigen::Vector3f::Zero();// All EE pose are actually tool pose
  Eigen::Quaternionf eeQuat_ = Eigen::Quaternionf::Identity();
  Eigen::Matrix3f eeRotMx_ = Eigen::Matrix3f::Zero();
  Eigen::Matrix4f worldToEE_ = Eigen::Matrix4f::Zero();
  Eigen::Matrix4f baseToStandby_ = Eigen::Matrix4f::Zero();

  Eigen::Matrix<float, 6, 1> wrenchBias_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> eeWrench_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> eeWrenchWorld_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> eeWrenchWorldFiltered_ = Eigen::Matrix<float, 6, 1>::Zero();
  float normalForce_ = 0.0f;
  float normalForceAvg_ = 0.0f;
  std::deque<float> normalForceWindow_;
  int windowSizeNormalForce_ = 0;
  float normalForceThreshold_ = 0.0f;

  Eigen::Matrix<float, 7, 1> jointsPos_ = Eigen::Matrix<float, 7, 1>::Zero();
  Eigen::Matrix<float, 7, 1> jointsVel_ = Eigen::Matrix<float, 7, 1>::Zero();
  Eigen::Matrix<float, 7, 1> jointsTorque_ = Eigen::Matrix<float, 7, 1>::Zero();

  Eigen::Matrix<float, 6, 1> toolTwist_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Vector3f toolVectDist_ = Eigen::Vector3f::Zero();

  Eigen::Matrix4f worldToBase_ = Eigen::Matrix4f::Zero(); /**World to robot base transform. */

  float offsetToolFromEE_ = 0.0f;
  float toolMass_ = 0.0f;
  Eigen::Vector3f toolComPosFromSensor_ = Eigen::Vector3f::Zero();
  float wrenchFilteredGain_ = 0.9f;

  float limitVelLin_ = 0.0f;
  float limitVelAng_ = 0.0f;
};