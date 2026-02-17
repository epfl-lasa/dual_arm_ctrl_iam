/**
 *
 * @file RobotState.cpp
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

#include "RobotState.h"

RobotState::RobotState(std::string yamlCtrlFileName, std::string robotName) {
  try {
    // Load parameters from YAML file
    std::string yamlPath = YamlTools::getYamlPath(yamlCtrlFileName, std::string(DUAL_ARM_CONTROLLER));
    YAML::Node config = YAML::LoadFile(yamlPath);

    // Params
    offsetToolFromEE_ = YamlTools::loadYamlValue<float>(config, "tool/offset_from_ee/" + robotName);
    toolMass_ = YamlTools::loadYamlValue<float>(config, "tool/mass/" + robotName);
    toolComPosFromSensor_ = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tool/offset_from_sensor/" + robotName);

    Eigen::Vector3f eeStandbyPos =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "standby_pose/position/" + robotName);
    Eigen::Quaternionf eeStandbyQuat =
        YamlTools::loadYamlValue<Eigen::Quaternionf>(config, "standby_pose/orientation/" + robotName);
    baseToStandby_ = MathTools::poseToHomogenousMx<float>(eeStandbyPos, eeStandbyQuat);

    limitVelLin_ = YamlTools::loadYamlValue<float>(config, "limit_velocity/linear/" + robotName);
    limitVelAng_ = YamlTools::loadYamlValue<float>(config, "limit_velocity/angular/" + robotName);

    windowSizeNormalForce_ = YamlTools::loadYamlValue<float>(config, "contact/moving_window_size_normal_force");
    normalForceThreshold_ = YamlTools::loadYamlValue<float>(config, "contact/normal_force_threshold_to_contat");
  }
  catch (const YAML::Exception& e) {
    std::cerr << "[RobotState] - Error loading YAML file: " << e.what() << std::endl;
  }
}

void RobotState::setToolTwist(const Eigen::Matrix<float, 6, 1> eeTwist) {
  toolTwist_ = eeTwist;
  Eigen::Vector3f velLin = toolTwist_.head(3);
  toolTwist_.head(3) = velLin + toolVectDist_.cross(velLin);
}

void RobotState::setEEPose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat) {
  eePos_ = pos;
  eeQuat_ = quat;

  // std::cout << "[RobotState] - EE POS: " << pos.transpose() << std::endl;
  // std::cout << "[RobotState] - EE quat: " << quat.w() << ", " << quat.x() << ", " << quat.y() << ", " << quat.z()
  //           << std::endl;

  // update EE positions with tool offset
  eeRotMx_ = eeQuat_.toRotationMatrix();
  eePos_ = eePos_ + offsetToolFromEE_ * eeRotMx_.col(2);

  // Homogenous transform matrix
  worldToEE_ = MathTools::poseToHomogenousMx<float>(eePos_, eeQuat_);

  // Vector distance from EE to tool
  toolVectDist_ = offsetToolFromEE_ * eeRotMx_.col(2);
}

void RobotState::setBasePose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat) {
  worldToBase_ = MathTools::poseToHomogenousMx<float>(pos, quat);
}

void RobotState::setWrench(Eigen::Matrix<float, 6, 1> wrench) {
  eeWrench_ = wrench;//- wrenchBias_;

  Eigen::Vector3f loadForce = eeRotMx_.transpose() * toolMass_ * Eigen::Vector3f(0.0, 0.0, -9.81);
  eeWrench_.segment(0, 3) -= loadForce;
  eeWrench_.segment(3, 3) -= toolComPosFromSensor_.cross(loadForce);
  eeWrenchWorld_.head(3) = eeRotMx_ * eeWrench_.head(3);
  eeWrenchWorld_.tail(3) = eeRotMx_ * eeWrench_.tail(3);
  eeWrenchWorldFiltered_ = wrenchFilteredGain_ * eeWrenchWorldFiltered_ + (1.0f - wrenchFilteredGain_) * eeWrenchWorld_;
}

void RobotState::setJoints(Eigen::Matrix<float, 7, 1> jointsPos,
                           Eigen::Matrix<float, 7, 1> jointsVel,
                           Eigen::Matrix<float, 7, 1> jointsTorque) {
  jointsPos_ = jointsPos;
  jointsVel_ = jointsVel;
  jointsTorque_ = jointsTorque;
}

void RobotState::setWrenchBias(Eigen::Matrix<float, 6, 1> wrenchBias) { wrenchBias_ = wrenchBias; }

std::pair<bool, bool> RobotState::isNormalForceDetected(Eigen::Vector3f normalGraspObjFace) {

  normalForce_ = fabs((eeWrenchWorldFiltered_.head(3)).dot(normalGraspObjFace));

  if (normalForceWindow_.size() < windowSizeNormalForce_) {
    normalForceWindow_.push_back(normalForce_);
    normalForceAvg_ += normalForce_ / windowSizeNormalForce_;
  } else {
    normalForceAvg_ -= normalForceWindow_.front() / windowSizeNormalForce_;// Remove oldest
    normalForceWindow_.pop_front();
    normalForceWindow_.push_back(normalForce_);
    normalForceAvg_ += normalForce_ / windowSizeNormalForce_;
  }

  return {
      normalForceAvg_ > normalForceThreshold_,
      normalForce_ > normalForceThreshold_,
  };
}

std::vector<std::string> RobotState::getDataToLog() {
  std::pair<Eigen::Vector3f, Eigen::Quaternionf> basePose = MathTools::homogenousMxToPose<float>(worldToBase_);

  return {
      LogTools::eigenToStr<float>(eePos_),
      LogTools::eigenToStr<float>(eeQuat_),
      LogTools::eigenToStr<float>(toolTwist_),
      LogTools::eigenToStr<float>(basePose.first),
      LogTools::eigenToStr<float>(basePose.second),
      LogTools::eigenToStr<float>(eeWrenchWorld_),
      LogTools::eigenToStr<float>(eeWrenchWorldFiltered_),
      std::to_string(normalForce_),
      std::to_string(normalForceAvg_),
  };
}
