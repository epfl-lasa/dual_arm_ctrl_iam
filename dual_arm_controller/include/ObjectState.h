/**
 *
 * @file ObjectState.h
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
#include <iostream>
#include <vector>

#include "sg_filter.h"

#include "DataLogger.h"
#include "math_tools.h"
#include "yaml_tools.h"

class ObjectState {

public:
  enum GraspPose { LEFT = 0, RIGHT = 1, NB_GRASP_POSE };

  ObjectState(double frequency, std::string yamlCtrlFileName);

  void setPose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat);
  /**
   * @brief Update desired object pose matrix and update the desired end task pose matrix.
   * @param desPosMx.
   */
  void setDesPoseMx(const Eigen::Matrix4f desPosMx);

  void setDesTaskEndGraspPoseMx(const Eigen::Matrix4f desTaskEndGPMxLeft, const Eigen::Matrix4f desTaskEndGPMxRight);

  void setDesVelTask(Eigen::Matrix<float, 6, 1> objDesVel);

  std::array<Eigen::Matrix4f, NB_GRASP_POSE> getDesTaskEndGraspPoseMx();

  Eigen::Matrix4f getWorldToObj() { return worldToObj_; }
  Eigen::Matrix4f getWorldToDesPose() { return worldToDesPose_; }
  std::array<Eigen::Matrix4f, NB_GRASP_POSE> getObjToGraspPose();
  std::array<Eigen::Matrix4f, NB_GRASP_POSE> getWorldToGraspPose();
  std::array<Eigen::Vector3f, NB_GRASP_POSE> getNormalToGraspPose();
  std::array<Eigen::Matrix<float, 6, 6>, NB_GRASP_POSE> getGraspMx();

  Eigen::Vector3f getobjectDim() { return objectDim_; }
  float getLimitVelLin() { return limitVelLin_; }
  float getLimitVelAng() { return limitVelAng_; }
  float getobjectMass() { return objectMass_; }
  Eigen::Matrix<float, 6, 1> getTwist();

  Eigen::Quaternionf getCurrentQuat() { return quat_; }

  Eigen::Matrix<float, 6, 1> getObjectDesWrench();

  std::vector<std::string> getDataToLog();
  void setObjToGraspPose(Eigen::Matrix4f worldGraspPoseLeft, Eigen::Matrix4f worldGraspPoseRight);

private:
  void filterPose();
  void estimateVel();

  Eigen::Vector3f pos_ = Eigen::Vector3f::Zero();
  Eigen::Quaternionf quat_ = Eigen::Quaternionf::Identity();
  Eigen::Vector3f velLin_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f velAng_ = Eigen::Vector3f::Zero();
  Eigen::Matrix4f worldToObj_ = Eigen::Matrix4f::Zero();     /**World to object transform. */
  Eigen::Matrix4f worldToDesPose_ = Eigen::Matrix4f::Zero(); /**Object desired pose. */
  Eigen::Matrix4f objToGraspPose_[NB_GRASP_POSE] = {Eigen::Matrix4f::Zero(), Eigen::Matrix4f::Zero()};

  Eigen::Matrix<float, 6, 1> objDesVelTask_ = Eigen::Matrix<float, 6, 1>::Zero();

  Eigen::Matrix4f desTaskEndGraspPoseMx_[NB_GRASP_POSE] = {Eigen::Matrix4f::Zero(), Eigen::Matrix4f::Zero()};

  std::unique_ptr<SGF::SavitzkyGolayFilter> posSGF_;
  std::unique_ptr<SGF::SavitzkyGolayFilter> QuatSGF_;

  Eigen::Vector3f objectDim_ = Eigen::Vector3f::Zero();
  float limitVelLin_ = 0.0;
  float limitVelAng_ = 0.0;
  float objectMass_ = 0.0;
};