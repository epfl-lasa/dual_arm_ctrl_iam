/**
 *
 * @file TargetState.h
 * @brief State of the Target.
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

#include "sg_filter.h"

#include "KalmanFilter3D.h"

class TargetState {
public:
  TargetState(double frequency, std::vector<int> sgFilterPosParams);

  void setPose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat);

  /**
   * @brief SG Filter position.
   */
  void filterPos();

  /**
   * @brief SG Filter 1st derivative for linear velocities followed by a 3D KF.
   */
  void estimateVel();

private:
  Eigen::Vector3f pos_ = Eigen::Vector3f::Zero();
  Eigen::Quaternionf quat_ = Eigen::Quaternionf::Identity();
  Eigen::Vector3f velLin_ = Eigen::Vector3f::Zero();

  std::unique_ptr<SGF::SavitzkyGolayFilter> posSGF_;
  KalmanFilter3D posKalmanFilter;
};