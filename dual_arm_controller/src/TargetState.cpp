/**
 *
 * @file TargetState.cpp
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

#include "TargetState.h"

TargetState::TargetState(double frequency, std::vector<int> sgFilterPosParams) {

  // SG Filter - params: dim, order, window_length
  posSGF_ = std::make_unique<SGF::SavitzkyGolayFilter>(sgFilterPosParams[0],
                                                       sgFilterPosParams[1],
                                                       sgFilterPosParams[2],
                                                       (1 / frequency));

  posKalmanFilter.init((1 / frequency), Eigen::Vector2f(0.004, 0.1), 0.004, pos_);
  posKalmanFilter.update(pos_);
}

void TargetState::setPose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat) {
  pos_ = pos;
  quat_ = quat;
  filterPos();
  estimateVel();
}

void TargetState::filterPos() {
  SGF::Vec temp(3);
  posSGF_->AddData(pos_);
  posSGF_->GetOutput(0, temp);
  pos_ = temp;
}

void TargetState::estimateVel() {
  SGF::Vec temp(3);
  posSGF_->GetOutput(1, temp);
  velLin_ = temp;

  posKalmanFilter.update(velLin_);
  velLin_ = posKalmanFilter.get_estimate_position();
}