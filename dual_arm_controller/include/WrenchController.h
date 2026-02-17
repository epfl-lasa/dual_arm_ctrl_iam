/**
 *
 * @file WrenchController.h
 * @brief .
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

#include "DataLogger.h"
#include "yaml_tools.h"

extern "C" {
#include "bwc_solver.h"
}

class WrenchController {

public:
  enum WhichRobot { LEFT = 0, RIGHT = 1, NB_ROBOTS };

  WrenchController(std::string yamlFileName);

  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS>
  computeWrench(bool isContact,
                std::array<Eigen::Vector3f, NB_ROBOTS> normalToGraspPose,
                Eigen::Matrix4f eePoseLeft,
                Eigen::Matrix4f eePoseRight,
                Eigen::Vector3f objectPos,
                Eigen::Matrix<float, 6, 1> desObjectWrench);

  std::array<Eigen::Vector3f, NB_ROBOTS> getAppliedLinForceInVelSpace();
  void resetDesiredWrench();

  std::vector<std::string> getDataToLog();

private:
  bool qpWrench_ = false;

  float targetForceNoQP_ = 0.0;
  float objectMass_ = 0.0;

  float dampingEigenVal_ = 0.0;

  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> desWrench_;

  // QP Solver
  float minForceZ_ = 0.0;
  float minNormalF_ = 0.0;
  float maxNormalF_ = 0.0;
  Eigen::Vector3f zAxis_ = {0.0f, 0.0f, 1.0f};
  Eigen::Matrix<double, 12, 1> weightEEWrench_ = Eigen::Matrix<double, 12, 1>::Ones();
  Eigen::Matrix<double, 6, 1> weightEESlack_ = Eigen::Matrix<double, 6, 1>::Zero();

  void computeOptimalWrench(std::array<Eigen::Vector3f, NB_ROBOTS> normalToGraspPose,
                            Eigen::Matrix4f eePoseLeft,
                            Eigen::Matrix4f eePoseRight,
                            Eigen::Vector3f objectPos,
                            Eigen::Matrix<float, 6, 1> desObjectWrench);

  Eigen::Matrix<float, 6, 12>
  getGraspMxWrench(Eigen::Vector3f eePosLeft, Eigen::Vector3f eePosRight, Eigen::Vector3f objectPos);

  std::array<Eigen::Matrix<float, 11, 6>, NB_ROBOTS> getContactConstraintsMx(Eigen::Matrix<float, 6, 6> desEELeft,
                                                                             Eigen::Matrix<float, 6, 6> desEERight);

  void loadDataToSolver(Eigen::Matrix<float, 1, 6> wrenchContactLeft,
                        Eigen::Matrix<float, 1, 6> wrenchContactRight,
                        Eigen::Matrix<float, 6, 12> graspMx,
                        Eigen::Matrix<float, 1, 6> complConstrLeft,
                        Eigen::Matrix<float, 1, 6> complConstrRight,
                        Eigen::Matrix<float, 6, 1> desObjectWrench,
                        Eigen::Matrix<float, 11, 6> contactContraintMxLeft,
                        Eigen::Matrix<float, 11, 6> contactContraintMxRight);

  void thresholdWrench(Eigen::Matrix3f eeRotLeft, Eigen::Matrix3f eeRotRight);
};