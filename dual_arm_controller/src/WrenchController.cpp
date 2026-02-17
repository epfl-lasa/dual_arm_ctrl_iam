/**
 *
 * @file WrenchController.cpp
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

#include "WrenchController.h"

// Needed for the QP solver
// TODO in .h ?
bwc_Vars bwc_vars;
bwc_Params bwc_params;
bwc_Workspace bwc_work;
bwc_Settings bwc_settings;

WrenchController::WrenchController(std::string yamlFileName) {
  try {
    // Load parameters from YAML file
    std::string yamlPath = YamlTools::getYamlPath(yamlFileName, std::string(DUAL_ARM_CONTROLLER));
    YAML::Node config = YAML::LoadFile(yamlPath);

    qpWrench_ = YamlTools::loadYamlValue<bool>(config, "wrench/qp_generated");

    // Non QP params
    targetForceNoQP_ = YamlTools::loadYamlValue<float>(config, "wrench/no_qp/target_force");
    std::string objectName = YamlTools::loadYamlValue<std::string>(config, "object/name");
    objectMass_ = YamlTools::loadYamlValue<float>(config, "object/" + objectName + "/mass");

    // Damping (force to velocity space)
    dampingEigenVal_ = YamlTools::loadYamlValue<float>(config, "wrench/damping_eigen_val");

    desWrench_.fill(Eigen::Matrix<float, 6, 1>::Zero());

    // QP Solver
    minForceZ_ = YamlTools::loadYamlValue<float>(config, "wrench/qp/minimum_force_z");
    minNormalF_ = YamlTools::loadYamlValue<float>(config, "wrench/qp/minimum_force_normal");
    maxNormalF_ = YamlTools::loadYamlValue<float>(config, "wrench/qp/maximum_force_normal");

    weightEEWrench_.segment(0, 3) *= 50.0e-2; // Forces
    weightEEWrench_.segment(3, 3) *= 500.0e-2;// Moments
    weightEEWrench_.segment(6, 3) *= 50.0e-2; // Forces
    weightEEWrench_.segment(9, 3) *= 500.0e-2;// Moments
    weightEESlack_ << 100.0, 100.0, 100.0, 200.0, 200.0, 200.0;
  }
  catch (const YAML::Exception& e) {
    std::cerr << "[WrenchController] - Error loading YAML file: " << e.what() << std::endl;
  }
}

std::array<Eigen::Matrix<float, 6, 1>, WrenchController::NB_ROBOTS>
WrenchController::computeWrench(bool isContact,
                                std::array<Eigen::Vector3f, NB_ROBOTS> normalToGraspPose,
                                Eigen::Matrix4f eePoseLeft,
                                Eigen::Matrix4f eePoseRight,
                                Eigen::Vector3f objectPos,
                                Eigen::Matrix<float, 6, 1> desObjectWrench) {
  // Compute the wrench
  if (isContact) {
    if (qpWrench_) {
      // TODO
      std::cout << "[WrenchController] - QP generated wrench not yet implemented" << std::endl;
      computeOptimalWrench(normalToGraspPose, eePoseLeft, eePoseRight, objectPos, desObjectWrench);
    } else {
      desWrench_[LEFT].head(3) =
          targetForceNoQP_ * normalToGraspPose[LEFT] + 0.5f * objectMass_ * Eigen::Vector3f(0.0f, 0.0f, 9.81f);
      desWrench_[RIGHT].head(3) =
          targetForceNoQP_ * normalToGraspPose[RIGHT] + 0.5f * objectMass_ * Eigen::Vector3f(0.0f, 0.0f, 9.81f);
    }
  } else {
    desWrench_.fill(Eigen::Matrix<float, 6, 1>::Zero());
  }
  return desWrench_;// TODO RETURN NOT NEEDED
}

std::array<Eigen::Vector3f, WrenchController::NB_ROBOTS> WrenchController::getAppliedLinForceInVelSpace() {
  return {desWrench_[LEFT].head(3) / dampingEigenVal_, desWrench_[RIGHT].head(3) / dampingEigenVal_};
}

void WrenchController::computeOptimalWrench(std::array<Eigen::Vector3f, NB_ROBOTS> normalToGraspPose,
                                            Eigen::Matrix4f eePoseLeft,
                                            Eigen::Matrix4f eePoseRight,
                                            Eigen::Vector3f objectPos,
                                            Eigen::Matrix<float, 6, 1> desObjectWrench) {

  Eigen::Matrix<float, 6, 12> graspMx =
      getGraspMxWrench(eePoseLeft.block<3, 1>(0, 3), eePoseRight.block<3, 1>(0, 3), objectPos);

  Eigen::Matrix<float, 6, 6> desEELeft = Eigen::Matrix<float, 6, 6>::Zero();
  desEELeft.block<3, 3>(0, 0) = eePoseLeft.block<3, 3>(0, 0);
  desEELeft.block<3, 3>(3, 3) = eePoseLeft.block<3, 3>(0, 0);
  Eigen::Matrix<float, 6, 6> desEERight = Eigen::Matrix<float, 6, 6>::Zero();
  desEERight.block<3, 3>(0, 0) = eePoseRight.block<3, 3>(0, 0);
  desEERight.block<3, 3>(3, 3) = eePoseRight.block<3, 3>(0, 0);

  std::array<Eigen::Matrix<float, 11, 6>, WrenchController::NB_ROBOTS> contactContraintMx =
      getContactConstraintsMx(desEELeft, desEERight);

  // TODO here transposed but in contact constraints inverse ?!?!
  // TODO check if left and right distance are needed here (l177) because when contact is false no wrenches anyway
  Eigen::Matrix<float, 1, 6> complConstrLeft = desEELeft.transpose().block<1, 6>(2, 0);
  Eigen::Matrix<float, 1, 6> complConstrRight = desEELeft.transpose().block<1, 6>(2, 0);

  // Contact wrench
  Eigen::Matrix<float, 6, 1> wrenchContactLeft = Eigen::VectorXf::Zero(6);
  Eigen::Matrix<float, 6, 1> wrenchContactRight = Eigen::VectorXf::Zero(6);
  Eigen::Matrix<float, 6, 1> wrenchMinLeft = Eigen::VectorXf::Zero(6);
  Eigen::Matrix<float, 6, 1> wrenchMinRight = Eigen::VectorXf::Zero(6);
  wrenchMinLeft(2) = minForceZ_;
  wrenchMinRight(2) = minForceZ_;
  wrenchContactLeft.head(3) = eePoseLeft.block<3, 3>(0, 0) * wrenchMinLeft.head(3);
  wrenchContactLeft.tail(3) = eePoseLeft.block<3, 3>(0, 0) * wrenchMinLeft.tail(3);
  wrenchContactRight.head(3) = eePoseRight.block<3, 3>(0, 0) * wrenchMinRight.head(3);
  wrenchContactRight.tail(3) = eePoseRight.block<3, 3>(0, 0) * wrenchMinRight.tail(3);

  loadDataToSolver(wrenchContactLeft,
                   wrenchContactRight,
                   graspMx,
                   complConstrLeft,
                   complConstrRight,
                   desObjectWrench,
                   contactContraintMx[LEFT],
                   contactContraintMx[RIGHT]);
  bwc_settings.verbose = 0;
  // compute the optimal solution (wrench and acceleration)
  bwc_solve();
  // Extract the optimal solution vectors
  Eigen::Matrix<float, 12, 1> optimalContactWrench;
  for (int i = 0; i < 12; i++) { optimalContactWrench(i) = bwc_vars.Fh[i]; }

  desWrench_[LEFT] = optimalContactWrench.head<6>();
  desWrench_[RIGHT] = optimalContactWrench.tail<6>();

  thresholdWrench(eePoseLeft.block<3, 3>(0, 0), eePoseRight.block<3, 3>(0, 0));

  desWrench_[LEFT].head(3) = (normalToGraspPose[LEFT].transpose() * desWrench_[LEFT].head(3)) * normalToGraspPose[LEFT]
      + (zAxis_.transpose() * desWrench_[LEFT].head(3)) * zAxis_;
  desWrench_[RIGHT].head(3) =
      (normalToGraspPose[RIGHT].transpose() * desWrench_[RIGHT].head(3)) * normalToGraspPose[RIGHT]
      + (zAxis_.transpose() * desWrench_[RIGHT].head(3)) * zAxis_;
}

Eigen::Matrix<float, 6, 12>
WrenchController::getGraspMxWrench(Eigen::Vector3f eePosLeft, Eigen::Vector3f eePosRight, Eigen::Vector3f objectPos) {
  Eigen::Matrix<float, 6, 12> graspMx = Eigen::Matrix<float, 6, 12>::Zero();

  Eigen::Vector3f eeToObjLeft = eePosLeft - objectPos;
  Eigen::Vector3f eeToObjRight = eePosRight - objectPos;
  Eigen::Matrix3f skewMxGraspLeft, skewMxGraspRight;
  skewMxGraspLeft << 0.0f, -eeToObjLeft(2), eeToObjLeft(1), eeToObjLeft(2), 0.0f, -eeToObjLeft(0), -eeToObjLeft(1),
      eeToObjLeft(0), 0.0f;
  skewMxGraspRight << 0.0f, -eeToObjRight(2), eeToObjRight(1), eeToObjRight(2), 0.0f, -eeToObjRight(0),
      -eeToObjRight(1), eeToObjRight(0), 0.0f;

  // left EE
  graspMx.block<3, 3>(0, 0) = Eigen::Matrix3f::Identity();
  graspMx.block<3, 3>(3, 0) = -skewMxGraspLeft;
  graspMx.block<3, 3>(3, 3) = Eigen::Matrix3f::Identity();
  // right EE
  graspMx.block<3, 3>(0, 6) = Eigen::Matrix3f::Identity();
  graspMx.block<3, 3>(3, 6) = -skewMxGraspRight;
  graspMx.block<3, 3>(3, 9) = Eigen::Matrix3f::Identity();

  return graspMx;
}

std::array<Eigen::Matrix<float, 11, 6>, WrenchController::NB_ROBOTS>
WrenchController::getContactConstraintsMx(Eigen::Matrix<float, 6, 6> desEELeft, Eigen::Matrix<float, 6, 6> desEERight) {

  Eigen::Matrix<float, 6, 6> eeDesToWorldLeft = desEELeft.inverse();
  Eigen::Matrix<float, 6, 6> eeDesToWorldRight = desEERight.inverse();

  float muEE = 0.7;
  float gammaEE = 0.7;
  float deltaXEE = 0.05;
  float deltaYEE = 0.05;

  Eigen::Matrix<float, 11, 6> contactConstrMxLeft = Eigen::Matrix<float, 11, 6>::Zero();
  contactConstrMxLeft.block<1, 6>(0, 0) = -1.0f * eeDesToWorldLeft.block<1, 6>(2, 0);
  contactConstrMxLeft.block<1, 6>(1, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldLeft.block<1, 6>(2, 0) - eeDesToWorldLeft.block<1, 6>(0, 0);
  contactConstrMxLeft.block<1, 6>(2, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldLeft.block<1, 6>(2, 0) + eeDesToWorldLeft.block<1, 6>(0, 0);
  contactConstrMxLeft.block<1, 6>(3, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldLeft.block<1, 6>(2, 0) - eeDesToWorldLeft.block<1, 6>(1, 0);
  contactConstrMxLeft.block<1, 6>(4, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldLeft.block<1, 6>(2, 0) + eeDesToWorldLeft.block<1, 6>(1, 0);
  contactConstrMxLeft.block<1, 6>(5, 0) =
      -gammaEE * eeDesToWorldLeft.block<1, 6>(2, 0) - eeDesToWorldLeft.block<1, 6>(5, 0);
  contactConstrMxLeft.block<1, 6>(6, 0) =
      -gammaEE * eeDesToWorldLeft.block<1, 6>(2, 0) + eeDesToWorldLeft.block<1, 6>(5, 0);
  contactConstrMxLeft.block<1, 6>(7, 0) =
      -deltaXEE * eeDesToWorldLeft.block<1, 6>(2, 0) - eeDesToWorldLeft.block<1, 6>(4, 0);
  contactConstrMxLeft.block<1, 6>(8, 0) =
      -deltaXEE * eeDesToWorldLeft.block<1, 6>(2, 0) + eeDesToWorldLeft.block<1, 6>(4, 0);
  contactConstrMxLeft.block<1, 6>(9, 0) =
      -deltaYEE * eeDesToWorldLeft.block<1, 6>(2, 0) - eeDesToWorldLeft.block<1, 6>(3, 0);
  contactConstrMxLeft.block<1, 6>(10, 0) =
      -deltaYEE * eeDesToWorldLeft.block<1, 6>(2, 0) + eeDesToWorldLeft.block<1, 6>(3, 0);

  Eigen::Matrix<float, 11, 6> contactConstrMxRight = Eigen::Matrix<float, 11, 6>::Zero();
  contactConstrMxRight.block<1, 6>(0, 0) = -1.0f * eeDesToWorldRight.block<1, 6>(2, 0);
  contactConstrMxRight.block<1, 6>(1, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldRight.block<1, 6>(2, 0) - eeDesToWorldRight.block<1, 6>(0, 0);
  contactConstrMxRight.block<1, 6>(2, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldRight.block<1, 6>(2, 0) + eeDesToWorldRight.block<1, 6>(0, 0);
  contactConstrMxRight.block<1, 6>(3, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldRight.block<1, 6>(2, 0) - eeDesToWorldRight.block<1, 6>(1, 0);
  contactConstrMxRight.block<1, 6>(4, 0) =
      -muEE / sqrt(2.0f) * eeDesToWorldRight.block<1, 6>(2, 0) + eeDesToWorldRight.block<1, 6>(1, 0);
  contactConstrMxRight.block<1, 6>(5, 0) =
      -gammaEE * eeDesToWorldRight.block<1, 6>(2, 0) - eeDesToWorldRight.block<1, 6>(5, 0);
  contactConstrMxRight.block<1, 6>(6, 0) =
      -gammaEE * eeDesToWorldRight.block<1, 6>(2, 0) + eeDesToWorldRight.block<1, 6>(5, 0);
  contactConstrMxRight.block<1, 6>(7, 0) =
      -deltaXEE * eeDesToWorldRight.block<1, 6>(2, 0) - eeDesToWorldRight.block<1, 6>(4, 0);
  contactConstrMxRight.block<1, 6>(8, 0) =
      -deltaXEE * eeDesToWorldRight.block<1, 6>(2, 0) + eeDesToWorldRight.block<1, 6>(4, 0);
  contactConstrMxRight.block<1, 6>(9, 0) =
      -deltaYEE * eeDesToWorldRight.block<1, 6>(2, 0) - eeDesToWorldRight.block<1, 6>(3, 0);
  contactConstrMxRight.block<1, 6>(10, 0) =
      -deltaYEE * eeDesToWorldRight.block<1, 6>(2, 0) + eeDesToWorldRight.block<1, 6>(3, 0);

  return {contactConstrMxLeft, contactConstrMxRight};
}

void WrenchController::loadDataToSolver(Eigen::Matrix<float, 1, 6> wrenchContactLeft,
                                        Eigen::Matrix<float, 1, 6> wrenchContactRight,
                                        Eigen::Matrix<float, 6, 12> graspMx,
                                        Eigen::Matrix<float, 1, 6> complConstrLeft,
                                        Eigen::Matrix<float, 1, 6> complConstrRight,
                                        Eigen::Matrix<float, 6, 1> desObjectWrench,
                                        Eigen::Matrix<float, 11, 6> contactContraintMxLeft,
                                        Eigen::Matrix<float, 11, 6> contactContraintMxRight) {

  // weight hands wrench
  for (int i = 0; i < 12; i++) { bwc_params.QFh[i] = weightEEWrench_(i); }
  // weight hands slack
  for (int i = 0; i < 6; i++) { bwc_params.Qw[i] = weightEESlack_(i); }

  // desired contact wrench
  for (int i = 0; i < 6; i++) {
    bwc_params.pFh[i] = 0.0f + wrenchContactLeft(i);
    bwc_params.pFh[6 + i] = 0.0f + wrenchContactRight(i);
  }

  // contact activator
  bwc_params.beta[0] = 1.0;// Contact when computing the wrench

  // Grasp Matrix
  for (int i = 0; i < 12; i++) {
    bwc_params.Gh_4[i] = graspMx(3, i);
    bwc_params.Gh_5[i] = graspMx(4, i);
    bwc_params.Gh_6[i] = graspMx(5, i);
  }

  for (int i = 0; i < 6; i++) { bwc_params.b1[i] = desObjectWrench(i); }

  // complementary condition
  for (int i = 0; i < 6; i++) {
    bwc_params.Cplh[i] = complConstrLeft(0, i);
    bwc_params.Cprh[i] = complConstrRight(0, i);
  }

  // contact constaints
  for (int i = 0; i < 6; i++) {
    bwc_params.CLH_1[i] = contactContraintMxLeft(0, i);
    bwc_params.CLH_7[i] = contactContraintMxLeft(6, i);
    bwc_params.CLH_2[i] = contactContraintMxLeft(1, i);
    bwc_params.CLH_8[i] = contactContraintMxLeft(7, i);
    bwc_params.CLH_3[i] = contactContraintMxLeft(2, i);
    bwc_params.CLH_9[i] = contactContraintMxLeft(8, i);
    bwc_params.CLH_4[i] = contactContraintMxLeft(3, i);
    bwc_params.CLH_10[i] = contactContraintMxLeft(9, i);
    bwc_params.CLH_5[i] = contactContraintMxLeft(4, i);
    bwc_params.CLH_11[i] = contactContraintMxLeft(10, i);
    bwc_params.CLH_6[i] = contactContraintMxLeft(5, i);

    bwc_params.CRH_1[i] = contactContraintMxRight(0, i);
    bwc_params.CRH_7[i] = contactContraintMxRight(6, i);
    bwc_params.CRH_2[i] = contactContraintMxRight(1, i);
    bwc_params.CRH_8[i] = contactContraintMxRight(7, i);
    bwc_params.CRH_3[i] = contactContraintMxRight(2, i);
    bwc_params.CRH_9[i] = contactContraintMxRight(8, i);
    bwc_params.CRH_4[i] = contactContraintMxRight(3, i);
    bwc_params.CRH_10[i] = contactContraintMxRight(9, i);
    bwc_params.CRH_5[i] = contactContraintMxRight(4, i);
    bwc_params.CRH_11[i] = contactContraintMxRight(10, i);
    bwc_params.CRH_6[i] = contactContraintMxRight(5, i);
  }
}

void WrenchController::thresholdWrench(Eigen::Matrix3f eeRotLeft, Eigen::Matrix3f eeRotRight) {
  // Thresholding normal forces
  Eigen::Matrix<float, 6, 1> wrenchEEFrameLeft, wrenchEEFrameRight;
  wrenchEEFrameLeft.head<3>() = eeRotLeft.transpose() * desWrench_[LEFT].head<3>();
  wrenchEEFrameLeft.tail<3>() = eeRotLeft.transpose() * desWrench_[LEFT].tail<3>();
  wrenchEEFrameRight.head<3>() = eeRotRight.transpose() * desWrench_[LEFT].head<3>();
  wrenchEEFrameRight.tail<3>() = eeRotRight.transpose() * desWrench_[LEFT].tail<3>();

  if (wrenchEEFrameLeft(2) <= minNormalF_) {
    wrenchEEFrameLeft(2) = minNormalF_;
  } else if (wrenchEEFrameLeft(2) >= maxNormalF_) {
    wrenchEEFrameLeft(2) = maxNormalF_;
  }
  if (wrenchEEFrameRight(2) <= minNormalF_) {
    wrenchEEFrameRight(2) = minNormalF_;
  } else if (wrenchEEFrameRight(2) >= maxNormalF_) {
    wrenchEEFrameRight(2) = maxNormalF_;
  }

  desWrench_[LEFT].head<3>() = eeRotLeft * wrenchEEFrameLeft.head<3>();
  desWrench_[LEFT].tail<3>() = eeRotLeft * wrenchEEFrameLeft.tail<3>();
  desWrench_[RIGHT].head<3>() = eeRotRight * wrenchEEFrameRight.head<3>();
  desWrench_[RIGHT].tail<3>() = eeRotRight * wrenchEEFrameRight.tail<3>();
}

void WrenchController::resetDesiredWrench() { desWrench_.fill(Eigen::Matrix<float, 6, 1>::Zero()); }

std::vector<std::string> WrenchController::getDataToLog() {

  return {std::to_string(qpWrench_),
          LogTools::eigenToStr<float>(desWrench_[LEFT]),
          LogTools::eigenToStr<float>(desWrench_[RIGHT])};
}
