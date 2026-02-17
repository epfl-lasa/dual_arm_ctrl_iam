/**
 *
 * @file ObjectState.cpp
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

#include "ObjectState.h"

ObjectState::ObjectState(double frequency, std::string yamlCtrlFileName) {
  try {
    // Load parameters from YAML file
    std::string yamlPath = YamlTools::getYamlPath(yamlCtrlFileName, std::string(DUAL_ARM_CONTROLLER));
    YAML::Node config = YAML::LoadFile(yamlPath);

    // SG Filter - params: dim, order, window_length
    Eigen::Vector3f sgFilterPosParams = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "object/sg_filter/position");
    posSGF_ = std::make_unique<SGF::SavitzkyGolayFilter>(sgFilterPosParams[0],
                                                         sgFilterPosParams[1],
                                                         sgFilterPosParams[2],
                                                         (1 / frequency));
    Eigen::Vector3f sgFilterQuatParams =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "object/sg_filter/orientation");
    QuatSGF_ = std::make_unique<SGF::SavitzkyGolayFilter>(sgFilterQuatParams[0],
                                                          sgFilterQuatParams[1],
                                                          sgFilterQuatParams[2],
                                                          (1 / frequency));

    // Dimension
    std::string objectName = YamlTools::loadYamlValue<std::string>(config, "object/name");
    objectDim_ = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "object/" + objectName + "/dimension");
    objectMass_ = YamlTools::loadYamlValue<float>(config, "object/" + objectName + "/mass");
    Eigen::Vector3f graspOffsetLeft =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "object/" + objectName + "/grasp_offset_left");
    Eigen::Vector3f graspOffsetRight =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "object/" + objectName + "/grasp_offset_right");

    // Grasp pose
    Eigen::Vector3f graspPosLeft = Eigen::Vector3f(0.0f, -objectDim_[1] / 2.0f, 0.0f) + graspOffsetLeft;
    Eigen::Vector3f graspPosRight = Eigen::Vector3f(0.0f, objectDim_[1] / 2.0f, 0.0f) + graspOffsetRight;
    Eigen::Quaternionf graspOriLeft = Eigen::Quaternionf(0.707, -0.707, 0.0, 0.0);
    Eigen::Quaternionf graspOriRight = Eigen::Quaternionf(0.707, 0.707, 0.0, 0.0);
    objToGraspPose_[LEFT] = MathTools::poseToHomogenousMx<float>(graspPosLeft, graspOriLeft);
    objToGraspPose_[RIGHT] = MathTools::poseToHomogenousMx<float>(graspPosRight, graspOriRight);

    // Velocity limit
    limitVelLin_ = YamlTools::loadYamlValue<float>(config, "limit_velocity/linear/object");
    limitVelAng_ = YamlTools::loadYamlValue<float>(config, "limit_velocity/angular/object");
  }
  catch (const YAML::Exception& e) {
    std::cerr << "[ObjectState] - Error loading YAML file: " << e.what() << std::endl;
  }
}

void ObjectState::setPose(const Eigen::Vector3f pos, const Eigen::Quaternionf quat) {
  pos_ = pos;
  quat_ = quat;
  filterPose();
  estimateVel();

  worldToObj_ = MathTools::poseToHomogenousMx<float>(pos_, quat_);

  // std::cout << "[ObjectState] - Pos: " << pos_.transpose() << std::endl;
}

void ObjectState::filterPose() {
  SGF::Vec temp(3);
  posSGF_->AddData(pos_);
  posSGF_->GetOutput(0, temp);
  pos_ = temp;

  Eigen::Vector4f quatVector(quat_.w(), quat_.x(), quat_.y(), quat_.z());
  SGF::Vec tempQ(4);
  QuatSGF_->AddData(quatVector);
  QuatSGF_->GetOutput(0, tempQ);
  quatVector = tempQ;
  quatVector.normalize();
  if (quatVector.norm() <= 1e-8) { quatVector = Eigen::Vector4f(1.0, 0.0, 0.0, 0.0); }
  quat_ = Eigen::Quaternionf(quatVector[0], quatVector[1], quatVector[2], quatVector[3]);
}

void ObjectState::estimateVel() {
  SGF::Vec temp(3);
  posSGF_->GetOutput(1, temp);
  velLin_ = temp;

  SGF::Vec tempQ(4);
  QuatSGF_->GetOutput(1, tempQ);
  Eigen::Vector4f quatDot = tempQ;

  // Get angular velocity from quaternion
  Eigen::MatrixXf mat(3, 4);
  mat.row(0) << -quat_.x(), quat_.w(), -quat_.z(), quat_.y();
  mat.row(1) << -quat_.y(), quat_.z(), quat_.w(), -quat_.x();
  mat.row(2) << -quat_.z(), -quat_.y(), quat_.x(), quat_.w();

  velAng_ = 2.0 * mat * quatDot;
}

void ObjectState::setDesPoseMx(const Eigen::Matrix4f desPosMx) {
  worldToDesPose_ = desPosMx;
  Eigen::Matrix4f desTaskEndGPMxLeft = desPosMx;
  Eigen::Matrix4f desTaskEndGPMxRight = desPosMx;
  desTaskEndGPMxLeft.block<3, 3>(0, 0) = desPosMx.block<3, 3>(0, 0) * objToGraspPose_[LEFT].block<3, 3>(0, 0);
  desTaskEndGPMxRight.block<3, 3>(0, 0) = desPosMx.block<3, 3>(0, 0) * objToGraspPose_[RIGHT].block<3, 3>(0, 0);
  setDesTaskEndGraspPoseMx(desTaskEndGPMxLeft, desTaskEndGPMxRight);
}

void ObjectState::setDesTaskEndGraspPoseMx(const Eigen::Matrix4f desTaskEndGPMxLeft,
                                           const Eigen::Matrix4f desTaskEndGPMxRight) {
  desTaskEndGraspPoseMx_[LEFT] = desTaskEndGPMxLeft;
  desTaskEndGraspPoseMx_[RIGHT] = desTaskEndGPMxRight;
}

std::array<Eigen::Matrix4f, ObjectState::NB_GRASP_POSE> ObjectState::getDesTaskEndGraspPoseMx() {
  return {desTaskEndGraspPoseMx_[LEFT], desTaskEndGraspPoseMx_[RIGHT]};
}

std::array<Eigen::Matrix4f, ObjectState::NB_GRASP_POSE> ObjectState::getObjToGraspPose() {
  return {objToGraspPose_[LEFT], objToGraspPose_[RIGHT]};
}

std::array<Eigen::Matrix4f, ObjectState::NB_GRASP_POSE> ObjectState::getWorldToGraspPose() {
  return {worldToObj_ * objToGraspPose_[LEFT], worldToObj_ * objToGraspPose_[RIGHT]};
}

std::array<Eigen::Vector3f, ObjectState::NB_GRASP_POSE> ObjectState::getNormalToGraspPose() {
  return {(worldToObj_ * objToGraspPose_[LEFT]).block<3, 3>(0, 0).col(2),
          (worldToObj_ * objToGraspPose_[RIGHT]).block<3, 3>(0, 0).col(2)};
}

std::array<Eigen::Matrix<float, 6, 6>, ObjectState::NB_GRASP_POSE> ObjectState::getGraspMx() {
  std::array<Eigen::Matrix<float, 6, 6>, ObjectState::NB_GRASP_POSE> graspMx;
  graspMx.fill(Eigen::Matrix<float, 6, 6>::Identity());

  Eigen::Vector3f objectToGrasPosLeft = pos_ - desTaskEndGraspPoseMx_[LEFT].block<3, 1>(0, 3);
  Eigen::Vector3f objectToGrasPosRight = pos_ - desTaskEndGraspPoseMx_[RIGHT].block<3, 1>(0, 3);
  Eigen::Matrix3f skewMxGraspLeft, skewMxGraspRight;
  skewMxGraspLeft << 0.0f, -objectToGrasPosLeft(2), objectToGrasPosLeft(1), objectToGrasPosLeft(2), 0.0f,
      -objectToGrasPosLeft(0), -objectToGrasPosLeft(1), objectToGrasPosLeft(0), 0.0f;
  skewMxGraspRight << 0.0f, -objectToGrasPosRight(2), objectToGrasPosRight(1), objectToGrasPosRight(2), 0.0f,
      -objectToGrasPosRight(0), -objectToGrasPosRight(1), objectToGrasPosRight(0), 0.0f;

  graspMx[LEFT].block<3, 3>(3, 0) = skewMxGraspLeft;
  graspMx[RIGHT].block<3, 3>(3, 0) = skewMxGraspRight;

  return graspMx;
}

void ObjectState::setDesVelTask(Eigen::Matrix<float, 6, 1> objDesVel) { objDesVelTask_ = objDesVel; }

Eigen::Matrix<float, 6, 1> ObjectState::getObjectDesWrench() {
  Eigen::Matrix<float, 6, 1> desWrench;

  Eigen::Vector3f gravity(0.0f, 0.0f, -9.80665f);
  desWrench.head(3) = -12.64f * (velLin_ - objDesVelTask_.head(3)) - objectMass_ * gravity;
  desWrench.tail(3) = 25.00f * objDesVelTask_.tail(3);

  return desWrench;
}
Eigen::Matrix<float, 6, 1> ObjectState::getTwist() {
  Eigen::Matrix<float, 6, 1> twist;
  twist.head(3) = velLin_;
  twist.tail(3) = velAng_;
  return twist;
}

std::vector<std::string> ObjectState::getDataToLog() {

  std::pair<Eigen::Vector3f, Eigen::Quaternionf> desPose = MathTools::homogenousMxToPose<float>(worldToDesPose_);
  std::pair<Eigen::Vector3f, Eigen::Quaternionf> graspPoseLeft =
      MathTools::homogenousMxToPose<float>(worldToObj_ * objToGraspPose_[LEFT]);
  std::pair<Eigen::Vector3f, Eigen::Quaternionf> graspPoseRight =
      MathTools::homogenousMxToPose<float>(worldToObj_ * objToGraspPose_[RIGHT]);

  return {LogTools::eigenToStr<float>(pos_),
          LogTools::eigenToStr<float>(quat_),
          LogTools::eigenToStr<float>(velLin_),
          LogTools::eigenToStr<float>(velAng_),
          LogTools::eigenToStr<float>(desPose.first),
          LogTools::eigenToStr<float>(desPose.second),
          LogTools::eigenToStr<float>(graspPoseLeft.first),
          LogTools::eigenToStr<float>(graspPoseLeft.second),
          LogTools::eigenToStr<float>(graspPoseRight.first),
          LogTools::eigenToStr<float>(graspPoseRight.second),
          LogTools::eigenToStr<float>(objectDim_)};
}

void ObjectState::setObjToGraspPose(Eigen::Matrix4f worldGraspPoseLeft, Eigen::Matrix4f worldGraspPoseRight) {

  objToGraspPose_[LEFT] = worldToObj_.inverse() * worldGraspPoseLeft;
  objToGraspPose_[RIGHT] = worldToObj_.inverse() * worldGraspPoseRight;
  // setDesPoseMx TODO
}
