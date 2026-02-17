/**
 *
 * @file DualArmController.cpp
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

#include "DualArmController.h"

DualArmController::DualArmController(std::string yamlFileName,
                                     std::string yamlFileNamePregrab,
                                     std::shared_ptr<RobotState> robotRight,
                                     std::shared_ptr<RobotState> robotLeft,
                                     std::shared_ptr<ObjectState> object,
                                     float frequency) :
    robotRight_(robotRight), robotLeft_(robotLeft), object_(object), dt_(1 / frequency), yamlFileName_(yamlFileName) {
  try {
    // Wrench controller:
    wrenchCtrl_ = std::make_unique<WrenchController>(yamlFileName);

    // // Damping (force to velocity space)
    // float dampingEigenVal = YamlTools::loadYamlValue<float>(config, "wrench/damping_eigen_val");
    // Pregrabbing manoeuver controller:
    pregrabCtrl_ = std::make_unique<PreGrabController>(yamlFileNamePregrab,
                                                       frequency,
                                                       object_->getobjectDim(),
                                                       object_->getobjectMass());

    // Data logging
    std::filesystem::path sourceFilePath = __FILE__;// Get source file path
    dataFolderPath_ = sourceFilePath.parent_path().parent_path();
    dataFolderPath_ = dataFolderPath_ + "/data";
    loggingData_ = std::make_unique<LogData>(dataFolderPath_, yamlFileName_);

    // Load parameters from YAML file
    std::string yamlPath = YamlTools::getYamlPath(yamlFileName, std::string(DUAL_ARM_CONTROLLER));
    YAML::Node config = YAML::LoadFile(yamlPath);

    // Gains
    asyncPosGain_[LEFT] = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "async_motion/gains/position/robot_left");
    asyncPosGain_[RIGHT] = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "async_motion/gains/position/robot_right");
    asyncOriGain_[LEFT] =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "async_motion/gains/orientation/robot_left");
    asyncOriGain_[RIGHT] =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "async_motion/gains/orientation/robot_right");

    nominalMotionAbsGain_.head(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "nominal_motion/gains/position/absolute");
    nominalMotionAbsGain_.tail(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "nominal_motion/gains/orientation/absolute");
    nominalMotionRelGain_.head(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "nominal_motion/gains/position/relative");
    nominalMotionRelGain_.tail(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "nominal_motion/gains/orientation/relative");
    nominalMotionFinalOriGain_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "nominal_motion/gains/orientation/final");

    // Modulation DS
    deltaModulationRobot_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "modulation/robot_motion/activation_params/delta");
    xDistModulationRobot_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "modulation/robot_motion/activation_params/x_dist");
    gainModulationRobot_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "modulation/robot_motion/activation_params/gain");
    deltaModulationObject_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "modulation/object_motion/activation_params/delta");
    xDistModulationObject_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "modulation/object_motion/activation_params/x_dist");
    gainModulationObject_ =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "modulation/object_motion/activation_params/gain");
    stiffnessModulationMxObject_ =
        YamlTools::loadYamlValue<Eigen::Vector2f>(config, "modulation/object_motion/modulation_mx/stiffness");

    modulatedMotionReachPosGain_.head(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "reach/gains/position/absolute");
    modulatedMotionReachPosGain_.tail(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "reach/gains/position/relative");
    modulatedMotionLiftPosGain_.head(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/lift/gains/modulation/absolute");
    modulatedMotionLiftPosGain_.tail(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/lift/gains/modulation/relative");
    modulatedMotionThrowPosGain_.head(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/throw/gains/modulation/absolute");
    modulatedMotionThrowPosGain_.tail(3) =
        YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/throw/gains/modulation/relative");

    // Reach
    std::string reachTypeStr = YamlTools::loadYamlValue<std::string>(config, "reach/type");
    reachType_ = reachTypeStr == "modulated" ? MODULATED : reachTypeStr == "velNormImpact" ? VEL_NORM_IMPACT : NOMINAL;

    // Initialise bimanual to cooperative task space matrix (Tb in paper)
    bimanualToCTSMx_.topLeftCorner(3, 3) = 0.5f * Eigen::MatrixXf::Identity(3, 3);
    bimanualToCTSMx_.topRightCorner(3, 3) = 0.5f * Eigen::MatrixXf::Identity(3, 3);
    bimanualToCTSMx_.bottomLeftCorner(3, 3) = -Eigen::MatrixXf::Identity(3, 3);
    bimanualToCTSMx_.bottomRightCorner(3, 3) = Eigen::MatrixXf::Identity(3, 3);

    // Tasks
    posObjdesTask_.fill(Eigen::Vector3f::Zero());
    posObjdesTask_[LIFT] = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/lift/position");
    posObjdesTask_[PLACE] = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/place/position");
    posObjdesTask_[THROW] = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/throw/position");

    quatObjdesTask_.fill(Eigen::Quaternionf::Identity());
    quatObjdesTask_[LIFT] = YamlTools::loadYamlValue<Eigen::Quaternionf>(config, "tasks/lift/orientation");
    quatObjdesTask_[PLACE] = YamlTools::loadYamlValue<Eigen::Quaternionf>(config, "tasks/place/orientation");
    quatObjdesTask_[THROW] = YamlTools::loadYamlValue<Eigen::Quaternionf>(config, "tasks/throw/orientation");

    liftObjectGain_.head(3) = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/lift/gains/object/position");
    liftObjectGain_.tail(3) = YamlTools::loadYamlValue<Eigen::Vector3f>(config, "tasks/lift/gains/object/orientation");

    desVelLinTossNorm_ = YamlTools::loadYamlValue<float>(config, "tasks/throw/des_linear_vel_norm");

    // Release
    tolReleaseRobot_ = YamlTools::loadYamlValue<float>(config, "release/tolerance_done/ee_pos");
    tolReleaseObj_ = YamlTools::loadYamlValue<float>(config, "release/tolerance_done/object_pos");

    // States
    velImpactDesNorm_ = YamlTools::loadYamlValue<float>(config, "reach/impact/velocity_desired_norm");
    objectRefSmoothVelLin_ = velImpactDesNorm_;
    maxImpactAngle_ = YamlTools::loadYamlValue<float>(config, "reach/impact/max_angle");

    // Contact
    tolDistToGraspPos_ = YamlTools::loadYamlValue<float>(config, "contact/tolerance_distance_grapsing_point");
    tolDistToContactAbs_ = YamlTools::loadYamlValue<float>(config, "contact/tolerance_distance_absolute");

    // Obstacle Avoidance
    minDistanceEE_ = YamlTools::loadYamlValue<float>(config, "obstacle_avoidance_ee/min_distance");
    computeSafeRadius();
  }
  catch (const YAML::Exception& e) {
    std::cerr << "[DualArmController] - Error loading YAML file: " << e.what() << std::endl;
  }
}

void DualArmController::computeCommands(Eigen::Matrix<float, 6, 1>* velDesEELeft,
                                        Eigen::Matrix<float, 6, 1>* velDesEERight) {
  // updateContact();
  updateKeyboardControl();
  updateTask();

  switch (state_) {
    case HOME: {
      std::cout << "[DualArmController] - HOME " << std::endl;
      computeAsyncMotion(velDesEELeft, velDesEERight);

      updateBaseImpact();//updates E(x) // Why only in home? seems weird if box moves!! Also always for tossing?!
      resetVariableTasks();
      break;
    }
    case PREGRAB: {
      std::cout << "[DualArmController] - PREGRAB " << std::endl;
      std::array<Eigen::Matrix4f, NB_ROBOTS> pregrabDesPose = pregrabCtrl_->getDesPose();
      updateContact(Eigen::Vector3f(0.0, 0.0, 1.0),
                    Eigen::Vector3f(0.0, 0.0, 1.0),
                    pregrabDesPose[LEFT],
                    pregrabDesPose[RIGHT]);// TODO

      // force normal to the object (for regrabbing)
      std::array<Eigen::Matrix4f, NB_ROBOTS> worldToGraspPose = object_->getWorldToGraspPose();
      // {True if normal Force > th, True if the normal force average > th}
      std::pair<bool, bool> normalSideObjForceLeft =
          robotLeft_->isNormalForceDetected(worldToGraspPose[LEFT].block<3, 3>(0, 0).col(2));
      std::pair<bool, bool> normalSideObjForceRight =
          robotLeft_->isNormalForceDetected(worldToGraspPose[RIGHT].block<3, 3>(0, 0).col(2));
      bool normalSideObjForce = (normalSideObjForceLeft.first || normalSideObjForceRight.first)
          && (normalSideObjForceLeft.second || normalSideObjForceRight.second);

      pregrabCtrl_->generatePreGrabManoeuver(isContact_,
                                             velDesEELeft,
                                             velDesEERight,
                                             robotLeft_->getWorldToEE(),
                                             robotRight_->getWorldToEE(),
                                             object_->getWorldToObj(),
                                             object_->getTwist(),
                                             robotLeft_->getLimitVelLin(),
                                             robotLeft_->getLimitVelAng(),
                                             normalSideObjForce);
      if (pregrabCtrl_->isTiltingDone()) {
        state_ = TASK;
        task_ = LIFT;
        isContact_ = true;
        object_->setObjToGraspPose(robotLeft_->getWorldToEE(), robotRight_->getWorldToEE());
        updateTask();
      }
      break;
    }
    case REACH: {
      std::cout << "[DualArmController] - REACH " << std::endl;

      std::array<Eigen::Matrix4f, NB_ROBOTS> worldToGraspPose = object_->getWorldToGraspPose();
      updateContact(worldToGraspPose[LEFT].block<3, 3>(0, 0).col(2),
                    worldToGraspPose[RIGHT].block<3, 3>(0, 0).col(2),
                    worldToGraspPose[LEFT],
                    worldToGraspPose[RIGHT]);// TODO

      reachMotion(velDesEELeft, velDesEERight);
      // dsThrowing._refVtoss = _desVimp;
      // TODO put all if iscontact in 1 func or not?
      if (isContact_) { state_ = TASK; }
      break;
    }
    case TASK: {
      std::cout << "[DualArmController] - TASK : " << taskMap_[task_] << std::endl;

      std::array<Eigen::Matrix4f, NB_ROBOTS> worldToGraspPose = object_->getWorldToGraspPose();
      updateContact(worldToGraspPose[LEFT].block<3, 3>(0, 0).col(2),
                    worldToGraspPose[RIGHT].block<3, 3>(0, 0).col(2),
                    worldToGraspPose[LEFT],
                    worldToGraspPose[RIGHT]);// TODO

      taskMotion(velDesEELeft, velDesEERight);
      if (task_ != LIFT && isTaskDone()) { state_ = RELEASE; }
      break;
    }
    case RELEASE: {
      std::cout << "[DualArmController] - RELEASE " << std::endl;
      isContact_ = false;
      releaseMotion(velDesEELeft, velDesEERight);
      break;
    }
  }

  // Compute desired applied wrenches
  wrenchCtrl_->computeWrench(isContact_,
                             object_->getNormalToGraspPose(),
                             robotLeft_->getWorldToEE(),
                             robotRight_->getWorldToEE(),
                             object_->getWorldToObj().block<3, 1>(0, 3),
                             object_->getObjectDesWrench());

  computeFinalVelocity(velDesEELeft, velDesEERight);

  // Debug and logging purpose
  velDesEE_[LEFT] = *velDesEELeft;
  velDesEE_[RIGHT] = *velDesEERight;

  // Logging purpose
  logDataInFiles();
  cycleCount_++;
}

void DualArmController::getDesWrench(Eigen::Matrix<float, 6, 1>* wrenchDesEELeft,
                                     Eigen::Matrix<float, 6, 1>* wrenchDesEERight) {
  if (state_ == PREGRAB) {
    std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> pregrabWrench = pregrabCtrl_->getDesTiltWrench();
    wrenchDesEELeft->tail(3) = pregrabWrench[LEFT].tail(3);
    wrenchDesEERight->tail(3) = pregrabWrench[RIGHT].tail(3);// ONLY TAIL OR NOT?????
    // wrenchDesEELeft->head(3) = pregrabWrench[LEFT].head(3);
    // wrenchDesEERight->head(3) = pregrabWrench[RIGHT].head(3);// ONLY TAIL OR NOT?????
  } else {
    *wrenchDesEELeft = Eigen::Matrix<float, 6, 1>::Zero();
    *wrenchDesEERight = Eigen::Matrix<float, 6, 1>::Zero();
  }
}

void DualArmController::computeAsyncMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft,
                                           Eigen::Matrix<float, 6, 1>* velDesEERight) {

  Eigen::Matrix4f currPoseLeft = robotLeft_->getWorldToEE();
  Eigen::Matrix4f currPoseRight = robotRight_->getWorldToEE();
  Eigen::Matrix4f desPosMxLeft = robotLeft_->getWorldToStandby();
  Eigen::Matrix4f desPosMxRight = robotRight_->getWorldToStandby();

  // Linear velocity
  velDesEELeft->head(3) =
      computeLinearVelocity(currPoseLeft.block<3, 1>(0, 3), desPosMxLeft.block<3, 1>(0, 3), asyncPosGain_[LEFT]);
  velDesEERight->head(3) =
      computeLinearVelocity(currPoseRight.block<3, 1>(0, 3), desPosMxRight.block<3, 1>(0, 3), asyncPosGain_[RIGHT]);

  // Angular velocity
  velDesEELeft->tail(3) =
      computeAngularVelocity(currPoseLeft.block<3, 3>(0, 0), desPosMxLeft.block<3, 3>(0, 0), asyncOriGain_[LEFT]);
  velDesEERight->tail(3) =
      computeAngularVelocity(currPoseRight.block<3, 3>(0, 0), desPosMxRight.block<3, 3>(0, 0), asyncOriGain_[RIGHT]);

  // Saturate the twist
  *velDesEELeft =
      MathTools::saturateTwist<float>(robotLeft_->getLimitVelLin(), robotLeft_->getLimitVelAng(), *velDesEELeft);
  *velDesEERight =
      MathTools::saturateTwist<float>(robotRight_->getLimitVelLin(), robotRight_->getLimitVelAng(), *velDesEERight);

  // // Computation of desired orientation TODO for the custom controller, keep it or not?
  // this->computeDesiredOrientation(0.5f, w_H_ee, w_H_gp, w_H_o, qd, isOrient3d);
}

void DualArmController::reachMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft,
                                    Eigen::Matrix<float, 6, 1>* velDesEERight) {

  std::array<Eigen::Matrix4f, NB_ROBOTS> desEEPose = object_->getWorldToGraspPose();

  Eigen::Matrix<float, 6, 1> xtNormalDual;
  xtNormalDual.head(3) =
      desEEPose[LEFT].block<3, 1>(0, 3) + baseImpactLeft_ * Eigen::Vector3f(xDistModulationRobot_[NORMAL], 0.0f, 0.0f);
  xtNormalDual.tail(3) = desEEPose[RIGHT].block<3, 1>(0, 3)
      + baseImpactRight_ * Eigen::Vector3f(xDistModulationRobot_[NORMAL], 0.0f, 0.0f);

  // Debug purpose
  xtNormal_[LEFT] = xtNormalDual.head(3);
  xtNormal_[RIGHT] = xtNormalDual.tail(3);
  xtRadialRobot_[LEFT] =
      desEEPose[LEFT].block<3, 1>(0, 3) + baseImpactLeft_ * Eigen::Vector3f(xDistModulationRobot_[RADIAL], 0.0f, 0.0f);
  xtRadialRobot_[RIGHT] = desEEPose[RIGHT].block<3, 1>(0, 3)
      + baseImpactRight_ * Eigen::Vector3f(xDistModulationRobot_[RADIAL], 0.0f, 0.0f);

  // 1. Compute nominal DS
  std::array<Eigen::Matrix4f, NB_ROBOTS> desEEPoseNominal = desEEPose;
  if (reachType_ != NOMINAL) {
    // If reaching is with modulation of a fixed desired velocity, the attractor for the nominal DS is xtNormal
    desEEPoseNominal[LEFT].block<3, 1>(0, 3) = xtNormalDual.head(3);
    desEEPoseNominal[RIGHT].block<3, 1>(0, 3) = xtNormalDual.tail(3);
  }
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> velDesNominal =
      computeNominalDS(desEEPoseNominal[LEFT], desEEPoseNominal[RIGHT], false, true);

  // 2. Desired Angular velocity is the nominal one
  velDesEELeft->tail(3) = velDesNominal[LEFT].tail(3);
  velDesEERight->tail(3) = velDesNominal[RIGHT].tail(3);

  if (reachType_ == NOMINAL) {
    // If the reach type is nominal, desired linear velocity is the nominal one
    velDesEELeft->head(3) = velDesNominal[LEFT].head(3);
    velDesEERight->head(3) = velDesNominal[RIGHT].head(3);
  } else {
    // If the reach type is not nominal, need to compute the modulation matrix (equation 2)
    Eigen::Matrix4f currPoseLeft = robotLeft_->getWorldToEE();
    Eigen::Matrix4f currPoseRight = robotRight_->getWorldToEE();

    // Use bimanual space for simplicity purpose
    Eigen::Matrix<float, 6, 1> xDual, xStarDual;
    xDual << currPoseLeft.block<3, 1>(0, 3), currPoseRight.block<3, 1>(0, 3);

    Eigen::Vector3f activationLeft = computeModulationActivations(currPoseLeft.block<3, 1>(0, 3),
                                                                  desEEPose[LEFT].block<3, 1>(0, 3),
                                                                  baseImpactLeft_,
                                                                  deltaModulationRobot_,
                                                                  xDistModulationRobot_,
                                                                  gainModulationRobot_);
    Eigen::Vector3f activationRight = computeModulationActivations(currPoseRight.block<3, 1>(0, 3),
                                                                   desEEPose[RIGHT].block<3, 1>(0, 3),
                                                                   baseImpactRight_,
                                                                   deltaModulationRobot_,
                                                                   xDistModulationRobot_,
                                                                   gainModulationRobot_);

    float dualActivationRadial = 0.5f * (activationLeft[RADIAL] + activationRight[RADIAL]);
    float gammaDual = dualActivationRadial * 0.5f * (activationLeft[NORMAL] + activationRight[NORMAL]);

    // Gain matrix A is define in coordinated task space (absolute and relative)
    Eigen::Matrix<float, 6, 6> A = Eigen::Matrix<float, 6, 6>::Identity(6, 6);
    A.diagonal() = -modulatedMotionReachPosGain_;
    Eigen::Matrix<float, 6, 6> aPrime = bimanualToCTSMx_.inverse() * A * bimanualToCTSMx_;

    if (desVelImpactLeft_.norm() <= 0.01f || desVelImpactRight_.norm() <= 0.01f) {
      Eigen::Matrix<float, 6, 1> xDesDual;
      xDesDual << desEEPose[LEFT].block<3, 1>(0, 3), desEEPose[RIGHT].block<3, 1>(0, 3);
      xStarDual = (1.0 - gammaDual) * xtNormalDual + gammaDual * xDesDual;
    } else {
      Eigen::Matrix<float, 6, 1> desVelImpDual;
      desVelImpDual << desVelImpactLeft_, desVelImpactRight_;
      xStarDual = (1.0 - gammaDual) * xtNormalDual + gammaDual * (xDual - aPrime.inverse() * desVelImpDual);
    }

    // X* from paper equation 6
    Eigen::Matrix<float, 6, 1> modulationDSImpactDirDual = aPrime * (xDual - xStarDual);
    Eigen::Matrix<float, 6, 1> modulationDSOtherDirDual = aPrime * (xDual - xtNormalDual);

    // Compute Modulation matrix
    Eigen::Matrix3f modulationMXLeft = computeModulationMatrix(baseImpactLeft_,
                                                               velDesNominal[LEFT].head(3),
                                                               modulationDSImpactDirDual.head(3),
                                                               modulationDSOtherDirDual.head(3),
                                                               dualActivationRadial);
    Eigen::Matrix3f modulationMXRight = computeModulationMatrix(baseImpactRight_,
                                                                velDesNominal[RIGHT].head(3),
                                                                modulationDSImpactDirDual.tail(3),
                                                                modulationDSOtherDirDual.tail(3),
                                                                dualActivationRadial);
    // M(x) * nominal DS
    velDesEELeft->head(3) = modulationMXLeft * velDesNominal[LEFT].head(3);
    velDesEERight->head(3) = modulationMXRight * velDesNominal[RIGHT].head(3);
  }

  // Scale linear velocity
  velRefLinSmoothLeft_ = computeScalerLinVelReachNorm(velRefLinSmoothLeft_,
                                                      desVelImpactLeft_.norm(),
                                                      velDesEELeft->head(3).norm(),
                                                      velDesNominal[LEFT].head(3).norm());
  velRefLinSmoothRight_ = computeScalerLinVelReachNorm(velRefLinSmoothRight_,
                                                       desVelImpactRight_.norm(),
                                                       velDesEERight->head(3).norm(),
                                                       velDesNominal[RIGHT].head(3).norm());

  velDesEELeft->head(3) = velDesEELeft->head(3).normalized() * velRefLinSmoothLeft_;
  velDesEERight->head(3) = velDesEERight->head(3).normalized() * velRefLinSmoothRight_;
}

void DualArmController::releaseMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft,
                                      Eigen::Matrix<float, 6, 1>* velDesEERight) {

  Eigen::Matrix4f currPoseLeft = robotLeft_->getWorldToEE();
  Eigen::Matrix4f currPoseRight = robotRight_->getWorldToEE();
  Eigen::Matrix4f desPosMxLeft = robotLeft_->getWorldToStandby();
  Eigen::Matrix4f desPosMxRight = robotRight_->getWorldToStandby();

  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> velDes = computeNominalDS(desPosMxLeft, desPosMxRight, true, false);
  *velDesEELeft = velDes[LEFT];
  *velDesEERight = velDes[RIGHT];
}

void DualArmController::taskMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft,
                                   Eigen::Matrix<float, 6, 1>* velDesEERight) {
  std::array<Eigen::Matrix4f, NB_ROBOTS> desGraspPoseEndTask = object_->getDesTaskEndGraspPoseMx();

  // TODO is Reachtype nominal needed ? Nominal DS only for rotation as activation is set to 1 always!

  // 1. Compute nominal DS
  // Desired Pose for nominal DS is desired end task position and current object rotation
  Eigen::Matrix3f objectRotation = object_->getWorldToObj().block<3, 3>(0, 0);
  std::array<Eigen::Matrix4f, NB_ROBOTS> objectToGrasPose = object_->getObjToGraspPose();
  std::array<Eigen::Matrix4f, NB_ROBOTS> desGraspPosEndTaskCurrRot = desGraspPoseEndTask;
  desGraspPosEndTaskCurrRot[LEFT].block<3, 3>(0, 0) = objectRotation * objectToGrasPose[LEFT].block<3, 3>(0, 0);
  desGraspPosEndTaskCurrRot[RIGHT].block<3, 3>(0, 0) = objectRotation * objectToGrasPose[RIGHT].block<3, 3>(0, 0);

  std::array<Eigen::Matrix4f, NB_ROBOTS> desEEPoseNominal = desGraspPosEndTaskCurrRot;
  if (reachType_ != NOMINAL) {
    // TODO also for task motion?? // nominal only for twist ? so not needed??
    // If reaching is with modulation of a fixed desired velocity, the attractor for the nominal DS is xtNormal
    Eigen::Vector3f xtNormalLeft, xtNormalRight;
    xtNormalLeft = desEEPoseNominal[LEFT].block<3, 1>(0, 3)
        + baseImpactLeft_ * Eigen::Vector3f(xDistModulationRobot_[NORMAL], 0.0f, 0.0f);
    xtNormalRight = desEEPoseNominal[RIGHT].block<3, 1>(0, 3)
        + baseImpactRight_ * Eigen::Vector3f(xDistModulationRobot_[NORMAL], 0.0f, 0.0f);

    desEEPoseNominal[LEFT].block<3, 1>(0, 3) = xtNormalLeft;
    desEEPoseNominal[RIGHT].block<3, 1>(0, 3) = xtNormalRight;
  }
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> velDesNominal =
      computeNominalDS(desEEPoseNominal[LEFT], desEEPoseNominal[RIGHT], false, true);

  // Compute x*
  //TODO task variable --> structure ?
  std::array<Eigen::Matrix<float, 6, 1>, 3> taskVar =
      computeTaskVar(velDesNominal[LEFT].tail(3), velDesNominal[RIGHT].tail(3));

  // Compute Modulation matrix
  float dualActivationRadial = 1;
  Eigen::Matrix3f modulationMXLeft = computeModulationMatrix(baseImpactLeft_,
                                                             velDesNominal[LEFT].head(3),
                                                             taskVar[0].head(3),
                                                             taskVar[1].head(3),
                                                             dualActivationRadial);
  Eigen::Matrix3f modulationMXRight = computeModulationMatrix(baseImpactRight_,
                                                              velDesNominal[RIGHT].head(3),
                                                              taskVar[0].tail(3),
                                                              taskVar[1].tail(3),
                                                              dualActivationRadial);
  // M(x) * nominal DS
  velDesEELeft->head(3) = modulationMXLeft * velDesNominal[LEFT].head(3);
  velDesEERight->head(3) = modulationMXRight * velDesNominal[RIGHT].head(3);

  velDesEELeft->tail(3) = taskVar[2].head(3);
  velDesEERight->tail(3) = taskVar[2].tail(3);
}

std::array<Eigen::Matrix<float, 6, 1>, 3> DualArmController::computeTaskVar(Eigen::Vector3f velAngDesNominalLeft,
                                                                            Eigen::Vector3f velAngDesNominalRight) {
  // TODO Separate in func ?
  Eigen::Matrix<float, 6, 1> modulationDSImpactDirDual = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> modulationDSOtherDirDual = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> velAngDesNominalDual = Eigen::Matrix<float, 6, 1>::Zero();
  velAngDesNominalDual.head(3) = velAngDesNominalLeft;
  velAngDesNominalDual.tail(3) = velAngDesNominalRight;

  // Compute direction of desired linear velocity at the object desired pose
  Eigen::Matrix4f currObjectPose = object_->getWorldToObj();
  // WHY ONLY RELEASE POSE FROM TOSSING?????
  Eigen::Matrix4f desObjectPose = MathTools::poseToHomogenousMx<float>(posObjdesTask_[THROW], quatObjdesTask_[THROW]);
  Eigen::Vector3f desObjVelLin =
      desVelLinTossNorm_ * (posObjdesTask_[THROW] - currObjectPose.block<3, 1>(0, 3)).normalized();
  Eigen::Matrix3f baseDesMotionDir = MathTools::createOrthonormalMatrixFromVector<float>(desObjVelLin);
  // Compute object desired twist to finally get to the desired pose with the desired velocity
  Eigen::Matrix<float, 6, 1> objDesVel =
      computeObjectDesiredVel(currObjectPose, desObjectPose, baseDesMotionDir, desObjVelLin);

  object_->setDesVelTask(objDesVel);

  // Gain matrix A is define in coordinated task space (absolute and relative)
  Eigen::Matrix<float, 6, 6> A = Eigen::Matrix<float, 6, 6>::Identity(6, 6);
  switch (task_) {
    case LIFT: {
      // X* from paper equation 7 (TODO plus ou moins)
      // TODO tester implementation paper!
      Eigen::Vector3f currPosLeft = robotLeft_->getWorldToEE().block<3, 1>(0, 3);
      Eigen::Vector3f currPosRight = robotRight_->getWorldToEE().block<3, 1>(0, 3);

      A.diagonal() = -modulatedMotionLiftPosGain_;
      // TODO xDesCTS == xDual ???
      // 1. X star dual
      Eigen::Matrix<float, 6, 1> xDesCTS = Eigen::VectorXf::Zero(6);
      xDesCTS.head(3) = 0.5 * (currPosLeft + currPosRight);
      xDesCTS.tail(3) = 0.95f * (currPosRight - currPosLeft);
      Eigen::Matrix<float, 6, 1> xStarDual = bimanualToCTSMx_.inverse() * xDesCTS;

      // 2. Object desired twist
      Eigen::Matrix<float, 6, 1> desObjTwist = Eigen::VectorXf::Zero(6);
      Eigen::Matrix4f desObjPose = object_->getWorldToDesPose();
      Eigen::Matrix4f objPose = object_->getWorldToObj();

      desObjTwist.head(3) =
          computeLinearVelocity(objPose.block<3, 1>(0, 3), desObjPose.block<3, 1>(0, 3), liftObjectGain_.head(3));

      Eigen::Matrix3f relOriDesCurr = objPose.block<3, 3>(0, 0) * desObjPose.block<3, 3>(0, 0).transpose();
      // Axis-angle representation
      // TODO why not same as orientation controller in paper?
      Eigen::AngleAxis<float> axisAngleRelOri(relOriDesCurr);
      Eigen::Vector3f errorOri = axisAngleRelOri.axis() * axisAngleRelOri.angle();
      float smoothGain = (1 + (std::tanh(30 * (0.25 - errorOri.norm())) + 1.0));
      desObjTwist.tail(3) = -smoothGain * liftObjectGain_.tail(3).cwiseProduct(errorOri);
      // Saturate the twist
      desObjTwist = MathTools::saturateTwist<float>(object_->getLimitVelLin(), object_->getLimitVelAng(), desObjTwist);

      // Grasping point twist
      std::array<Eigen::Matrix<float, 6, 6>, NB_ROBOTS> graspMX = object_->getGraspMx();
      Eigen::Matrix<float, 6, 1> desGPTwistLeft = graspMX[LEFT].transpose() * desObjTwist;
      Eigen::Matrix<float, 6, 1> desGPTwistRight = graspMX[RIGHT].transpose() * desObjTwist;
      Eigen::Matrix<float, 6, 1> desTwistObjCTS = Eigen::Matrix<float, 6, 1>::Zero();
      desTwistObjCTS.head(3) = 0.5 * (desGPTwistLeft.head(3) + desGPTwistRight.head(3));

      // X* from paper equation 7
      Eigen::Matrix<float, 6, 1> xDual;
      xDual << currPosLeft, currPosRight;
      Eigen::Matrix<float, 6, 1> desTwistCTS = (A * bimanualToCTSMx_ * (xDual - xStarDual) + desTwistObjCTS);

      // Saturate Twist (TODO NEEDED??) TODO make sense or not?
      desTwistCTS =
          MathTools::saturateTwist<float>(desObjTwist.head(3).norm(), robotRight_->getLimitVelAng(), desTwistCTS);

      modulationDSImpactDirDual = bimanualToCTSMx_.inverse() * desTwistCTS;
      modulationDSOtherDirDual = modulationDSImpactDirDual;

      // Angular nominal velocity
      velAngDesNominalDual.head(3) = velAngDesNominalLeft + 1.5 * desObjTwist.tail(3);
      velAngDesNominalDual.tail(3) = velAngDesNominalRight + 1.5 * desObjTwist.tail(3);

    } break;
    case THROW: {
      Eigen::Vector3f currPosLeft = robotLeft_->getWorldToEE().block<3, 1>(0, 3);
      Eigen::Vector3f currPosRight = robotRight_->getWorldToEE().block<3, 1>(0, 3);

      A.diagonal() = -modulatedMotionThrowPosGain_;
      // TODO xDesCTS == xDual ???

      // 1. X star dual
      Eigen::Matrix<float, 6, 1> xDesCTS = Eigen::VectorXf::Zero(6);
      xDesCTS.head(3) = 0.5 * (currPosLeft + currPosRight);
      xDesCTS.tail(3) = 0.95f * (currPosRight - currPosLeft);
      Eigen::Matrix<float, 6, 1> xStarDual = bimanualToCTSMx_.inverse() * xDesCTS;

      // 2. Object desired twist
      Eigen::Matrix<float, 6, 1> desTwistObj = objDesVel;
      desTwistObj.tail(3) = Eigen::Vector3f::Zero();

      // Final Twist desired
      Eigen::Matrix<float, 6, 1> xDual;
      xDual << currPosLeft, currPosRight;
      // TODO object twist not in CTS but in BS! But not multiply by bimanualToCTSMx_ ??
      Eigen::Matrix<float, 6, 1> desTwistCTS = (A * bimanualToCTSMx_ * (xDual - xStarDual) + desTwistObj);
      desTwistCTS.head(3) = desTwistCTS.head(3).normalized() * objDesVel.head(3).norm();

      modulationDSImpactDirDual = bimanualToCTSMx_.inverse() * desTwistCTS;
      modulationDSOtherDirDual = modulationDSImpactDirDual;

    } break;
      // case PLACE: {
      // } break;
      // case PLACETOSS: {
      // } break;
  }

  return {modulationDSImpactDirDual, modulationDSOtherDirDual, velAngDesNominalDual};
}

void DualArmController::computeFinalVelocity(Eigen::Matrix<float, 6, 1>* velDesEELeft,
                                             Eigen::Matrix<float, 6, 1>* velDesEERight) {

  // TODO add grasping point velocity
  std::array<Eigen::Vector3f, NB_ROBOTS> velObstacleAvoidance = computeObstacleAvoidanceEE();

  Eigen::Vector3f desAngVelLeft = velDesEELeft->tail(3);
  Eigen::Vector3f desLinVelLeft =
      velDesEELeft->head(3) - robotLeft_->getToolVectDist().cross(desAngVelLeft) + velObstacleAvoidance[LEFT];
  Eigen::Vector3f desAngVelRight = velDesEERight->tail(3);
  Eigen::Vector3f desLinVelRight =
      velDesEERight->head(3) - robotLeft_->getToolVectDist().cross(desAngVelRight) + velObstacleAvoidance[RIGHT];
  // When release and retract no forces applied
  if (isContact_ && state_ != RELEASE && state_ != PREGRAB) {
    std::array<Eigen::Vector3f, NB_ROBOTS> desLinForceVelSpace = wrenchCtrl_->getAppliedLinForceInVelSpace();
    smoothFactorDesWrench_ = 0.8 * smoothFactorDesWrench_ + 0.2;
    desLinVelLeft = desLinVelLeft + smoothFactorDesWrench_ * desLinForceVelSpace[LEFT];
    desLinVelRight = desLinVelRight + smoothFactorDesWrench_ * desLinForceVelSpace[RIGHT];
  }
  velDesEELeft->head(3) = desLinVelLeft;
  velDesEERight->head(3) = desLinVelRight;

  // TODO
  // Saturate the twist
  *velDesEELeft =
      MathTools::saturateTwist<float>(robotLeft_->getLimitVelLin(), robotLeft_->getLimitVelAng(), *velDesEELeft);
  *velDesEERight =
      MathTools::saturateTwist<float>(robotRight_->getLimitVelLin(), robotRight_->getLimitVelAng(), *velDesEERight);
}

std::array<Eigen::Vector3f, DualArmController::NB_ROBOTS> DualArmController::computeObstacleAvoidanceEE() {
  Eigen::Vector3f velEEAvoidanceLeft = Eigen::Vector3f::Zero();
  Eigen::Vector3f velEEAvoidanceRight = Eigen::Vector3f::Zero();

  Eigen::Matrix4f currPoseLeft = robotLeft_->getWorldToEE();
  Eigen::Matrix4f currPoseRight = robotRight_->getWorldToEE();

  Eigen::Vector3f centerSphereEELeft =
      currPoseLeft.block(0, 3, 3, 1) + (0.5f * minDistanceEE_ - safeRadius_) * currPoseLeft.block(0, 0, 3, 3).col(2);
  Eigen::Vector3f centerSphereEERight =
      currPoseRight.block(0, 3, 3, 1) + (0.5f * minDistanceEE_ - safeRadius_) * currPoseRight.block(0, 0, 3, 3).col(2);

  float distEE = (centerSphereEELeft - centerSphereEERight).norm() - 2.0f * safeRadius_;
  float avoidanceActive = 0.5f * (std::tanh(100.0 * (minDistanceEE_ - distEE)) + 1.0);
  float limitVelLin = robotLeft_->getLimitVelLin();
  velEEAvoidanceLeft =
      -avoidanceActive * limitVelLin * (currPoseRight.block(0, 3, 3, 1) - currPoseLeft.block(0, 3, 3, 1)).normalized();
  velEEAvoidanceRight =
      -avoidanceActive * limitVelLin * (currPoseLeft.block(0, 3, 3, 1) - currPoseRight.block(0, 3, 3, 1)).normalized();

  return {velEEAvoidanceLeft, velEEAvoidanceRight};
}

Eigen::Vector3f
DualArmController::computeLinearVelocity(Eigen::Vector3f currPos, Eigen::Vector3f desPos, Eigen::Vector3f posGain) {
  return -posGain.cwiseProduct(currPos - desPos);
}

Eigen::Vector3f DualArmController::computeAngularVelocity(Eigen::Matrix3f currPoseRotMx,
                                                          Eigen::Matrix3f desPoseRotMx,
                                                          Eigen::Vector3f oriGain) {
  /**
   * Angular velocity
   * M. Bombile and A. Billard, "Capture-point based balance and reactive omnidirectional walking controller,"
   * 2017 IEEE-RAS 17th International Conference on Humanoid Robotics (Humanoids), Birmingham, UK, 2017, pp. 17-24,
   * doi: 10.1109/HUMANOIDS.2017.8239532.
   */

  Eigen::Vector3f vAngDes = Eigen::Vector3f::Zero();

  Eigen::Matrix3f relOriDesCurr = desPoseRotMx.transpose() * currPoseRotMx;
  // Axis-angle representation
  Eigen::AngleAxis<float> axisAngleRelOri(relOriDesCurr);
  float relOriAngle = axisAngleRelOri.angle();
  Eigen::Vector3f relOriAxis = axisAngleRelOri.axis();

  // Compute skewMu and LThetaMu
  Eigen::Matrix3f skewMu;
  skewMu << 0.0, -relOriAxis(2), relOriAxis(1), relOriAxis(2), 0.0, -relOriAxis(0), -relOriAxis(1), relOriAxis(0), 0.0;
  Eigen::Matrix3f LThetaMu = Eigen::Matrix3f::Identity() - (relOriAngle / 2.) * skewMu
      + (1. - (MathTools::sinc<float>(relOriAngle) / pow(MathTools::sinc<float>(relOriAngle / 2), 2.))) * skewMu
          * skewMu;

  // Error
  Eigen::Vector3f errorOri = relOriAxis * relOriAngle;

  // Desired velocity
  vAngDes = -(LThetaMu * currPoseRotMx.transpose()).inverse() * oriGain.cwiseProduct(errorOri);

  return vAngDes;
}

std::array<Eigen::Matrix<float, 6, 1>, DualArmController::NB_ROBOTS>
DualArmController::computeNominalDS(const Eigen::Matrix4f desPoseLeft,
                                    const Eigen::Matrix4f desPoseRight,
                                    bool isAbsCoupling,
                                    bool isRelCoupling) {
  // TODO errorRelLin_ kept in memory. Should be argument or not?

  Eigen::Matrix4f currPoseLeft = robotLeft_->getWorldToEE();
  Eigen::Matrix4f currPoseRight = robotRight_->getWorldToEE();

  // 1. Adjust the desired orientation using slerp interpolation to orient progressively
  Eigen::Matrix4f finalDesPoseLeft = desPoseLeft;
  float slerpWeight = 1.0f - std::tanh(2.0f * errorRelLin_.norm());
  finalDesPoseLeft.block<3, 3>(0, 0) =
      MathTools::slerpMx<float>(currPoseLeft.block<3, 3>(0, 0), desPoseLeft.block<3, 3>(0, 0), slerpWeight);
  Eigen::Matrix4f finalDesPoseRight = desPoseRight;
  finalDesPoseRight.block<3, 3>(0, 0) =
      MathTools::slerpMx<float>(currPoseRight.block<3, 3>(0, 0), desPoseRight.block<3, 3>(0, 0), slerpWeight);
  // TODO Needed?
  // if (qd[k].dot(qdPrev[k]) < 0.0f) { qd[k] *= -1.0f; }
  // qdPrev[k] = qd[k];

  // 2. Absolute desired velocity
  Eigen::Matrix<float, 6, 1> velAbs;
  Eigen::Matrix4f absCurrPose = MathTools::getAbsoluteTransformMx<float>(currPoseLeft, currPoseRight);
  Eigen::Matrix4f absDesPose = MathTools::getAbsoluteTransformMx<float>(finalDesPoseLeft, finalDesPoseRight);
  if (isAbsCoupling) {
    float couplingAbsWithRel = MathTools::computeCouplingFactor<float>(errorRelLin_, 50.0f, 0.01f, 1.0f, true);
    absDesPose = (1 - couplingAbsWithRel) * absCurrPose + couplingAbsWithRel * absDesPose;
  }
  Eigen::Vector3f errorAbsPos = absCurrPose.block<3, 1>(0, 3) - absDesPose.block<3, 1>(0, 3);
  velAbs.head(3) = -(nominalMotionAbsGain_.head(3)).cwiseProduct(errorAbsPos);
  float couplingFactAbs = MathTools::computeCouplingFactor<float>(errorAbsPos, 50.0f, 0.02f, 1.0f, false);
  Eigen::Matrix3f desRotMxAbs =
      MathTools::slerpMx<float>(absCurrPose.block<3, 3>(0, 0), absDesPose.block<3, 3>(0, 0), couplingFactAbs);
  velAbs.tail(3) = computeAngularVelocity(absCurrPose.block<3, 3>(0, 0), desRotMxAbs, nominalMotionAbsGain_.tail(3));

  // 3. Relative desired velocity
  Eigen::Matrix<float, 6, 1> velRel;
  Eigen::Matrix4f relCurrPose = MathTools::getRelativeTransform<float>(currPoseLeft, currPoseRight);
  Eigen::Matrix4f relDesPose = MathTools::getRelativeTransform<float>(finalDesPoseLeft, finalDesPoseRight);
  if (isRelCoupling) {
    Eigen::Matrix4f relStandbyPose =
        MathTools::getRelativeTransform<float>(robotLeft_->getWorldToStandby(), robotRight_->getWorldToStandby());
    // Z-Direction: add 30cm from desired position for the pre-desired position
    Eigen::Matrix4f relPreDesPose = relDesPose;
    relPreDesPose(1, 3) = relDesPose(1, 3) / fabs(relDesPose(1, 3)) * (fabs(relDesPose(1, 3)) + 0.30f);
    // Coupling factor using absolute error -> First reach the absolute position and then grab.
    float couplingFactRel = MathTools::computeCouplingFactor<float>(errorAbsPos, 300.0f, 0.08f, 1.0f, true);
    // Coupling factor with absolute error parallel to the object side
    Eigen::Vector3f errAbsObjFrame = object_->getWorldToObj().block<3, 3>(0, 0).transpose() * errorAbsPos;
    Eigen::Vector3f errAbsObjFrameParallel = Eigen::Vector3f(errAbsObjFrame(0), 0.0f, errAbsObjFrame(2));
    float couplingFactAperture =
        MathTools::computeCouplingFactor<float>(errAbsObjFrameParallel, 100.0f, 0.06f, 1.0f, true);
    relDesPose.block<3, 1>(0, 3) = couplingFactRel
            * (couplingFactAperture * relDesPose.block<3, 1>(0, 3)
               + (1.0f - couplingFactAperture) * relPreDesPose.block<3, 1>(0, 3))
        + (1.0f - couplingFactRel) * relStandbyPose.block<3, 1>(0, 3);
  }

  errorRelLin_ = relCurrPose.block<3, 1>(0, 3) - relDesPose.block<3, 1>(0, 3);
  velRel.head(3) = -nominalMotionRelGain_.head(3).cwiseProduct(errorRelLin_);
  velRel.tail(3) = computeAngularVelocity(relCurrPose.block<3, 3>(0, 0),
                                          relDesPose.block<3, 3>(0, 0),
                                          nominalMotionRelGain_.tail(3));

  // 4. Convert to bimanual space
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> velDes = CooperativeToBimanualSpace(velAbs, velRel);

  // 5. Compute angular velocity
  velDes[LEFT].tail(3) = computeAngularVelocity(currPoseLeft.block<3, 3>(0, 0),
                                                finalDesPoseLeft.block<3, 3>(0, 0),
                                                nominalMotionFinalOriGain_);
  velDes[RIGHT].tail(3) = computeAngularVelocity(currPoseRight.block<3, 3>(0, 0),
                                                 finalDesPoseRight.block<3, 3>(0, 0),
                                                 nominalMotionFinalOriGain_);

  // 6. Saturate the twist
  velDes[LEFT] =
      MathTools::saturateTwist<float>(robotLeft_->getLimitVelLin(), robotLeft_->getLimitVelAng(), velDes[LEFT]);
  velDes[RIGHT] =
      MathTools::saturateTwist<float>(robotRight_->getLimitVelLin(), robotRight_->getLimitVelAng(), velDes[RIGHT]);

  return velDes;
}

std::array<Eigen::Matrix<float, 6, 1>, DualArmController::NB_ROBOTS>
DualArmController::CooperativeToBimanualSpace(Eigen::Matrix<float, 6, 1> velAbs, Eigen::Matrix<float, 6, 1> velRel) {
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> vel;
  vel.fill(Eigen::Matrix<float, 6, 1>::Zero());

  Eigen::Matrix<float, 12, 12> CoopToBimMx;
  CoopToBimMx.topLeftCorner(6, 6) = Eigen::Matrix<float, 6, 6>::Identity();
  CoopToBimMx.topRightCorner(6, 6) = -0.5 * Eigen::Matrix<float, 6, 6>::Identity();
  CoopToBimMx.bottomLeftCorner(6, 6) = Eigen::Matrix<float, 6, 6>::Identity();
  CoopToBimMx.bottomRightCorner(6, 6) = 0.5 * Eigen::Matrix<float, 6, 6>::Identity();

  vel[LEFT] = CoopToBimMx.topLeftCorner(6, 6) * velAbs + CoopToBimMx.topRightCorner(6, 6) * velRel;
  vel[RIGHT] = CoopToBimMx.bottomLeftCorner(6, 6) * velAbs + CoopToBimMx.bottomRightCorner(6, 6) * velRel;

  return vel;
}

void DualArmController::updateBaseImpact() {

  // 1. Compute direction of desired linear velocity at the object desired pose
  Eigen::Matrix4f currObjectPose = object_->getWorldToObj();
  // WHY ONLY RELEASE POSE FROM TOSSING?????
  Eigen::Matrix4f desObjectPose = MathTools::poseToHomogenousMx<float>(posObjdesTask_[THROW], quatObjdesTask_[THROW]);
  Eigen::Vector3f desObjVelLin =
      desVelLinTossNorm_ * (posObjdesTask_[THROW] - currObjectPose.block<3, 1>(0, 3)).normalized();
  Eigen::Matrix3f baseDesMotionDir = MathTools::createOrthonormalMatrixFromVector<float>(desObjVelLin);

  // 2. Compute object desired twist to finally get to the desired pose with the desired velocity
  Eigen::Matrix<float, 6, 1> objDesVel =
      computeObjectDesiredVel(currObjectPose, desObjectPose, baseDesMotionDir, desObjVelLin);

  // 3. Compute impact direction
  std::array<Eigen::Vector3f, NB_ROBOTS> normalToGraspPose = object_->getNormalToGraspPose();
  Eigen::Vector3f impactDirLeft = getImpactDirection(objDesVel.head(3), normalToGraspPose[LEFT]);
  Eigen::Vector3f impactDirRight = getImpactDirection(objDesVel.head(3), normalToGraspPose[RIGHT]);

  // 4. Impact desired
  desVelImpactLeft_ = velImpactDesNorm_ * impactDirLeft;
  desVelImpactRight_ = velImpactDesNorm_ * impactDirRight;

  // 5. Create base using impact direction
  baseImpactLeft_ = MathTools::createOrthonormalMatrixFromVector<float>(impactDirLeft);
  baseImpactRight_ = MathTools::createOrthonormalMatrixFromVector<float>(impactDirRight);
}

Eigen::Vector3f DualArmController::computeModulationActivations(Eigen::Vector3f currPos,
                                                                Eigen::Vector3f desPos,
                                                                Eigen::Matrix3f baseDir,
                                                                Eigen::Vector3f deltaModulation,
                                                                Eigen::Vector3f xDistModulation,
                                                                Eigen::Vector3f gainModulation) {

  Eigen::Vector3f xtRadial = desPos + baseDir * Eigen::Vector3f(xDistModulation[RADIAL], 0.0f, 0.0f);
  Eigen::Vector3f xtNormal = desPos + baseDir * Eigen::Vector3f(xDistModulation[NORMAL], 0.0f, 0.0f);
  Eigen::Vector3f xtTangent = desPos + baseDir * Eigen::Vector3f(xDistModulation[TANGENT], 0.0f, 0.0f);

  float gammaRadial = (currPos - xtRadial).norm();
  float gammaNormal = (baseDir.transpose() * (currPos - xtNormal)).tail(2).norm();
  float gammaTangent = (baseDir.transpose() * (currPos - xtTangent)).head(1).norm();

  // Modulation term
  float phi_radial = 0.5f * (std::tanh(gainModulation[RADIAL] * (deltaModulation[RADIAL] - gammaRadial)) + 1.0f);
  float phi_normal = 0.5f * (std::tanh(gainModulation[NORMAL] * (deltaModulation[NORMAL] - gammaNormal)) + 1.0f);
  float phi_tangent = 0.5f * (std::tanh(gainModulation[TANGENT] * (deltaModulation[TANGENT] - gammaTangent)) + 1.0f);

  return Eigen::Vector3f(phi_radial, phi_normal, phi_tangent);
}

Eigen::Matrix3f DualArmController::computeModulationMatrix(Eigen::Matrix3f baseMotionDir,
                                                           Eigen::Vector3f nominalDS,
                                                           Eigen::Vector3f modulationDSImpactDir,
                                                           Eigen::Vector3f modulationDSOtherDir,
                                                           float activation) {

  Eigen::Matrix3f lambdaMx = Eigen::MatrixXf::Zero(3, 3);

  Eigen::Vector3f betaJ = (nominalDS.transpose() * baseMotionDir) / (nominalDS.transpose() * nominalDS + 1e-10);

  lambdaMx(0, 0) =
      activation * (baseMotionDir.col(0).transpose() * modulationDSImpactDir * betaJ(0)).value() + (1.0f - activation);
  lambdaMx(0, 1) = activation * (baseMotionDir.col(0).transpose() * modulationDSImpactDir * betaJ(1)).value();
  lambdaMx(0, 2) = activation * (baseMotionDir.col(0).transpose() * modulationDSImpactDir * betaJ(2)).value();

  lambdaMx(1, 0) = activation * (baseMotionDir.col(1).transpose() * modulationDSOtherDir * betaJ(0)).value();
  lambdaMx(1, 1) =
      activation * (baseMotionDir.col(1).transpose() * modulationDSOtherDir * betaJ(1)).value() + (1.0f - activation);
  lambdaMx(1, 2) = activation * (baseMotionDir.col(1).transpose() * modulationDSOtherDir * betaJ(2)).value();

  lambdaMx(2, 0) = activation * (baseMotionDir.col(2).transpose() * modulationDSOtherDir * betaJ(0)).value();
  lambdaMx(2, 1) = activation * (baseMotionDir.col(2).transpose() * modulationDSOtherDir * betaJ(1)).value();
  lambdaMx(2, 2) =
      activation * (baseMotionDir.col(2).transpose() * modulationDSOtherDir * betaJ(2)).value() + (1.0f - activation);

  return baseMotionDir * lambdaMx * baseMotionDir.transpose();
}

Eigen::Matrix<float, 6, 1> DualArmController::computeObjectDesiredVel(Eigen::Matrix4f currObjectPose,
                                                                      Eigen::Matrix4f desObjectPose,
                                                                      Eigen::Matrix3f baseDesMotionDir,
                                                                      Eigen::Vector3f desObjVelLin) {

  // Linear Velocity from paper equation 1.
  Eigen::Matrix<float, 6, 1> objDesVel = Eigen::Matrix<float, 6, 1>::Zero();

  Eigen::Vector3f activations = computeModulationActivations(currObjectPose.block<3, 1>(0, 3),
                                                             desObjectPose.block<3, 1>(0, 3),
                                                             baseDesMotionDir,
                                                             deltaModulationObject_,
                                                             xDistModulationObject_,
                                                             gainModulationObject_);

  Eigen::Vector3f xtNormal =
      desObjectPose.block<3, 1>(0, 3) + baseDesMotionDir * Eigen::Vector3f(xDistModulationObject_[NORMAL], 0.0f, 0.0f);

  // X* from paper equation 9
  Eigen::Vector3f modulationDSOtherDir =
      stiffnessModulationMxObject_[OTHER_DIR] * (currObjectPose.block<3, 1>(0, 3) - xtNormal);
  float gamma = activations[RADIAL] * activations[NORMAL];
  Eigen::Vector3f xStar = (1.0 - gamma) * xtNormal
      + gamma * (currObjectPose.block<3, 1>(0, 3) - stiffnessModulationMxObject_[IMPACT_DIR] * desObjVelLin);
  Eigen::Vector3f modulationDSImpactDir =
      stiffnessModulationMxObject_[IMPACT_DIR] * (currObjectPose.block<3, 1>(0, 3) - xStar);

  Eigen::Matrix3f modulationMX = computeModulationMatrix(baseDesMotionDir,
                                                         modulationDSOtherDir,
                                                         modulationDSImpactDir,
                                                         modulationDSOtherDir,
                                                         activations[RADIAL]);

  // TODO Why alpha?
  Eigen::Vector3f nominalDS = stiffnessModulationMxObject_[IMPACT_DIR] * (currObjectPose.block<3, 1>(0, 3) - xtNormal);
  float alpha = 0.3f;
  objDesVel.head(3) = (1.f - alpha) * modulationMX * modulationDSOtherDir + alpha * nominalDS;

  // Angular Velocity from paper "orientation control" but revisited
  Eigen::Matrix3f relOriDesCurr = desObjectPose.block<3, 3>(0, 0).transpose() * currObjectPose.block<3, 3>(0, 0);
  // Axis-angle representation
  Eigen::AngleAxis<float> axisAngleRelOri(relOriDesCurr);
  Eigen::Vector3f errorOri = axisAngleRelOri.axis() * axisAngleRelOri.angle();
  // TODO WHY ?
  objDesVel.tail(3) = stiffnessModulationMxObject_[IMPACT_DIR] * errorOri;

  // Smoothly transition from the previous desired velocity to the current desired velocity
  float beta = 0.10f;
  objectRefSmoothVelLin_ = (1.0f - beta) * objectRefSmoothVelLin_ + beta * desObjVelLin.norm();
  objDesVel.head(3) = objDesVel.head(3).normalized() * objectRefSmoothVelLin_;

  // Saturate the twist
  objDesVel = MathTools::saturateTwist<float>(object_->getLimitVelLin(), object_->getLimitVelAng(), objDesVel);

  return objDesVel;
}

Eigen::Vector3f DualArmController::getImpactDirection(Eigen::Vector3f objDesVelLin, Eigen::Vector3f objNormalVect) {

  Eigen::Matrix3f basisNormDesVel = MathTools::createOrthonormalMatrixFromPlan<float>(objDesVelLin, objNormalVect);

  float projZ = objDesVelLin.transpose() * basisNormDesVel.col(2);
  float projX = objDesVelLin.transpose() * objNormalVect;
  float theta = std::atan2(projZ, projX);
  if (fabs(theta) >= M_PI / 180.f * maxImpactAngle_) { theta = theta / fabs(theta) * M_PI / 180.f * maxImpactAngle_; }

  Eigen::Vector3f impactDir = basisNormDesVel * Eigen::Vector3f(std::cos(theta), 0.0f, std::sin(theta));
  return impactDir.normalized();
}

float DualArmController::computeScalerLinVelReachNorm(float previousReachVelNorm,
                                                      float desVelImpactNorm,
                                                      float modulatedDSNorm,
                                                      float nominalDSNorm) {

  float couplingFact =
      MathTools::computeCouplingFactor<float>(computeAbsoluteErrorParallelObject(), 50.0f, 0.03f, 1.2f, true);

  if (reachType_ == MODULATED) {
    float alpha = 0.10f;
    previousReachVelNorm = (1.0f - alpha) * previousReachVelNorm
        + alpha * ((1.0f - couplingFact) * modulatedDSNorm + couplingFact * desVelImpactNorm);

  } else if (reachType_ == VEL_NORM_IMPACT) {
    previousReachVelNorm = desVelImpactNorm;
  } else {
    float alpha = 0.10f;
    previousReachVelNorm = (1.0f - alpha) * previousReachVelNorm
        + alpha * ((1.0f - couplingFact) * nominalDSNorm + couplingFact * desVelImpactNorm);
  }

  return previousReachVelNorm;
}

Eigen::Vector3f DualArmController::computeAbsoluteErrorParallelObject() {
  Eigen::Vector3f objNormalLeft = object_->getWorldToGraspPose()[LEFT].block<3, 1>(0, 2);
  Eigen::Matrix3f projPerpendicular = Eigen::Matrix3f::Identity() - objNormalLeft * objNormalLeft.transpose();

  Eigen::Vector3f errorAbs = object_->getWorldToObj().block<3, 1>(0, 3)
      - 0.5f * (robotLeft_->getWorldToEE().block<3, 1>(0, 3) + robotRight_->getWorldToEE().block<3, 1>(0, 3));

  return projPerpendicular * errorAbs;
}

bool DualArmController::isTaskDone() {

  Eigen::Vector3f currPosLeft = robotLeft_->getWorldToEE().block<3, 1>(0, 3);
  Eigen::Vector3f currPosRight = robotRight_->getWorldToEE().block<3, 1>(0, 3);
  std::array<Eigen::Matrix4f, NB_ROBOTS> desGraspPoseEndTask = object_->getDesTaskEndGraspPoseMx();
  bool robotSide = (currPosLeft - desGraspPoseEndTask[LEFT].block<3, 1>(0, 3)).norm() < tolReleaseRobot_
      && (currPosRight - desGraspPoseEndTask[RIGHT].block<3, 1>(0, 3)).norm() < tolReleaseRobot_;

  Eigen::Vector3f objectCurrPos = object_->getWorldToObj().block<3, 1>(0, 3);
  Eigen::Vector3f objectDesPos = object_->getWorldToDesPose().block<3, 1>(0, 3);
  bool objectSide = (objectCurrPos - objectDesPos).norm() < tolReleaseObj_;

  return robotSide || objectSide;
}

void DualArmController::updateTask() {

  switch (task_) {
    case LIFT: {
      object_->setDesPoseMx(MathTools::poseToHomogenousMx<float>(posObjdesTask_[LIFT], quatObjdesTask_[LIFT]));
    } break;
    case THROW: {
      object_->setDesPoseMx(MathTools::poseToHomogenousMx<float>(posObjdesTask_[THROW], quatObjdesTask_[THROW]));
    } break;
    case PLACE: {
      object_->setDesPoseMx(MathTools::poseToHomogenousMx<float>(posObjdesTask_[PLACE], quatObjdesTask_[PLACE]));
    } break;
    case PLACETOSS: {
      object_->setDesPoseMx(MathTools::poseToHomogenousMx<float>(posObjdesTask_[PLACE], quatObjdesTask_[PLACE]));
    } break;
  }
}

void DualArmController::resetVariableTasks() {
  objectRefSmoothVelLin_ = velImpactDesNorm_;
  velRefLinSmoothLeft_ = 0.0;
  velRefLinSmoothRight_ = 0.0;
  isContact_ = false;
  pregrabCtrl_->resetState();
}

void DualArmController::updateContact(Eigen::Vector3f contactDirLeft,
                                      Eigen::Vector3f contactDirRight,
                                      Eigen::Matrix4f desPoseLeft,
                                      Eigen::Matrix4f desPoseRight) {

  // std::array<Eigen::Matrix4f, NB_ROBOTS> worldToGraspPose = object_->getWorldToGraspPose();
  Eigen::Vector3f currPoseLeft = robotLeft_->getWorldToEE().block<3, 1>(0, 3);
  Eigen::Vector3f currPoseRight = robotRight_->getWorldToEE().block<3, 1>(0, 3);

  // Eigen::Vector3f contactDirLeft, contactDirRight;
  // Eigen::Matrix4f desPoseLeft, desPoseRight;
  // if (state_ == PREGRAB) {
  //   contactDirLeft = Eigen::Vector3f(0.0, 0.0, 1.0);
  //   contactDirRight = Eigen::Vector3f(0.0, 0.0, 1.0);
  // } else {
  //   contactDirLeft = worldToGraspPose[LEFT].block<3, 3>(0, 0).col(2);
  //   contactDirRight = worldToGraspPose[RIGHT].block<3, 3>(0, 0).col(2);
  // }

  // Contact from Force POV
  std::pair<bool, bool> contactForceLeft = robotLeft_->isNormalForceDetected(
      contactDirLeft);// {True if normal Force > th, True if the normal force average > th}
  std::pair<bool, bool> contactForceRight = robotLeft_->isNormalForceDetected(contactDirRight);

  bool contactForce =
      (contactForceLeft.first || contactForceRight.first) && (contactForceLeft.second || contactForceRight.second);

  // Contact from distance POV

  // TODO REMOVE
  // Eigen::Vector3f errorPosLeft =
  //     worldToGraspPose[LEFT].block<3, 3>(0, 0).transpose() * (worldToGraspPose[LEFT].block<3, 1>(0, 3) - currPoseLeft);
  // Eigen::Vector3f errorPosRight = worldToGraspPose[RIGHT].block<3, 3>(0, 0).transpose()
  //     * (worldToGraspPose[RIGHT].block<3, 1>(0, 3) - currPoseRight);
  // Eigen::Vector3f errorAbsPos = MathTools::getAbsoluteTransformVect<float>(worldToGraspPose[LEFT].block<3, 1>(0, 3),
  //                                                                          worldToGraspPose[RIGHT].block<3, 1>(0, 3))
  //     - MathTools::getAbsoluteTransformVect<float>(currPoseLeft, currPoseRight);

  Eigen::Vector3f errorPosLeft =
      desPoseLeft.block<3, 3>(0, 0).transpose() * (desPoseLeft.block<3, 1>(0, 3) - currPoseLeft);
  Eigen::Vector3f errorPosRight =
      desPoseRight.block<3, 3>(0, 0).transpose() * (desPoseRight.block<3, 1>(0, 3) - currPoseRight);
  Eigen::Vector3f errorAbsPos =
      MathTools::getAbsoluteTransformVect<float>(desPoseLeft.block<3, 1>(0, 3), desPoseRight.block<3, 1>(0, 3))
      - MathTools::getAbsoluteTransformVect<float>(currPoseLeft, currPoseRight);

  // TODO && OU || CHECK IF OK
  bool contactPos = errorAbsPos.norm() < tolDistToContactAbs_ && (fabs(errorPosRight(2)) <= tolDistToGraspPos_)
      && (fabs(errorPosLeft(2)) <= tolDistToGraspPos_);

  // Final contact state
  isContact_ = contactForce && contactPos;

  // TODO put somewhere else?
  if (isContact_) {
    smoothFactorDesWrench_ = 0.0;
    wrenchCtrl_->resetDesiredWrench();
  }
}

void DualArmController::updateKeyboardControl() {

  KeyboardInteraction::nonBlock(1);

  if (KeyboardInteraction::khBit() != 0) {
    char keyboardCommand = fgetc(stdin);
    fflush(stdin);

    switch (keyboardCommand) {
      case 'q': {
        state_ = HOME;
        std::cout << "[DualArmController] - Keyboard HOME " << std::endl;
      } break;
      case 'r': {
        state_ = REACH;
        std::cout << "[DualArmController] - Keyboard REACH " << std::endl;
      } break;
      case 'l': {
        task_ = LIFT;
        std::cout << "[DualArmController] - Keyboard LIFT " << std::endl;
      } break;
      case 't': {
        task_ = THROW;
        std::cout << "[DualArmController] - Keyboard THROW " << std::endl;
      } break;
      case 'm': {
        state_ = PREGRAB;
        std::cout << "[DualArmController] - Keyboard PREGRABBING MANOEUVER " << std::endl;
      } break;
      case 'n': {
        state_ = HOME;
        std::cout << "[DualArmController] - Keyboard NEW LOG FILE " << std::endl;
        // Close log file
        loggingData_->closeFiles();
        // Deletes the existing pointer
        loggingData_.reset();
        // Create a new instance
        loggingData_ = std::make_unique<LogData>(dataFolderPath_, yamlFileName_);
      } break;
    }
  }
  KeyboardInteraction::nonBlock(0);
}

void DualArmController::computeSafeRadius() {
  Eigen::Vector2f P1 = Eigen::Vector2f(0.f, 0.05f);
  Eigen::Vector2f P2 = Eigen::Vector2f(0.f, -0.05f);
  Eigen::Vector2f P3 = Eigen::Vector2f(0.04f, 0.f);
  Eigen::Matrix3f deltaMx, xCoordCircumCenter, yCoordCircumCenter;
  deltaMx << P1(0), P1(1), 1, P2(0), P2(1), 1, P3(0), P3(1), 1;
  xCoordCircumCenter << pow(P1(0), 2) + pow(P1(1), 2), P1(1), 1, pow(P2(0), 2) + pow(P2(1), 2), P2(1), 1,
      pow(P3(0), 2) + pow(P3(1), 2), P3(1), 1;
  yCoordCircumCenter << pow(P1(0), 2) + pow(P1(1), 2), P1(0), 1, pow(P2(0), 2) + pow(P2(1), 2), P2(0), 1,
      pow(P3(0), 2) + pow(P3(1), 2), P3(0), 1;
  float delta = 2 * deltaMx.determinant();
  Eigen::Vector2f centerSphereXZ =
      Eigen::Vector2f(1 / delta * xCoordCircumCenter.determinant(), -1 / delta * yCoordCircumCenter.determinant());
  safeRadius_ = centerSphereXZ.norm();
}

void DualArmController::logDataInFiles() {

  std::vector<std::string> robotLeftData = robotLeft_->getDataToLog();
  std::vector<std::string> robotRightData = robotRight_->getDataToLog();
  std::vector<std::string> objectData = object_->getDataToLog();
  std::vector<std::string> wrenchCtrl = wrenchCtrl_->getDataToLog();
  std::vector<std::string> controller = getDataToLog();
  std::vector<std::string> pregrabCtrl = pregrabCtrl_->getDataToLog();

  loggingData_->writeData(robotLeftData, robotRightData, objectData, wrenchCtrl, controller, pregrabCtrl);
}

std::vector<std::string> DualArmController::getDataToLog() {

  return {std::to_string(cycleCount_ * dt_),
          stateMap_[state_],
          taskMap_[task_],
          std::to_string(isContact_),
          LogTools::eigenToStr<float>(velDesEE_[LEFT]),
          LogTools::eigenToStr<float>(velDesEE_[RIGHT])};
}

void DualArmController::finish() {

  // Close log file
  loggingData_->closeFiles();
}

// Debug purpose
std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> DualArmController::getWorldToPregrabTiltPoint() {
  std::array<Eigen::Matrix4f, NB_ROBOTS> objToTiltPoint = pregrabCtrl_->getObjToTiltingPoint();
  Eigen::Matrix4f worldToObj = object_->getWorldToObj();
  return {worldToObj * objToTiltPoint[LEFT], worldToObj * objToTiltPoint[RIGHT]};
};
std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> DualArmController::getWorldToPregrabTiltAuxPoint() {
  std::array<Eigen::Matrix4f, NB_ROBOTS> objToAuxTiltPoint = pregrabCtrl_->getObjToAuxiliaryPoint();
  Eigen::Matrix4f worldToObj = object_->getWorldToObj();
  return {worldToObj * objToAuxTiltPoint[LEFT], worldToObj * objToAuxTiltPoint[RIGHT]};
};
std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> DualArmController::getWorldToPregrabTiltAuxSidePoint() {
  std::array<Eigen::Matrix4f, NB_ROBOTS> objToAuxSideTiltPoint = pregrabCtrl_->getObjToAuxiliarySidePoint();
  Eigen::Matrix4f worldToObj = object_->getWorldToObj();
  return {worldToObj * objToAuxSideTiltPoint[LEFT], worldToObj * objToAuxSideTiltPoint[RIGHT]};
};