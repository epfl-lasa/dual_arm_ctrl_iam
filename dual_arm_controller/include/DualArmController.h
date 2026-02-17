
/**
 *
 * @file DualArmController.h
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
#include <memory>

#include "LogData.h"
#include "ObjectState.h"
#include "RobotState.h"
#include "WrenchController.h"

#include "PreGrabController.h"
#include "keyboard_interaction.h"
#include "math_tools.h"
#include "yaml_tools.h"

class DualArmController {
public:
  enum WhichRobot { LEFT = 0, RIGHT = 1, NB_ROBOTS };

  /**
   * @brief Constructor.
   */
  DualArmController(std::string yamlFileName,
                    std::string yamlFileNamePregrab,
                    std::shared_ptr<RobotState> robotRight,
                    std::shared_ptr<RobotState> robotLeft,
                    std::shared_ptr<ObjectState> object,
                    float frequency);

  /**
   * @brief Destructor.
   */
  ~DualArmController() = default;

  void computeCommands(Eigen::Matrix<float, 6, 1>* velDesEELeft, Eigen::Matrix<float, 6, 1>* velDesEERight);
  /**
   * @brief Compute the desired twist for the left and right robot to go to their standby position.
   * @param velDesEELeft Pointer to the desired twist for the left robot.
   * @param velDesEERight Pointer to the desired twist for the right robot.
   */
  void computeAsyncMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft, Eigen::Matrix<float, 6, 1>* velDesEERight);

  /**
   * @brief Compute the desired twist for the left and right robot to reach the grasping points of an object
   * @param velDesEELeft Pointer to the desired twist for the left robot.
   * @param velDesEERight Pointer to the desired twist for the right robot.
   */
  void reachMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft, Eigen::Matrix<float, 6, 1>* velDesEERight);

  /**
   * @brief Compute the desired twist for the left and right robot to release the object and go to their standby position.
   * @param velDesEELeft Pointer to the desired twist for the left robot.
   * @param velDesEERight Pointer to the desired twist for the right robot.
   */
  void releaseMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft, Eigen::Matrix<float, 6, 1>* velDesEERight);

  /**
   * @brief Compute the desired twist for the left and right robot to achieve the current task.
   * @param velDesEELeft Pointer to the desired twist for the left robot.
   * @param velDesEERight Pointer to the desired twist for the right robot.
   */
  void taskMotion(Eigen::Matrix<float, 6, 1>* velDesEELeft, Eigen::Matrix<float, 6, 1>* velDesEERight);

  void finish();

  void getDesWrench(Eigen::Matrix<float, 6, 1>* wrenchDesEELeft, Eigen::Matrix<float, 6, 1>* wrenchDesEERight);

  void setTiltAngle(float tiltAngle) { pregrabCtrl_->setTiltAngle(tiltAngle); }

  // Debug purpose
  std::array<Eigen::Vector3f, NB_ROBOTS> getXtNormal() { return xtNormal_; };
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> getVelDesEE() { return velDesEE_; };
  std::array<Eigen::Vector3f, NB_ROBOTS> getDesVelImpact() { return {desVelImpactLeft_, desVelImpactRight_}; };
  Eigen::Vector3f getDeltaModulationRobot() { return deltaModulationRobot_; };
  std::array<Eigen::Vector3f, DualArmController::NB_ROBOTS> getXtRadialRobot() { return xtRadialRobot_; };
  bool getIsContact() { return isContact_; };
  std::array<Eigen::Vector3f, NB_ROBOTS> getAppliedLinForceInVelSpaceDualCtrl() {
    return wrenchCtrl_->getAppliedLinForceInVelSpace();
  };
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> getWorldToPregrabTiltPoint();
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> getWorldToPregrabTiltAuxPoint();
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> getWorldToPregrabTiltAuxSidePoint();
  int getState() { return state_; };
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> getDesPose() { return pregrabCtrl_->getDesPose(); }
  float getDesTiltAngle() { return pregrabCtrl_->getDesTiltAngle(); }
  Eigen::Matrix4f getWorldToTiltFrame() { return pregrabCtrl_->getWorldToTiltFrame(); }
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> getRegrabPose() { return pregrabCtrl_->getRegrabPose(); }
  std::array<Eigen::Matrix4f, DualArmController::NB_ROBOTS> getRetractPose() { return pregrabCtrl_->getRetractPose(); }

private:
  enum State { HOME = 0, PREGRAB = 1, REACH = 2, TASK = 3, RELEASE = 4 };
  enum Task { LIFT = 0, THROW = 1, PLACE = 2, PLACETOSS = 3, TASK_COUNT };
  enum ModulationActivation { RADIAL = 0, NORMAL = 1, TANGENT = 2 };
  enum MotionDirection { IMPACT_DIR = 0, OTHER_DIR = 1, NB_MODULATED_DIR };
  enum ReachType { MODULATED = 0, VEL_NORM_IMPACT = 1, NOMINAL = 2 };

  State state_ = HOME;
  Task task_ = LIFT;
  ReachType reachType_ = NOMINAL;

  std::shared_ptr<RobotState> robotRight_;
  std::shared_ptr<RobotState> robotLeft_;
  std::shared_ptr<ObjectState> object_;
  std::unique_ptr<WrenchController> wrenchCtrl_;
  std::unique_ptr<LogData> loggingData_;
  std::unique_ptr<PreGrabController> pregrabCtrl_;

  // Gains
  Eigen::Vector3f asyncPosGain_[NB_ROBOTS] = {Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()};
  Eigen::Vector3f asyncOriGain_[NB_ROBOTS] = {Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero()};
  Eigen::Matrix<float, 6, 1> nominalMotionAbsGain_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> nominalMotionRelGain_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Vector3f nominalMotionFinalOriGain_ = Eigen::Vector3f::Zero();
  Eigen::Matrix<float, 6, 1> modulatedMotionLiftPosGain_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> liftObjectGain_ = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> modulatedMotionThrowPosGain_ = Eigen::Matrix<float, 6, 1>::Zero();

  // Tasks
  std::array<Eigen::Vector3f, TASK_COUNT> posObjdesTask_;
  std::array<Eigen::Quaternionf, TASK_COUNT> quatObjdesTask_;
  float desVelLinTossNorm_ = 0.0f;

  // Nominal DS
  Eigen::Vector3f errorRelLin_ = Eigen::Vector3f::Ones();

  // Modulation DS
  Eigen::Vector3f deltaModulationRobot_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f xDistModulationRobot_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f gainModulationRobot_ = Eigen::Vector3f::Zero();

  Eigen::Vector3f deltaModulationObject_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f xDistModulationObject_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f gainModulationObject_ = Eigen::Vector3f::Zero();
  Eigen::Vector2f stiffnessModulationMxObject_ = Eigen::Vector2f::Zero();

  Eigen::Matrix3f baseImpactLeft_ = Eigen::Matrix3f::Zero();
  Eigen::Matrix3f baseImpactRight_ = Eigen::Matrix3f::Zero();
  Eigen::Vector3f desVelImpactLeft_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f desVelImpactRight_ = Eigen::Vector3f::Zero();

  Eigen::Matrix<float, 6, 6> bimanualToCTSMx_ = Eigen::Matrix<float, 6, 6>::Identity();
  Eigen::Matrix<float, 6, 1> modulatedMotionReachPosGain_ = Eigen::Matrix<float, 6, 1>::Zero();
  float velRefLinSmoothLeft_ = 0.0f;
  float velRefLinSmoothRight_ = 0.0f;

  // Tolerances
  float tolReleaseRobot_ = 0.0;
  float tolReleaseObj_ = 0.0;

  // Impact
  float velImpactDesNorm_ = 0.0f;
  float objectRefSmoothVelLin_ = 0.0f;
  float maxImpactAngle_ = 0.0f;

  // Contact
  bool isContact_ = false;
  float tolDistToGraspPos_ = 0.0;
  float tolDistToContactAbs_ = 0.0;

  // Wrench
  float smoothFactorDesWrench_ = 0.0;

  // Obstacle avoidance EE
  float minDistanceEE_ = 10.0;
  float safeRadius_ = 0.0;

  // Data logging
  float dt_ = 0.0;
  int cycleCount_ = 0;
  std::string dataFolderPath_ = "";
  std::string yamlFileName_ = "";

  // Debug purpose
  std::array<Eigen::Vector3f, NB_ROBOTS> xtNormal_;
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> velDesEE_;
  std::array<Eigen::Vector3f, NB_ROBOTS> xtRadialRobot_;
  std::map<State, std::string> stateMap_ = {{HOME, "HOME"},
                                            {PREGRAB, "PREGRAB"},
                                            {REACH, "REACH"},
                                            {TASK, "TASK"},
                                            {RELEASE, "RELEASE"}};
  std::map<Task, std::string> taskMap_ = {{LIFT, "LIFT"}, {THROW, "THROW"}, {PLACE, "PLACE"}, {PLACETOSS, "PLACETOSS"}};

  /**
   * @brief Compute Modulation Ds and nominal DS angular velocity correction for the current task
   * 
   * @param velAngDesNominalLeft Nominal DS for the left robot.
   * @param velAngDesNominalRight Nominal DS for the right robot.
   * @return {Modulation DS impact direction, Modulation DS other direction, Nominal DS angular velocity corrected}
   */
  std::array<Eigen::Matrix<float, 6, 1>, 3> computeTaskVar(Eigen::Vector3f velAngDesNominalLeft,
                                                           Eigen::Vector3f velAngDesNominalRight);

  /**
   * @brief Computes the final velocity. The given EE desired velocity is transformed into tool desired velocity.
   * Then an obstacle avoidance term is added such that the EE don't collide into each other. 
   * If there is contact and the state is not in release, the computed wrench are added.
   * 
   * @param velDesEELeft Pointer to the desired twist for the left robot.
   * @param velDesEERight Pointer to the desired twist for the right robot.
   */
  void computeFinalVelocity(Eigen::Matrix<float, 6, 1>* velDesEELeft, Eigen::Matrix<float, 6, 1>* velDesEERight);

  /**
   * @brief Compute obstacle avoidance velocity term according to each EE current position 
   * so that the EE don't collide into each other. 
   * 
   * @return {velocity obstacle avoidance left, velocity obstacle avoidance right}
   */
  std::array<Eigen::Vector3f, NB_ROBOTS> computeObstacleAvoidanceEE();

  /**
   * @brief Compute linear velocity
   * 
   * @param currPos Vector of the current position.
   * @param desPos Vector of the current orientation.
   * @param posGain position gains.
   * @return Linear velocity vector.
   */
  Eigen::Vector3f computeLinearVelocity(Eigen::Vector3f currPos, Eigen::Vector3f desPos, Eigen::Vector3f posGain);

  /**
   * @brief Compute the angular velocity according to 
   * M. Bombile and A. Billard, "Dual-Arm Control for Coordinated Fast Grabbing and Tossing of an Object: Proposing a New Approach,"
   * in IEEE Robotics & Automation Magazine, vol. 29, no. 3, pp. 127-138, Sept. 2022,
   * doi: 10.1109/MRA.2022.3177355.
   * @param currPoseRotMx Rotation matrix of the current orientation.
   * @param desPoseRotMx Rotation matrix of the desired orientation.
   * @param oriGain orientation gains.
   * @return Angular velocity vector.
   */
  Eigen::Vector3f
  computeAngularVelocity(Eigen::Matrix3f currPoseRotMx, Eigen::Matrix3f desPoseRotMx, Eigen::Vector3f oriGain);

  /**
   * @brief Compute nominal DS. Gains are applied in coordinated task space. Angular velocity is computed using the orientation controller 
   * 
   * According to equation 4 and "orientation control": 
   * M. Bombile and A. Billard, "Dual-Arm Control for Coordinated Fast Grabbing and Tossing of an Object: Proposing a New Approach,"
   * in IEEE Robotics & Automation Magazine, vol. 29, no. 3, pp. 127-138, Sept. 2022,
   * doi: 10.1109/MRA.2022.3177355.
   * 
   * @param desPoseLeft 4x4 Homogenous matrix of the desired left orientation.
   * @param desPoseRight 4x4 Homogenous matrix of the desired left orientation.
   * @param isAbsCoupling The absolute desired position is coupled to the relative error.
   * @param isRelCoupling The relative desired position is coupled to the absolute error.
   * @return Array with left and right robot desired twist.
   */
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> computeNominalDS(const Eigen::Matrix4f desPoseLeft,
                                                                     const Eigen::Matrix4f desPoseRight,
                                                                     bool isAbsCoupling,
                                                                     bool isRelCoupling);

  /**
   * @brief Transform cooperative space velocity (absolute and relative) to bimanual space twist.
   * @param velAbs Absolute velocity twist.
   * @param velRel Relative velocity twist.
   * @return Left and Right velocity twist.
   */
  std::array<Eigen::Matrix<float, 6, 1>, NB_ROBOTS> CooperativeToBimanualSpace(Eigen::Matrix<float, 6, 1> velAbs,
                                                                               Eigen::Matrix<float, 6, 1> velRel);

  /**
   * @brief Update impact frame. X is in the direction of the desired impact (E(x) in paper).
   * First compute the desired velocity of the object according to the futur task to perform.
   * Get the impact direction according to this desired velocity.
   * Create the impact base frame according to the impact direction. 
   */
  void updateBaseImpact();

  /**
   * @brief Computes the radial, normal and tangent activation functions (phi(x)). Used for the DS modulation. 
   * According to: 
   * M. Bombile and A. Billard, "Dual-Arm Control for Coordinated Fast Grabbing and Tossing of an Object: Proposing a New Approach,"
   * in IEEE Robotics & Automation Magazine, vol. 29, no. 3, pp. 127-138, Sept. 2022,
   * doi: 10.1109/MRA.2022.3177355.
   * @param currPos Current pose (X).
   * @param desPos Desired pose (Origin of baseDir).
   * @param baseDir Orthonormal basis. The desired motion direction is in X.
   * @param deltaModulation Activation parameters delta (radial, norman and tangent) that represent distances.
   * @param xDistModulation Distance to desPos for radial, normal and tangent (xt).
   * @param gainModulation Alpha parameter. Influance the slope of of the activation function. Big alpha -> fast slope.
   * @return Vector with radial, normal and tangent activation functions
   */
  Eigen::Vector3f computeModulationActivations(Eigen::Vector3f currPos,
                                               Eigen::Vector3f desPos,
                                               Eigen::Matrix3f baseDir,
                                               Eigen::Vector3f deltaModulation,
                                               Eigen::Vector3f xDistModulation,
                                               Eigen::Vector3f gainModulation);

  /**
   * @brief Computes the modulation matrix M(x) for one entity. 
   * According to equation 2, 3, and 5 in the paper: 
   * M. Bombile and A. Billard, "Dual-Arm Control for Coordinated Fast Grabbing and Tossing of an Object: Proposing a New Approach,"
   * in IEEE Robotics & Automation Magazine, vol. 29, no. 3, pp. 127-138, Sept. 2022,
   * doi: 10.1109/MRA.2022.3177355.
   * @param baseMotionDir Orthonormal basis. The desired motion direction is in X (E(x)).
   * @param nominalDS Nominal linear velocity (fn(x)).
   * @param modulationDSImpactDir Linear velocity of the modulation in the impact direction (fm(x)).
   * @param modulationDSOtherDir Linear velocity of the modulation in the other direction than the impact direction (fm(x)).
   * @param activation Activation of the modulation.
   * @return Modulation matrix M(x).
   */
  Eigen::Matrix3f computeModulationMatrix(Eigen::Matrix3f baseMotionDir,
                                          Eigen::Vector3f nominalDS,
                                          Eigen::Vector3f modulationDSImpactDir,
                                          Eigen::Vector3f modulationDSOtherDir,
                                          float activation);

  /**
   * @brief Compute the object desired velocity for a desired object position and velocity at this position.
   * According to: 
   * M. Bombile and A. Billard, "Dual-Arm Control for Coordinated Fast Grabbing and Tossing of an Object: Proposing a New Approach,"
   * in IEEE Robotics & Automation Magazine, vol. 29, no. 3, pp. 127-138, Sept. 2022,
   * doi: 10.1109/MRA.2022.3177355.
   * 
   * @param currObjectPose Current pose of the object.
   * @param desObjectPose Desired pose of the object.
   * @param baseDesMotionDir Orthonormal basis. The motion direction is in X.
   * @param desObjVelLin Desired linear velocity of the object at the desired pose.
   * @return Velocity twist.
   */
  Eigen::Matrix<float, 6, 1> computeObjectDesiredVel(Eigen::Matrix4f currObjectPose,
                                                     Eigen::Matrix4f desObjectPose,
                                                     Eigen::Matrix3f baseDesMotionDir,
                                                     Eigen::Vector3f desObjVelLin);

  /**
   * @brief Computes the desired impact direction with which the object needs to be grasped.
   * 
   * @param objDesVelLin Desired linear velocity of the object.
   * @param objNormalVect Vector normal to the object desired grasping face.
   * @return Impact direction.
   */
  Eigen::Vector3f getImpactDirection(Eigen::Vector3f objDesVelLin, Eigen::Vector3f objNormalVect);

  /**
   * @brief Compute desired norm of the EE velocity when reaching the object according to reach type.
   * 
   * @param previousReachVelNorm Reaching velocity norm of the previous loop.
   * @param desVelImpactNorm Norm of the desired impact velocity.
   * @param modulatedDSNorm Norm of the modulated DS for linear velocity.
   * @param nominalDSNorm Norm of the nominal DS for linear velocity.
   * @return Desired linear velocity norm.
   */
  float computeScalerLinVelReachNorm(float previousReachVelNorm,
                                     float desVelImpactNorm,
                                     float modulatedDSNorm,
                                     float nominalDSNorm);

  /**
   * @brief Compute absolute (CTS space) of the error betweent the left EE and the left grasping pose.
   */
  Eigen::Vector3f computeAbsoluteErrorParallelObject();

  /**
   * @brief Check if the EE position have reach their desired positions according to the task or if 
   * the object has reached is final desired position.
   * 
   * @return true if the EE or the Object has reach their respective desired position.
   */
  bool isTaskDone();

  /**
   * @brief Update desired pose of the object according to the current task.
   */
  void updateTask();

  /**
   * @brief Reset variables to be able to achieve a new task.
   */
  void resetVariableTasks();

  /**
   * @brief Keyboard control. Change the State of the controller.
   */
  void updateKeyboardControl();

  /**
   * @brief Check if the EE are in contact with the object. The isContact_ var is changed accordingely
   *
   * @param contactDirLeft .
   * @param contactDirRight .
   * @param desPoseLeft .
   * @param desPoseRight .
   */
  void updateContact(Eigen::Vector3f contactDirLeft,
                     Eigen::Vector3f contactDirRight,
                     Eigen::Matrix4f desPoseLeft,
                     Eigen::Matrix4f desPoseRight);

  /**
   * @brief Compute safety radius. The safeRadius_ variable is changed. Used for obstacle avoidance.
   */
  void computeSafeRadius();

  void logDataInFiles();

  std::vector<std::string> getDataToLog();
};