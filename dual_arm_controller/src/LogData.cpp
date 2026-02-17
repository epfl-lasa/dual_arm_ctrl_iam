
/**
 *
 * @file LogData.cpp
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

#include "LogData.h"

LogData::LogData(std::string folderPath, std::string yamlFileName) {
  // Get Current Time and date
  auto systemNow = std::chrono::system_clock::now();
  auto currentTimestamp = std::chrono::system_clock::to_time_t(systemNow);
  std::stringstream ss;
  ss << std::put_time(std::localtime(&currentTimestamp), "%Y-%m-%d-%X");
  std::string fullFolderPath = folderPath + "/" + ss.str();

  logRobotLeft_ = std::make_unique<DataLogger>(fullFolderPath + "/robot_left.csv");
  logRobotRight_ = std::make_unique<DataLogger>(fullFolderPath + "/robot_right.csv");
  logObject_ = std::make_unique<DataLogger>(fullFolderPath + "/object.csv");
  logWrenches_ = std::make_unique<DataLogger>(fullFolderPath + "/wrenches.csv");
  logMainCtrl_ = std::make_unique<DataLogger>(fullFolderPath + "/main_controller.csv");
  logPregrabCtrl_ = std::make_unique<DataLogger>(fullFolderPath + "/pregrab_controller.csv");

  writeColumns();

  // Copy the yaml file to the log folder
  std::string configFile = folderPath + "/../config/" + yamlFileName;
  std::string destinationPath = fullFolderPath + "/config.yaml";

  // Copy the config file to the log folder
  try {
    std::filesystem::copy_file(configFile, destinationPath, std::filesystem::copy_options::overwrite_existing);
    std::cout << "Config file saved to: " << destinationPath << std::endl;
  }
  catch (const std::exception& e) {
    std::cerr << "Error copying config file: " << e.what() << std::endl;
  }
};

void LogData::closeFiles() {

  // Flush and close files
  logRobotLeft_->closeFile();
  logRobotRight_->closeFile();
  logObject_->closeFile();
  logWrenches_->closeFile();
  logMainCtrl_->closeFile();
  logPregrabCtrl_->closeFile();
}

void LogData::writeColumns() {

  // Robots
  std::vector<std::string> robotColumns = {"timestamp",
                                           "eePosX",
                                           "eePosY",
                                           "eePosZ",
                                           "eeQuatW",
                                           "eeQuatX",
                                           "eeQuatY",
                                           "eeQuatZ",
                                           "eeVelX",
                                           "eeVelY",
                                           "eeVelZ",
                                           "eeVelRX",
                                           "eeVelRY",
                                           "eeVelRZ",
                                           "basePosX",
                                           "basePosY",
                                           "basePosZ",
                                           "baseQuatW",
                                           "baseQuatX",
                                           "baseQuatY",
                                           "baseQuatZ",
                                           "robotRawWrenchX",
                                           "robotRawWrenchY",
                                           "robotRawWrenchZ",
                                           "robotRawWrenchRX",
                                           "robotRawWrenchRY",
                                           "robotRawWrenchRZ",
                                           "robotFilteredWrenchX",
                                           "robotFilteredWrenchY",
                                           "robotFilteredWrenchZ",
                                           "robotFilteredWrenchRX",
                                           "robotFilteredWrenchRY",
                                           "robotFilteredWrenchRZ",
                                           "normalForce",
                                           "normalFilteredForce"};

  logRobotLeft_->logDataRow(robotColumns);
  logRobotLeft_->flushBuffer();
  logRobotRight_->logDataRow(robotColumns);
  logRobotRight_->flushBuffer();

  // Object
  std::vector<std::string> objectColumns = {
      "timestamp",      "objPosX",        "objPosY",        "objPosZ",        "objQuatW",       "objQuatX",
      "objQuatY",       "objQuatZ",       "objVelEstimX",   "objVelEstimY",   "objVelEstimZ",   "objVelEstimRX",
      "objVelEstimRY",  "objVelEstimRZ",  "objPosDesX",     "objPosDesY",     "objPosDesZ",     "objQuatDesW",
      "objQuatDesX",    "objQuatDesY",    "objQuatDesZ",    "objGrapPosXL",   "objGrapPosYL",   "objGrapPosZL",
      "objGraspQuatWL", "objGraspQuatXL", "objGraspQuatYL", "objGraspQuatZL", "objGrapPosXR",   "objGrapPosYR",
      "objGrapPosZR",   "objGraspQuatWR", "objGraspQuatXR", "objGraspQuatYR", "objGraspQuatZR", "objDimX",
      "objDimY",        "objDimZ"};

  logObject_->logDataRow(objectColumns);
  logObject_->flushBuffer();

  // Wrench
  std::vector<std::string> wrenchColumns = {"timestamp",
                                            "isQPWrench",
                                            "robotDesWrenchXL",
                                            "robotDesWrenchYL",
                                            "robotDesWrenchZL",
                                            "robotDesWrenchRXL",
                                            "robotDesWrenchRYL",
                                            "robotDesWrenchRZL",
                                            "robotDesWrenchXR",
                                            "robotDesWrenchYR",
                                            "robotDesWrenchZR",
                                            "robotDesWrenchRXR",
                                            "robotDesWrenchRYR",
                                            "robotDesWrenchRZR"};

  logWrenches_->logDataRow(wrenchColumns);
  logWrenches_->flushBuffer();

  // Pregrab controller
  std::vector<std::string> pregrabColumns = {
      "timestamp",
      "state",
      "robotDesWrenchXL",
      "robotDesWrenchYL",
      "robotDesWrenchZL",
      "robotDesWrenchRXL",
      "robotDesWrenchRYL",
      "robotDesWrenchRZL",
      "robotDesWrenchXR",
      "robotDesWrenchYR",
      "robotDesWrenchZR",
      "robotDesWrenchRXR",
      "robotDesWrenchRYR",
      "robotDesWrenchRZR",
      "desEEPosXL",
      "desEEPosYL",
      "desEEPosZL",
      "desEEQuatWL",
      "desEEQuatXL",
      "desEEQuatYL",
      "desEEQuatZL",
      "desEEPosXR",
      "desEEPosYR",
      "desEEPosZR",
      "desEEQuatWR",
      "desEEQuatXR",
      "desEEQuatYR",
      "desEEQuatZR",
      "desRegrabEEPosXL",
      "desRegrabEEPosYL",
      "desRegrabEEPosZL",
      "desRegrabEEQuatWL",
      "desRegrabEEQuatXL",
      "desRegrabEEQuatYL",
      "desRegrabEEQuatZL",
      "desRegrabEEPosXR",
      "desRegrabEEPosYR",
      "desRegrabEEPosZR",
      "desRegrabEEQuatWR",
      "desRegrabEEQuatXR",
      "desRegrabEEQuatYR",
      "desRegrabEEQuatZR",
      "desRetractEEPosXL",
      "desRetractEEPosYL",
      "desRetractEEPosZL",
      "desRetractEEQuatWL",
      "desRetractEEQuatXL",
      "desRetractEEQuatYL",
      "desRetractEEQuatZL",
      "desRetractEEPosXR",
      "desRetractEEPosYR",
      "desRetractEEPosZR",
      "desRetractEEQuatWR",
      "desRetractEEQuatXR",
      "desRetractEEQuatYR",
      "desRetractEEQuatZR",
      "regabDurationEstimation",
      "currTiltingAngle",
      "desTiltingAngle",
      "tiltRefFramePosXR",
      "tiltRefFramePosYR",
      "tiltRefFramePosZR",
      "tiltRefFrameQuatWR",
      "tiltRefFrameQuatXR",
      "tiltRefFrameQuatYR",
      "tiltRefFrameQuatZR",

  };

  logPregrabCtrl_->logDataRow(pregrabColumns);
  logPregrabCtrl_->flushBuffer();

  // Main controller
  std::vector<std::string> mainCtrlColumns = {"timestamp",
                                              "state",
                                              "task",
                                              "isContact",
                                              "robotDesVelXL",
                                              "robotDesVelYL",
                                              "robotDesVelZL",
                                              "robotDesVelRXL",
                                              "robotDesVelRYL",
                                              "robotDesVelRZL",
                                              "robotDesVelXR",
                                              "robotDesVelYR",
                                              "robotDesVelZR",
                                              "robotDesVelRXR",
                                              "robotDesVelRYR",
                                              "robotDesVelRZR"};

  logMainCtrl_->logDataRow(mainCtrlColumns);
  logMainCtrl_->flushBuffer();
}

void LogData::writeData(std::vector<std::string> robotLeftData,
                        std::vector<std::string> robotRightData,
                        std::vector<std::string> objectData,
                        std::vector<std::string> wrenchCtrl,
                        std::vector<std::string> controller,
                        std::vector<std::string> pregrabCtrl) {

  // Add the timestamp at the begining of all
  robotLeftData.insert(robotLeftData.begin(), controller.front());
  robotRightData.insert(robotRightData.begin(), controller.front());
  objectData.insert(objectData.begin(), controller.front());
  wrenchCtrl.insert(wrenchCtrl.begin(), controller.front());
  pregrabCtrl.insert(pregrabCtrl.begin(), controller.front());

  logRobotLeft_->logDataRow(robotLeftData);
  logRobotRight_->logDataRow(robotRightData);
  logObject_->logDataRow(objectData);
  logWrenches_->logDataRow(wrenchCtrl);
  logMainCtrl_->logDataRow(controller);
  logPregrabCtrl_->logDataRow(pregrabCtrl);
}