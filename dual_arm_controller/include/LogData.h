
/**
 *
 * @file LogData.h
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
#include <chrono>
#include <iomanip>
#include <iostream>

#include "DataLogger.h"

class LogData {
public:
  LogData(std::string folderPath, std::string yamlFileName);

  void closeFiles();

  void writeData(std::vector<std::string> robotLeftData,
                 std::vector<std::string> robotRightData,
                 std::vector<std::string> objectData,
                 std::vector<std::string> wrenchCtrl,
                 std::vector<std::string> controller,
                 std::vector<std::string> pregrabCtrl);

private:
  void writeColumns();

  std::unique_ptr<DataLogger> logRobotLeft_;
  std::unique_ptr<DataLogger> logRobotRight_;
  std::unique_ptr<DataLogger> logObject_;
  std::unique_ptr<DataLogger> logWrenches_;
  std::unique_ptr<DataLogger> logMainCtrl_;
  std::unique_ptr<DataLogger> logPregrabCtrl_;
};