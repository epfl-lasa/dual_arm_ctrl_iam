
/**
 *
 * @file DataLogger.h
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
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>

#include "DataLogger.h"

class DataLogger {
public:
  DataLogger(const std::string& filePath);

  void logDataRow(const std::vector<std::string>& data);
  void flushBuffer();// Write remaining data to file
  void closeFile();

private:
  std::ofstream file_;
  std::vector<std::string> buffer_;
  const size_t bufferSize_ = 1;// Adjust this for performance
};

namespace LogTools {

static const Eigen::IOFormat CSVFormat(Eigen::FullPrecision, Eigen::DontAlignCols, ", ", "\n");

template<typename T>
std::string eigenToStr(const Eigen::Matrix<T, 3, 1>& vec) {
  std::ostringstream oss;
  oss << vec.transpose().format(CSVFormat);
  return oss.str();
}

template<typename T>
std::string eigenToStr(const Eigen::Matrix<T, 4, 1>& vec) {
  std::ostringstream oss;
  oss << vec.transpose().format(CSVFormat);
  return oss.str();
}

template<typename T>
std::string eigenToStr(const Eigen::Matrix<T, 6, 1>& vec) {
  std::ostringstream oss;
  oss << vec.transpose().format(CSVFormat);
  return oss.str();
}

template<typename T>
std::string eigenToStr(const Eigen::Quaternion<T>& quat) {
  Eigen::Matrix<T, 4, 1> vec(quat.w(), quat.x(), quat.y(), quat.z());
  std::ostringstream oss;
  oss << vec.transpose().format(CSVFormat);
  return oss.str();
}

}// namespace LogTools