
/**
 *
 * @file DataLogger.cpp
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

#include "DataLogger.h"

DataLogger::DataLogger(const std::string& filePath) {
  std::string folderPath = filePath.substr(0, filePath.find_last_of("/"));
  // Check if folder exists, create it if not
  if (!std::filesystem::exists(folderPath)) {
    try {
      std::filesystem::create_directory(folderPath);// Create the folder
      std::cout << "Folder created: " << folderPath << std::endl;
    }
    catch (const std::exception& e) {
      std::cerr << "Error creating folder: " << e.what() << std::endl;
      throw std::runtime_error("Failed to create folder");// Throw an error if folder creation fails
    }
  } else {
    std::cout << "Folder already exists: " << folderPath << std::endl;
  }

  // Now create the file
  file_.open(filePath);
  if (!file_) {
    std::cerr << "Error opening file: " << filePath << std::endl;
    // throw std::runtime_error("Failed to open file"); // TODO
  }
  std::cout << "File opened: " << filePath << std::endl;
}

void DataLogger::logDataRow(const std::vector<std::string>& data) {
  std::ostringstream ss;
  for (int i = 0; i < data.size(); i++) {
    ss << data[i];
    // Separate data by comma
    if (i < data.size() - 1) ss << ",";
  }
  ss << std::endl;

  buffer_.push_back(ss.str());

  // Flush if buffer is full
  if (buffer_.size() >= bufferSize_) { flushBuffer(); }
}

void DataLogger::flushBuffer() {
  for (const auto& line : buffer_) { file_ << line << "\n"; }
  file_.flush();
  buffer_.clear();
}

void DataLogger::closeFile() {
  flushBuffer();
  file_.close();
}
