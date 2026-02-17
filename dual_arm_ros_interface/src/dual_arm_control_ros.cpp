

#include <iostream>

#include "ros/ros.h"

#include "DebugTool.h"
#include "DualArmController.h"
#include "ObjectRos.h"
#include "RobotRos.h"
#include "TargetRos.h"

// ROS dynamic reconfigure for debug
#include <dual_arm_ros_interface/TiltConfig.h>
#include <dynamic_reconfigure/server.h>

void callback(dual_arm_ros_interface::TiltConfig& config, uint32_t level, std::shared_ptr<DualArmController> ctrl) {
  float tiltAngle = static_cast<float>(config.tiltAngle);
  ctrl->setTiltAngle(tiltAngle * 3.1415 / 180.0);
}

int main(int argc, char** argv) {

  ros::init(argc, argv, "dual_arm_control_ros");
  ros::NodeHandle nh;
  double frequency = 200.0f;

  double dt = 1 / frequency;
  ros::Rate loopRate = frequency;

  std::string yamlROSFileName, yamlCtrlFileName, yamlFileNamePregrab, yamlDebugFileName;
  bool debugFlag = false;

  while (!nh.getParam("yaml_ros_file_name", yamlROSFileName)) {
    ROS_INFO("Waiting for yaml ROS file name");
    loopRate.sleep();
  }
  while (!nh.getParam("yaml_ctrl_file_name", yamlCtrlFileName)) {
    ROS_INFO("Waiting for yaml CONTROL file name");
    loopRate.sleep();
  }
  while (!nh.getParam("yaml_pregrab_file_name", yamlFileNamePregrab)) {
    ROS_INFO("Waiting for yaml PREGRAB file name");
    loopRate.sleep();
  }
  while (!nh.getParam("debug_flag", debugFlag)) {
    ROS_INFO("Waiting for debug flag");
    loopRate.sleep();
  }
  if (debugFlag) {
    while (!nh.getParam("yaml_debug_file_name", yamlDebugFileName)) {
      ROS_INFO("Waiting for yaml DEBUG file name");
      loopRate.sleep();
    }
  }

  std::shared_ptr<ObjectRos> objectRos = std::make_shared<ObjectRos>(nh, frequency, yamlROSFileName, yamlCtrlFileName);
  std::shared_ptr<TargetRos> targetRos = std::make_shared<TargetRos>(nh, frequency, yamlROSFileName);
  std::shared_ptr<RobotRos> robotRightRos =
      std::make_shared<RobotRos>(nh, frequency, yamlROSFileName, yamlCtrlFileName, "robot_right");
  std::shared_ptr<RobotRos> robotLeftRos =
      std::make_shared<RobotRos>(nh, frequency, yamlROSFileName, yamlCtrlFileName, "robot_left");

  std::shared_ptr<DualArmController> ctrl = std::make_shared<DualArmController>(yamlCtrlFileName,
                                                                                yamlFileNamePregrab,
                                                                                robotRightRos,
                                                                                robotLeftRos,
                                                                                objectRos,
                                                                                frequency);

  std::unique_ptr<DebugTool> debugTool;
  if (debugFlag) {
    debugTool = std::make_unique<DebugTool>(yamlDebugFileName, ctrl, robotRightRos, robotLeftRos, objectRos, nh);
  }

  Eigen::Matrix<float, 6, 1> velDesEELeft = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> velDesEERight = Eigen::Matrix<float, 6, 1>::Zero();

  // Only used for pregrab maneuver
  Eigen::Matrix<float, 6, 1> wrenchDesEELeft = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 6, 1> wrenchDesEERight = Eigen::Matrix<float, 6, 1>::Zero();

  dynamic_reconfigure::Server<dual_arm_ros_interface::TiltConfig> server;
  dynamic_reconfigure::Server<dual_arm_ros_interface::TiltConfig>::CallbackType f;
  f = boost::bind(&callback, _1, _2, ctrl);
  server.setCallback(f);

  while (nh.ok()) {
    ROS_INFO_ONCE("Dual Arm Control ROS");

    ctrl->computeCommands(&velDesEELeft, &velDesEERight);

    ROS_INFO_STREAM("velDesEELeft: " << velDesEELeft.transpose());
    ROS_INFO_STREAM("velDesEERight: " << velDesEERight.transpose());

    robotLeftRos->sendDesiredEETwist(velDesEELeft);
    robotRightRos->sendDesiredEETwist(velDesEERight);

    ctrl->getDesWrench(&wrenchDesEELeft, &wrenchDesEERight);
    ROS_INFO_STREAM("wrenchDesEELeft: " << wrenchDesEELeft.transpose());
    ROS_INFO_STREAM("wrenchDesEERight: " << wrenchDesEERight.transpose());
    robotLeftRos->sendDesiredEEWrench(wrenchDesEELeft);
    robotRightRos->sendDesiredEEWrench(wrenchDesEERight);

    if (debugFlag) { debugTool->sendMarkerPose(); }

    ros::spinOnce();
    loopRate.sleep();
  }

  // Stop controller in a clean way
  ctrl->finish();

  // Send 0 velocities
  velDesEELeft = Eigen::Matrix<float, 6, 1>::Zero();
  velDesEERight = Eigen::Matrix<float, 6, 1>::Zero();
  robotLeftRos->sendDesiredEETwist(velDesEELeft);
  robotRightRos->sendDesiredEETwist(velDesEERight);

  // Send 0 torques
  wrenchDesEELeft = Eigen::Matrix<float, 6, 1>::Zero();
  wrenchDesEERight = Eigen::Matrix<float, 6, 1>::Zero();
  robotLeftRos->sendDesiredEEWrench(wrenchDesEELeft);
  robotRightRos->sendDesiredEEWrench(wrenchDesEERight);

  return 0;
}
