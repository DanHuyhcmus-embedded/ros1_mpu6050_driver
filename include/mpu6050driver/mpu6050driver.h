#ifndef MPU6050DRIVER_H
#define MPU6050DRIVER_H

#include <memory>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

#include "mpu6050driver/mpu6050sensor.h"

class MPU6050Driver {
 public:
  MPU6050Driver(ros::NodeHandle& nh, ros::NodeHandle& pnh);

 private:
  void handleInput(const ros::TimerEvent& event);

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Publisher publisher_;
  ros::Timer timer_;
  std::unique_ptr<MPU6050Sensor> mpu6050_;
  std::string frame_id_;
};

#endif  // MPU6050DRIVER_H
