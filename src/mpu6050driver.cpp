#include "mpu6050driver/mpu6050driver.h"

#include <cmath>

namespace {
constexpr double DEG_TO_RAD = M_PI / 180.0;
}

MPU6050Driver::MPU6050Driver(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : nh_(nh), pnh_(pnh)
{
  int bus_number = 1;
  bool calibrate = true;
  int gyro_range = MPU6050Sensor::GyroRange::GYR_250_DEG_S;
  int accel_range = MPU6050Sensor::AccelRange::ACC_2_G;
  int dlpf_bandwidth = MPU6050Sensor::DlpfBandwidth::DLPF_94_HZ;
  double gyro_x_offset = 0.0;
  double gyro_y_offset = 0.0;
  double gyro_z_offset = 0.0;
  double accel_x_offset = 0.0;
  double accel_y_offset = 0.0;
  double accel_z_offset = 0.0;
  double frequency = 100.0;

  // Read private parameters
  pnh_.param("bus_number", bus_number, 1);
  pnh_.param<std::string>("frame_id", frame_id_, "base_link");
  pnh_.param("calibrate", calibrate, true);
  pnh_.param("gyro_range", gyro_range, static_cast<int>(MPU6050Sensor::GyroRange::GYR_250_DEG_S));
  pnh_.param("accel_range", accel_range, static_cast<int>(MPU6050Sensor::AccelRange::ACC_2_G));
  pnh_.param("dlpf_bandwidth", dlpf_bandwidth,
             static_cast<int>(MPU6050Sensor::DlpfBandwidth::DLPF_94_HZ));
  pnh_.param("gyro_x_offset", gyro_x_offset, 0.0);
  pnh_.param("gyro_y_offset", gyro_y_offset, 0.0);
  pnh_.param("gyro_z_offset", gyro_z_offset, 0.0);
  pnh_.param("accel_x_offset", accel_x_offset, 0.0);
  pnh_.param("accel_y_offset", accel_y_offset, 0.0);
  pnh_.param("accel_z_offset", accel_z_offset, 0.0);
  pnh_.param("frequency", frequency, 100.0);

  if (frequency <= 0.0) {
    ROS_WARN("Invalid frequency (%.2f Hz), falling back to 100.0 Hz.", frequency);
    frequency = 100.0;
  }

  mpu6050_.reset(new MPU6050Sensor(bus_number));

  // Clamp enum ranges to valid values
  if (gyro_range < 0 || gyro_range > 3) {
    ROS_WARN("Invalid gyro_range (%d), falling back to 0 (+-250 deg/s).", gyro_range);
    gyro_range = 0;
  }
  if (accel_range < 0 || accel_range > 3) {
    ROS_WARN("Invalid accel_range (%d), falling back to 0 (+-2g).", accel_range);
    accel_range = 0;
  }
  if (dlpf_bandwidth < 0 || dlpf_bandwidth > 6) {
    ROS_WARN("Invalid dlpf_bandwidth (%d), falling back to 2 (94 Hz).", dlpf_bandwidth);
    dlpf_bandwidth = 2;
  }

  // Configure sensor
  mpu6050_->setGyroscopeRange(static_cast<MPU6050Sensor::GyroRange>(gyro_range));
  mpu6050_->setAccelerometerRange(static_cast<MPU6050Sensor::AccelRange>(accel_range));
  mpu6050_->setDlpfBandwidth(static_cast<MPU6050Sensor::DlpfBandwidth>(dlpf_bandwidth));
  mpu6050_->setGyroscopeOffset(gyro_x_offset, gyro_y_offset, gyro_z_offset);
  mpu6050_->setAccelerometerOffset(accel_x_offset, accel_y_offset, accel_z_offset);

  // Calibrate sensor if requested
  if (calibrate) {
    ROS_INFO("Calibrating MPU6050... Keep sensor flat (z-axis up) and still.");
    mpu6050_->calibrate();
    ROS_INFO("Calibration complete.");
  }

  mpu6050_->printConfig();
  mpu6050_->printOffsets();

  // Create publisher and timer
  publisher_ = nh_.advertise<sensor_msgs::Imu>("imu", 10);
  timer_ = nh_.createTimer(ros::Duration(1.0 / frequency), &MPU6050Driver::handleInput, this);
  ROS_INFO("Publishing /imu at %.1f Hz on frame_id '%s'.", frequency, frame_id_.c_str());
}

void MPU6050Driver::handleInput(const ros::TimerEvent& /*event*/)
{
  sensor_msgs::Imu message;
  message.header.stamp = ros::Time::now();
  message.header.frame_id = frame_id_;

  message.linear_acceleration_covariance.assign(0.0);
  message.linear_acceleration.x = mpu6050_->getAccelerationX();
  message.linear_acceleration.y = mpu6050_->getAccelerationY();
  message.linear_acceleration.z = mpu6050_->getAccelerationZ();

  message.angular_velocity_covariance.assign(0.0);
  // sensor_msgs/Imu expects angular velocity in rad/s
  message.angular_velocity.x = mpu6050_->getAngularVelocityX() * DEG_TO_RAD;
  message.angular_velocity.y = mpu6050_->getAngularVelocityY() * DEG_TO_RAD;
  message.angular_velocity.z = mpu6050_->getAngularVelocityZ() * DEG_TO_RAD;

  // Invalidate quaternion (orientation is not estimated by this driver)
  message.orientation_covariance[0] = -1.0;
  message.orientation.x = 0.0;
  message.orientation.y = 0.0;
  message.orientation.z = 0.0;
  message.orientation.w = 0.0;

  publisher_.publish(message);
}

int main(int argc, char* argv[])
{
  ros::init(argc, argv, "mpu6050publisher");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  MPU6050Driver driver(nh, pnh);
  ros::spin();
  return 0;
}
