#include "mpu6050driver/mpu6050sensor.h"

extern "C" {
#include <errno.h>
#include <fcntl.h>
#include <i2c/smbus.h>
#include <linux/i2c-dev.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
}

#include <cstdlib>
#include <iostream>

MPU6050Sensor::MPU6050Sensor(int bus_number)
    : filename_("/dev/i2c-" + std::to_string(bus_number))
{
  std::cout << "Opening I2C bus: " << filename_ << std::endl;
  file_ = open(filename_.c_str(), O_RDWR);
  if (file_ < 0) {
    std::cerr << "Failed to open file descriptor (" << filename_
              << ")! Check your bus number! Errno: " << strerror(errno) << std::endl;
    std::exit(1);
  }
  if (ioctl(file_, I2C_SLAVE, MPU6050_ADDRESS_DEFAULT) < 0) {
    std::cerr << "Failed to find device address 0x" << std::hex << MPU6050_ADDRESS_DEFAULT
              << std::dec << "! Errno: " << strerror(errno) << std::endl;
    close(file_);
    std::exit(1);
  }
  // Wake up sensor
  int result = i2c_smbus_write_byte_data(file_, PWR_MGMT_1, 0);
  if (result < 0) reportError(errno);
  // Read current ranges from sensor
  readGyroscopeRange();
  readAccelerometerRange();
  readDlpfConfig();
}

MPU6050Sensor::~MPU6050Sensor()
{
  if (file_ >= 0) {
    close(file_);
  }
}

void MPU6050Sensor::printConfig() const
{
  std::cout << "Accelerometer Range: +-" << accel_range_ << "g\n";
  std::cout << "Gyroscope Range: +-" << gyro_range_ << " degree per sec\n";
  std::cout << "DLPF Range: " << dlpf_range_ << " Hz\n";
}

void MPU6050Sensor::printOffsets() const
{
  std::cout << "Accelerometer Offsets [m/s^2]: x: " << accel_x_offset_
            << ", y: " << accel_y_offset_ << ", z: " << accel_z_offset_ << "\n";
  std::cout << "Gyroscope Offsets [deg/s]: x: " << gyro_x_offset_
            << ", y: " << gyro_y_offset_ << ", z: " << gyro_z_offset_ << "\n";
}

int MPU6050Sensor::readGyroscopeRange()
{
  int range = i2c_smbus_read_byte_data(file_, GYRO_CONFIG);
  if (range < 0) {
    reportError(errno);
    return gyro_range_;
  }
  range = (range >> GYRO_CONFIG_SHIFT) & 0x03;
  gyro_range_ = GYRO_RANGES[static_cast<size_t>(range)];
  return gyro_range_;
}

int MPU6050Sensor::readAccelerometerRange()
{
  int range = i2c_smbus_read_byte_data(file_, ACCEL_CONFIG);
  if (range < 0) {
    reportError(errno);
    return accel_range_;
  }
  range = (range >> ACCEL_CONFIG_SHIFT) & 0x03;
  accel_range_ = ACCEL_RANGES[static_cast<size_t>(range)];
  return accel_range_;
}

int MPU6050Sensor::readDlpfConfig()
{
  int range = i2c_smbus_read_byte_data(file_, DLPF_CONFIG);
  if (range < 0) {
    reportError(errno);
    return dlpf_range_;
  }
  range = range & 0x07;  // Read only first 3 bits
  if (range >= 0 && static_cast<size_t>(range) < DLPF_RANGES.size()) {
    dlpf_range_ = DLPF_RANGES[static_cast<size_t>(range)];
  }
  return dlpf_range_;
}

void MPU6050Sensor::setGyroscopeRange(MPU6050Sensor::GyroRange range)
{
  int result = i2c_smbus_write_byte_data(file_, GYRO_CONFIG, range << GYRO_CONFIG_SHIFT);
  if (result < 0) reportError(errno);
  gyro_range_ = GYRO_RANGES[static_cast<size_t>(range)];
}

void MPU6050Sensor::setAccelerometerRange(MPU6050Sensor::AccelRange range)
{
  int result = i2c_smbus_write_byte_data(file_, ACCEL_CONFIG, range << ACCEL_CONFIG_SHIFT);
  if (result < 0) reportError(errno);
  accel_range_ = ACCEL_RANGES[static_cast<size_t>(range)];
}

void MPU6050Sensor::setDlpfBandwidth(DlpfBandwidth bandwidth)
{
  int result = i2c_smbus_write_byte_data(file_, DLPF_CONFIG, bandwidth);
  if (result < 0) reportError(errno);
  dlpf_range_ = DLPF_RANGES[static_cast<size_t>(bandwidth)];
}

double MPU6050Sensor::getAccelerationX() const
{
  int16_t accel_x_msb = i2c_smbus_read_byte_data(file_, ACCEL_XOUT_H);
  int16_t accel_x_lsb = i2c_smbus_read_byte_data(file_, ACCEL_XOUT_H + 1);
  int16_t accel_x = static_cast<int16_t>((accel_x_msb << 8) | (accel_x_lsb & 0xFF));
  double accel_x_converted = convertRawAccelerometerData(accel_x);
  if (calibrated_) {
    return accel_x_converted - accel_x_offset_;
  }
  return accel_x_converted;
}

double MPU6050Sensor::getAccelerationY() const
{
  int16_t accel_y_msb = i2c_smbus_read_byte_data(file_, ACCEL_YOUT_H);
  int16_t accel_y_lsb = i2c_smbus_read_byte_data(file_, ACCEL_YOUT_H + 1);
  int16_t accel_y = static_cast<int16_t>((accel_y_msb << 8) | (accel_y_lsb & 0xFF));
  double accel_y_converted = convertRawAccelerometerData(accel_y);
  if (calibrated_) {
    return accel_y_converted - accel_y_offset_;
  }
  return accel_y_converted;
}

double MPU6050Sensor::getAccelerationZ() const
{
  int16_t accel_z_msb = i2c_smbus_read_byte_data(file_, ACCEL_ZOUT_H);
  int16_t accel_z_lsb = i2c_smbus_read_byte_data(file_, ACCEL_ZOUT_H + 1);
  int16_t accel_z = static_cast<int16_t>((accel_z_msb << 8) | (accel_z_lsb & 0xFF));
  double accel_z_converted = convertRawAccelerometerData(accel_z);
  if (calibrated_) {
    return accel_z_converted - accel_z_offset_;
  }
  return accel_z_converted;
}

double MPU6050Sensor::getAngularVelocityX() const
{
  int16_t gyro_x_msb = i2c_smbus_read_byte_data(file_, GYRO_XOUT_H);
  int16_t gyro_x_lsb = i2c_smbus_read_byte_data(file_, GYRO_XOUT_H + 1);
  int16_t gyro_x = static_cast<int16_t>((gyro_x_msb << 8) | (gyro_x_lsb & 0xFF));
  double gyro_x_converted = convertRawGyroscopeData(gyro_x);
  if (calibrated_) {
    return gyro_x_converted - gyro_x_offset_;
  }
  return gyro_x_converted;
}

double MPU6050Sensor::getAngularVelocityY() const
{
  int16_t gyro_y_msb = i2c_smbus_read_byte_data(file_, GYRO_YOUT_H);
  int16_t gyro_y_lsb = i2c_smbus_read_byte_data(file_, GYRO_YOUT_H + 1);
  int16_t gyro_y = static_cast<int16_t>((gyro_y_msb << 8) | (gyro_y_lsb & 0xFF));
  double gyro_y_converted = convertRawGyroscopeData(gyro_y);
  if (calibrated_) {
    return gyro_y_converted - gyro_y_offset_;
  }
  return gyro_y_converted;
}

double MPU6050Sensor::getAngularVelocityZ() const
{
  int16_t gyro_z_msb = i2c_smbus_read_byte_data(file_, GYRO_ZOUT_H);
  int16_t gyro_z_lsb = i2c_smbus_read_byte_data(file_, GYRO_ZOUT_H + 1);
  int16_t gyro_z = static_cast<int16_t>((gyro_z_msb << 8) | (gyro_z_lsb & 0xFF));
  double gyro_z_converted = convertRawGyroscopeData(gyro_z);
  if (calibrated_) {
    return gyro_z_converted - gyro_z_offset_;
  }
  return gyro_z_converted;
}

double MPU6050Sensor::convertRawGyroscopeData(int16_t gyro_raw) const
{
  return static_cast<double>(gyro_raw) / GYRO_SENS_MAP.at(gyro_range_);
}

double MPU6050Sensor::convertRawAccelerometerData(int16_t accel_raw) const
{
  return static_cast<double>(accel_raw) / ACCEL_SENS_MAP.at(accel_range_) * GRAVITY;
}

void MPU6050Sensor::setGyroscopeOffset(double gyro_x_offset, double gyro_y_offset,
                                       double gyro_z_offset)
{
  gyro_x_offset_ = gyro_x_offset;
  gyro_y_offset_ = gyro_y_offset;
  gyro_z_offset_ = gyro_z_offset;
  calibrated_ = true;
}

void MPU6050Sensor::setAccelerometerOffset(double accel_x_offset, double accel_y_offset,
                                           double accel_z_offset)
{
  accel_x_offset_ = accel_x_offset;
  accel_y_offset_ = accel_y_offset;
  accel_z_offset_ = accel_z_offset;
  calibrated_ = true;
}

void MPU6050Sensor::calibrate()
{
  calibrated_ = false;
  gyro_x_offset_ = 0.0;
  gyro_y_offset_ = 0.0;
  gyro_z_offset_ = 0.0;
  accel_x_offset_ = 0.0;
  accel_y_offset_ = 0.0;
  accel_z_offset_ = 0.0;

  for (int count = 0; count < CALIBRATION_COUNT; ++count) {
    gyro_x_offset_ += getAngularVelocityX();
    gyro_y_offset_ += getAngularVelocityY();
    gyro_z_offset_ += getAngularVelocityZ();
    accel_x_offset_ += getAccelerationX();
    accel_y_offset_ += getAccelerationY();
    accel_z_offset_ += getAccelerationZ();
  }
  gyro_x_offset_ /= CALIBRATION_COUNT;
  gyro_y_offset_ /= CALIBRATION_COUNT;
  gyro_z_offset_ /= CALIBRATION_COUNT;
  accel_x_offset_ /= CALIBRATION_COUNT;
  accel_y_offset_ /= CALIBRATION_COUNT;
  accel_z_offset_ /= CALIBRATION_COUNT;
  accel_z_offset_ -= GRAVITY;
  calibrated_ = true;
}

void MPU6050Sensor::reportError(int error) const
{
  std::cerr << "I2C Error! Errno: " << strerror(error) << std::endl;
}
