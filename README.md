# MPU6050 Driver for ROS 1 Melodic

Package ROS 1 Melodic (`catkin`, `roscpp`) đọc dữ liệu từ cảm biến **MPU6050** qua giao tiếp I2C và publish message `sensor_msgs/Imu` lên topic `/imu`.
Được port và sửa lỗi từ [hiwad-aziz/ros2_mpu6050_driver](https://github.com/hiwad-aziz/ros2_mpu6050_driver).

> Lưu ý: Driver hiện chưa ước lượng quaternion, nên trường `orientation` để `0` và `orientation_covariance[0] = -1.0`.

## Yêu cầu (Dependencies)

- Ubuntu 18.04 & ROS 1 Melodic (`roscpp`, `sensor_msgs`)
- Thư viện I2C:
  ```bash
  sudo apt-get install libi2c-dev i2c-tools
  ```

## Kiểm tra kết nối I2C

Mặc định MPU6050 có địa chỉ `0x68` (khi chân `AD0` nối GND). Kiểm tra trên bus I2C (ví dụ bus `1`):

```bash
i2cdetect -y -r 1
```

Nếu gặp lỗi quyền truy cập `/dev/i2c-1`, thêm user vào nhóm `i2c` rồi đăng nhập lại:

```bash
sudo usermod -aG i2c $USER
```

## Cấu trúc thư mục

```text
ros1_mpu6050_driver/
├── CMakeLists.txt
├── package.xml
├── include/mpu6050driver/
│   ├── mpu6050driver.h
│   └── mpu6050sensor.h
├── src/
│   ├── mpu6050driver.cpp
│   └── mpu6050sensor.cpp
├── launch/
│   └── mpu6050driver.launch
├── params/
│   └── mpu6050.yaml
└── README.md
```

## Tham số (`params/mpu6050.yaml`)

| Tham số | Mặc định | Mô tả |
|---|---|---|
| `bus_number` | `1` | Số bus I2C (`/dev/i2c-<bus_number>`) |
| `frame_id` | `"base_link"` | Giá trị `header.frame_id` của message `/imu` |
| `calibrate` | `true` | Tự động hiệu chuẩn khi khởi động (đặt cảm biến nằm phẳng, trục Z hướng lên và giữ yên) |
| `gyro_range` | `0` | Dải đo gyro: `0` (±250°/s), `1` (±500°/s), `2` (±1000°/s), `3` (±2000°/s) |
| `accel_range` | `0` | Dải đo accel: `0` (±2g), `1` (±4g), `2` (±8g), `3` (±16g) |
| `dlpf_bandwidth` | `2` | Băng thông bộ lọc thông thấp: `0` (260Hz), `1` (184Hz), `2` (94Hz), `3` (44Hz), `4` (21Hz), `5` (10Hz), `6` (5Hz) |
| `gyro_x_offset` / `y` / `z` | `0.0` | Offset gyro thủ công `[deg/s]` (dùng khi `calibrate: false`) |
| `accel_x_offset` / `y` / `z` | `0.0` | Offset accel thủ công `[m/s²]` (dùng khi `calibrate: false`) |
| `frequency` | `100.0` | Tần số publish topic `/imu` `[Hz]` |

## Cách build và chạy trên ROS 1 Melodic

1. Copy package vào `src/` của catkin workspace:
   ```bash
   cp -r ~/ros1_mpu6050_driver ~/catkin_ws/src/
   ```
2. Build package:
   ```bash
   cd ~/catkin_ws
   catkin_make --pkg mpu6050driver
   source devel/setup.bash
   ```
3. Chạy node bằng launch file:
   ```bash
   roslaunch mpu6050driver mpu6050driver.launch
   ```
   Hoặc chỉ định file tham số riêng:
   ```bash
   roslaunch mpu6050driver mpu6050driver.launch params_file:=/duong/dan/toi/mpu6050.yaml
   ```
4. Kiểm tra dữ liệu đầu ra:
   ```bash
   rostopic echo /imu
   rostopic hz /imu
   ```

## Thay đổi & sửa lỗi so với bản ROS 2 gốc

- Chuyển build system từ `ament_cmake` sang `catkin`, code từ `rclcpp` sang `roscpp`, file launch sang XML (`launch/mpu6050driver.launch`), và YAML sang định dạng ROS 1 (`params/mpu6050.yaml`).
- Sửa lỗi đọc nhầm tham số `gyro_range` thay vì `frequency` khi tạo timer (gây lỗi chia cho 0 khi `gyro_range = 0`).
- Sửa lỗi tràn bộ đệm thiếu null terminator ở `filename_` (`/dev/i2c-<bus_number>`) bằng cách dùng `std::string`.
- Chuyển đơn vị `angular_velocity` khi publish lên `sensor_msgs/Imu` từ `deg/s` sang `rad/s` đúng chuẩn ROS (offset trong `params/mpu6050.yaml` vẫn tính theo `deg/s`).
- Reset offset về `0.0` trước khi chạy `calibrate()` và kích hoạt áp dụng offset khi `calibrate: false`.
- Thêm tham số `bus_number`, `frame_id`, kiểm tra giới hạn giá trị tham số và giá trị trả về khi đọc thanh ghi I2C.
- Bổ sung `#include <array>`, `#include <cstdint>` và khởi tạo `linear_acceleration_covariance` / `angular_velocity_covariance` bằng `.assign(0.0)`.

## License

MIT (theo license của repository gốc [hiwad-aziz/ros2_mpu6050_driver](https://github.com/hiwad-aziz/ros2_mpu6050_driver)).
