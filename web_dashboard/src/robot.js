// Optimus facts used by the UI. Geometry matches optimus_bot/config/drivetrain.yaml
// and description/sensors/lidar.xacro.
export const GEOMETRY = {
  length: 0.6, width: 0.4, height: 0.3,
  wheelRadius: 0.0655, wheelSeparation: 0.265,
  lidarX: 0.24, encoderCpr: 16427
}

export const SPEED_MODES = [
  { id: 'slow', label: 'Slow', linear: 0.15, angular: 0.4 },
  { id: 'normal', label: 'Normal', linear: 0.3, angular: 0.7 },
  { id: 'fast', label: 'Fast', linear: 0.5, angular: 1.0 }
]

export const PARTS = [
  { id: 'computer', name: 'Raspberry Pi 5', detail: 'Ubuntu 24.04 with ROS 2 Jazzy. Runs SLAM Toolbox, AMCL, Nav2 and this app.' },
  { id: 'lidar', name: 'RPLIDAR A1M8', detail: '2D laser scanner on top at the front. Used for mapping, localization and obstacles.' },
  { id: 'wheels', name: 'ZLTECH hub motors', detail: 'Two direct-drive hub motors, 131 mm wheels, 265 mm apart, with built-in encoders.' },
  { id: 'driver', name: 'ZLAC8015D driver', detail: 'Dual motor driver on RS-485 (Modbus RTU, 115200 baud).' },
  { id: 'imu', name: 'MPU9250 IMU', detail: 'On the Pi I2C pins. The gyro is fused with wheel odometry.' },
  { id: 'battery', name: 'Battery', detail: '25.6 V, 15 Ah with a 20 A BMS. A step-down converter feeds the Pi 5 V.' },
  { id: 'body', name: 'Body and container', detail: '600 × 400 × 300 mm body, four corner casters, storage container on the top deck.' },
  { id: 'safety', name: 'Stop button', detail: 'The hardware button cuts motor power. The app E-STOP is software only.' }
]
