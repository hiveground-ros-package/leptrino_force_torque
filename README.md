# leptrino_force_torque

ROS 2 driver for Leptrino 6-DOF force-torque sensors.

## Build

```bash
colcon build --packages-select leptrino_force_torque
```

## Run

Directly:

```bash
ros2 run leptrino_force_torque leptrino_force_torque
```

Via the launch file:

```bash
ros2 launch leptrino_force_torque leptrino.launch.xml comport:=/dev/ttyUSB0
```

## Parameters

| Parameter | Code default | Launch file |
| --- | --- | --- |
| `com_port` | `/dev/ttyUSB0` | Set from the `comport` argument (default `/dev/right_ft_sensor`) |
| `rate` | `1200` | Unset; uses the code default |
| `frame_id` | `leptrino` | Unset; uses the code default |

`rate` must be greater than 0.

## Published topic

The driver publishes `geometry_msgs/msg/WrenchStamped` on `force_torque`:

- `ros2 run`: `/leptrino/force_torque` (node name `leptrino`)
- `leptrino.launch.xml`: `/leptrino_force_torque/force_torque` (node name `leptrino_force_torque`)

## Serial port access

The process needs permission to open the serial device, typically by adding the user to the `dialout` group. A udev rule that creates a stable symlink such as `/dev/right_ft_sensor` is useful when more than one USB serial adapter is present.
