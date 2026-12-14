# STM32 bridge for the mobile base

The STM32 Nucleo F303RE exchanges serial packets with the Raspberry Pi.
This ROS 2 Jazzy bridge translates between those packets and the velocity,
wheel and inertial signals used by the rest of Open-PiRobot.

## Trace a command

| Signal | Meaning |
| --- | --- |
| `/cmd_vel` · `TwistStamped` | Velocity requested by the selected controller |
| `/cmd_vel/accepted` · `Twist` | Command the driver accepted, used for EKF prediction |
| `/enc/twist_meas` · `TwistStamped` | Motion inferred from the wheels |
| `/imu` · `Imu` | Inertial measurements including the yaw rate |

A requested turn, an accepted turn and a measured turn answer different
questions. Compare these signals in order when diagnosing a discrepancy.

## Check the connection

From the Open-PiRobot root, with the controller connected, run

```bash
./Open-PiRobot.sh check stm32
./Open-PiRobot.sh create stm32
docker exec open-pi-stm32-driver bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 topic echo /enc/twist_meas --once --qos-reliability best_effort'
./Open-PiRobot.sh stop stm32
```

The manager detects `/dev/ttyACM*`. The [driver configuration](config/params.yaml)
opens `/dev/ttyACM0` at 115200 baud by default. Check the exact port if the
host detects the controller but the driver receives no packets.

## Integration boundaries

The driver owns `chassis → imu_link`. Its encoder-only `/odom/solo` is useful
for comparisons. The EKF owns `odom → base_link`. The [Compose build](compose.yaml)
uses the parent project's `interfaces/` directory for custom messages.

[Technical reference](docs/reference.md) · [Open-PiRobot](https://github.com/EmDonato/Open-PiRobot) · [System architecture](https://github.com/EmDonato/Open-PiRobot/blob/main/docs/architecture.md)
