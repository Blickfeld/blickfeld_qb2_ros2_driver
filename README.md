# Qb2 ROS2 Driver

ROS2 driver for the Qb2 LiDAR devices of Blickfeld GmbH.

Supported ROS2 distributions: Humble, Jazzy and Lyrical. Supported Qb2 firmware: v3.1.8 and later.

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to blickfeld_qb2_ros2_driver
ros2 launch blickfeld_qb2_ros2_driver blickfeld_qb2_ros2_driver.launch.py fqdn:=<qb2> serial_number:=<serial number> application_key:=<application key>
```

The serial number and application key are only needed if user management is activated on the Qb2.

Please check the [documentation](doc/modules/ROOT/pages/index.adoc) for the compatibility table, all parameters and troubleshooting.

The "Getting Started" guides can be found at [Qb2 Documentation](https://docs.blickfeld.com/qb2/).
