<!-- SPDX-FileCopyrightText: 2026 FANUC America Corp.
     SPDX-FileCopyrightText: 2026 FANUC CORPORATION

     SPDX-License-Identifier: Apache-2.0
-->
<!-- markdownlint-disable MD013 -->
# fanuc_external_axis_example

## Overview

This package provides an example configuration for controlling extended axis on FANUC robots. The driver supports external axes within Group 1; however, multi-group systems are not supported.

In this example, CRX-10iA (CRX/10-12A) and all 6-DOF robots support one extended axis.

* The files in this package are provided only as examples. Please create configuration files appropriate for your own robot system.
* This package only supports prismatic and rotary external joint type.

## Usage

Launch the example with both mock and physical robot for CRX-10iA (CRX/10-12A):

Virtual:

```bash
ros2 launch fanuc_external_axis_example fanuc_moveit.launch.py robot_model:=crx10ia use_mock:=true
```

Physical:

```bash
ros2 launch fanuc_external_axis_example fanuc_moveit.launch.py \
robot_model:=crx10ia \
robot_ip:=192.168.2.100 \
motion_control:=1 \
gpio_config_path:=config/example_gpio_config_small.yaml \
initial_controller:=joint_trajectory_controller
```

Launch the example with both mock and physical robot for 6DOF robots (eg. R-1000iA/100F):

Virtual:

```bash
ros2 launch fanuc_external_axis_example fanuc_moveit.launch.py robot_series:=r1000ia robot_model:=r1000ia_100f use_mock:=true
```

Physical:

```bash
ros2 launch fanuc_external_axis_example fanuc_moveit.launch.py \
robot_series:=r1000ia \
robot_model:=r1000ia_100f \
robot_ip:=192.168.2.100 \
motion_control:=1 \
gpio_config_path:=config/example_gpio_config_small.yaml \
initial_controller:=joint_trajectory_controller
```

![One extended axis on Rviz](image/one_axis.png)

## System Architecture

```text
          Command line
               |
          launch.py
               |
          xacro cmd mapping
               |
      +-------------------+
      |                   |
crx10ia.urdf.xacro   crx10ia.srdf.xacro
      |                   |
      |                   |
robot_description    robot_description_semantic
      |                   |
      +---------+---------+
                |
             MoveIt
                |
      planning / collision matrix
                |
         ros2_control
                |
        Fanuc hardware
```

The example has to follow the following axis order:

```text
     J1-J6
       |
   base_link
       |
  External Axis 1
       |
  External Axis 1 Joint
       |
     world
```

## Limitation

The robot controller must match the order of the joint tags in *_ros2_control_macro.xacro.
If users want to customize the axis to match the workcell, changing SRDF and URDF will be necessary
