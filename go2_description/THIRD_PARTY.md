# Third-party files in this package

The MIT licence of this repository does not cover the files below. Paths are relative to this package.

## GO2 meshes: Unitree Robotics

- **Files:** all of `dae/`, and in `meshes/` everything except `hokuyo_utm_30lx.dae`. Also `xacro/materials.xacro`.
- **Source:** [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros), `robots/go2_description`. The files are identical, with two exceptions: `meshes/trunk.dae` is Unitree's `base.dae` under another name, and `dae/calf.obj` is not in the source but appears to be converted from `calf.dae` (same object name).
- **Licence:** BSD-3-Clause, Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics"). Text: [licenses/BSD-3-Clause.txt](licenses/BSD-3-Clause.txt).

## Robot description: arjun-sadananda/go2_nav2_ros2

- **Identical files:** `config/go2_control.yaml`, `urdf/go2_description.urdf`, `xacro/properties.urdf.xacro`.
- **Copied and changed here:** `config/go2_ros_control.yaml`, `xacro/accessories.urdf.xacro`, `xacro/const.xacro`, `xacro/go2_leg.xacro`, `xacro/go2_robot.xacro`, `xacro/hokuyo_utm30lx.urdf.xacro`.
- **Source:** [arjun-sadananda/go2_nav2_ros2](https://github.com/arjun-sadananda/go2_nav2_ros2), `go2_description`. The meshes above also came by way of it.
- **Licence:** the source makes two statements. Its package `go2_description` says Apache-2.0, in `package.xml` and in a licence file of its own. The licence at the top of the repository is BSD-3-Clause, with Unitree's copyright line. This notice does not decide which one applies. Texts: [licenses/Apache-2.0.txt](licenses/Apache-2.0.txt), [licenses/BSD-3-Clause.txt](licenses/BSD-3-Clause.txt).

## LiDAR model: hector_models, TU Darmstadt

- **Files:** `meshes/hokuyo_utm_30lx.dae`, identical. `xacro/hokuyo_utm30lx.urdf.xacro` also goes back to it and was changed.
- **Source:** [tu-darmstadt-ros-pkg/hector_models](https://github.com/tu-darmstadt-ros-pkg/hector_models), `hector_sensors_description`. The mesh and the package name Stefan Kohlbrecher as author.
- **Licence:** "BSD", in the `package.xml` of the source. The source has no licence text and no copyright line for these files, and does not say which BSD licence is meant, so none is reproduced here.
