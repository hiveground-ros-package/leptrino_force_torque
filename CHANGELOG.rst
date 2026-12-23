^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package leptrino_force_torque
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.0.1 (2026-12-22)
------------------
* Merge pull request `#11 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/11>`_ from hiveground-ros-package/add-ci
  add ros2 ci
* fix ci matrix
* fix cmake
* fix ros2 workflow
* update checkout version
* add ros2 ci
* Merge pull request `#8 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/8>`_ from hiveground-ros-package/cursor/pre-release-cleanup-9523
  Pre-release cleanup for the ROS 2 Leptrino driver
* Merge remote-tracking branch 'origin/master' into cursor/pre-release-cleanup-9523
* Merge pull request `#9 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/9>`_ from knorth55/knorth55-maintainer
  add knorth55 as maintainer
* add knorth55 as maintainer
* Prepare the ROS 2 driver for release
  Fix serial receive length, bounds, and ring-buffer handling; add the BSD
  LICENSE; clean package metadata, CMake, and README; and keep runtime
  topic, parameter, and launch behavior unchanged.
  Co-authored-by: Mahisorn Wongphati <mahisorn.w@hg-robotics.com>
* Merge pull request `#6 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/6>`_ from Michi-Tsubaki/fix-ros2
  Fix launch and serial response handling in ROS 2
* Fix ROS 2 launch and serial response handling
* Merge pull request `#4 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/4>`_ from vineet131/ros2
  Changes for ROS2, Thanks vineet131!.
  I did not test the RP, but the code looks fine so far.
* Initial commit to ROS2
* Merge pull request `#3 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/3>`_ from garaemon/sleep-during-loop
  Add small sleep in order not to occupy CPU
  Thank you @garaemon !
* Add small sleep in order not to occupy CPU
* Merge pull request `#2 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/2>`_ from garaemon/frame-id
  Add ~frame_id parameter
* Add ~frame_id parameter
* Merge pull request `#1 <https://github.com/hiveground-ros-package/leptrino_force_torque/issues/1>`_ from 130s/impr/arg_devport
  [leptrino.launch] accept device port id as an argument.
  Thank you for the PR. This will make the driver more flexible.
* [leptrino.launch] accept device port id as an argument.
* update
* add launch file
* first commit
* Initial commit
* Contributors: Cursor Agent, HiveGround, Isaac I.Y. Saito, MWP, Mahisorn Wongphati, Michitoshi Tsubaki, Ryohei Ueda, Shingo Kitagawa, vineet131
