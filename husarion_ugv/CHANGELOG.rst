^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package husarion_ugv
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* launch: ``bringup.launch.yaml`` and ``spawn_robot.launch.yaml`` push the robot namespace once and
  remap ``/tf`` and ``/tf_static`` into it. Frames are no longer prefixed (``tf_prefix`` and
  ``frame_prefix`` are gone, also from ``gps_localization`` and ``zero_velocity_detector``), the
  launch files of single packages no longer take ``namespace``, and ``tf_gt`` moved into the robot
  namespace. New ``tf_mode:=prefixed`` adds a copy of the TF on the global ``/tf`` with
  ``<namespace>/`` prefixed frames (``tf_namespace_bridge``)
* migration for robots with a namespace: by default nothing is published on the global ``/tf``
  anymore, so tools and configs that use ``<namespace>/base_link`` on ``/tf`` get no transforms.
  ``tf_mode:=prefixed`` restores the prefixed global TF only; ``frame_id`` in sensor and odometry
  messages stays unprefixed (ros2_airlock ``tf.merged`` also rewrites them). Further breaking
  changes: ros2_control hardware names lose the namespace (``panther_system``, ``imu``), RViz no
  longer renders ``<namespace>`` in a user ``rviz_config``, and a ``namespace:=`` passed to the
  launch files of single packages is ignored. Exceptions: ``controller.launch.yaml`` and
  ``load_urdf.launch.yaml`` still take ``namespace`` to render the URDF and configs, and
  ``rviz.launch.yaml``, ``nmea_navsat.launch.yaml`` and ``visualize_fake_robot.launch.yaml`` still
  take and push it
* simulation: ``simulate_robot.launch.yaml`` is merged into ``spawn_robot.launch.yaml``, which starts
  the robot's driver stack, RViz and teleoperation
* driver config is read from the image, and a file in ``common_dir_path`` (``/config`` in the
  hardware image) overrides only the default it replaces. A missing file no longer stops the
  launch, and deleting an override restores the default
* hardware image: a start no longer copies the default config into an empty ``/config``
* hardware image: ``/ros2_ws/src`` and ``build/`` are gone and the install space is no longer
  symlinked, so a file bind-mounted over ``/ros2_ws/src`` is ignored. Mount it over
  ``/ros2_ws/install/<pkg>/share/<pkg>/`` instead. The C toolchain and the build-only dependencies
  are gone too
* hardware image: without a terminal, PID 1 is the entrypoint shell, which runs the command as a
  child and forwards a SIGTERM stop to it as SIGINT
* hardware image: a patched Fast DDS 2.14.7 keeps the shared memory ROS network open to new nodes
  after a process dies, delivers large samples whole and no longer splits after a cold boot
* hardware image: after a lease runs out between two running processes, for example when a
  container is paused, the driver gets the other node back in its node list and sees its topics
  and services again (patched Fast DDS +husarion10)
* hardware image: the controller_manager statistics threads no longer poll at 2 kHz while nobody
  subscribes to the statistics topics
* ``update_config_directory --missing-only`` copies only the files missing from ``/config`` and
  never overwrites one; it re-owns what it creates and, when it creates anything, ``/config``
  itself. A full refresh re-owns ``/config`` itself and each driver package directory
  recursively, user files inside them included, no longer all of ``/config``. Unknown arguments
  are refused

2.3.2 (2026-06-25)
------------------
* bump dependencies (`#656 <https://github.com/husarion/husarion_ugv_ros/issues/656>`_)
* update topics and fix teleop config (`#655 <https://github.com/husarion/husarion_ugv_ros/issues/655>`_)
* Bump behaviortree_cpp to 4.9.0 to fix Missing parent blackboard (`#645 <https://github.com/husarion/husarion_ugv_ros/issues/645>`_)
* Rename mecanum pkg dependency (`#641 <https://github.com/husarion/husarion_ugv_ros/issues/641>`_)
* Update husarion components description version (`#635 <https://github.com/husarion/husarion_ugv_ros/issues/635>`_)
* Fix tests (`#637 <https://github.com/husarion/husarion_ugv_ros/issues/637>`_)
* Updated componenets|node name `/` -> `_` fix (`#625 <https://github.com/husarion/husarion_ugv_ros/issues/625>`_)
* husarion_components_description refactor compatibility (2) (`#617 <https://github.com/husarion/husarion_ugv_ros/issues/617>`_)
* Remove launch pkg from vcs (`#614 <https://github.com/husarion/husarion_ugv_ros/issues/614>`_)
* Add joy2twist to simulation (`#618 <https://github.com/husarion/husarion_ugv_ros/issues/618>`_)
* Add twist mux controller (`#609 <https://github.com/husarion/husarion_ugv_ros/issues/609>`_)
* updated joy2twist to use diagnostics (`#597 <https://github.com/husarion/husarion_ugv_ros/issues/597>`_)
* Jazzy fix launch regression (`#599 <https://github.com/husarion/husarion_ugv_ros/issues/599>`_)
* more worlds in gazebo (`#595 <https://github.com/husarion/husarion_ugv_ros/issues/595>`_)
* Contributors: Dawid Kmak, Jakub Delicat, Rafal Gorecki, Stefan, husarafal, zuz-mej

2.3.1 (2025-07-09)
------------------
* 2.3.1 release candidate fixes (`#588 <https://github.com/husarion/husarion_ugv_ros/issues/588>`_)
* use husarion_components_description (`#577 <https://github.com/husarion/husarion_ugv_ros/issues/577>`_)
* Add joy2twist dependency (`#555 <https://github.com/husarion/husarion_ugv_ros/issues/555>`_)
* Merge branch 'ros2' of https://github.com/husarion/husarion_ugv_ros into ros2-devel
* Merge branch 'ros2' of https://github.com/husarion/husarion_ugv_ros into ros2-devel
* Merge branch 'ros2' of https://github.com/husarion/husarion_ugv_ros into ros2-devel
* Contributors: Dawid Kmak, action-bot, kmakd

2.3.0 (2025-05-19)
------------------
* Revert "Update changelog"
* Revert "2.3.0"
* Revert "2.3.0"
* Revert "Update changelog"
* Reapply "Release 2.3.0 to ros2"
* Merge branch 'ros2' of https://github.com/husarion/husarion_ugv_ros into rel-test
* Merge pull request `#550 <https://github.com/husarion/husarion_ugv_ros/issues/550>`_ from husarion/release-2.3.0
* 2.3.0
* Update changelog
* Merge pull request `#549 <https://github.com/husarion/husarion_ugv_ros/issues/549>`_ from husarion/revert-546-release-2.3.0
* Revert "Release 2.3.0"
* Merge pull request `#548 <https://github.com/husarion/husarion_ugv_ros/issues/548>`_ from husarion/revert-547-2.3.0-20250425
* Revert "Release 2.3.0 to ros2"
* Merge pull request `#547 <https://github.com/husarion/husarion_ugv_ros/issues/547>`_ from husarion/2.3.0-20250425
* Merge pull request `#546 <https://github.com/husarion/husarion_ugv_ros/issues/546>`_ from husarion/release-2.3.0
* 2.3.0
* Update changelog
* bump ros_components_description version (`#545 <https://github.com/husarion/husarion_ugv_ros/issues/545>`_)
* Jazzy fix components loading (`#534 <https://github.com/husarion/husarion_ugv_ros/issues/534>`_)
* Merge remote-tracking branch 'origin/ros2-devel' into change-pat
* Jazzy load urdf (`#520 <https://github.com/husarion/husarion_ugv_ros/issues/520>`_)
* Merge pull request `#518 <https://github.com/husarion/husarion_ugv_ros/issues/518>`_ from husarion/jazzy-devel-hw
* Dawid suggestions
* Merge branch 'ros2-devel' into jazzy-devel-hw
* Migrate simulation code to run on ROS2 Jazzy (`#511 <https://github.com/husarion/husarion_ugv_ros/issues/511>`_)
* Add robot_localization and DCMAKE_POLICY_VERSION_MINIMUM
* Update minimal cmake version
* Update deps
* Merge branch 'jazzy-devel-sim' into jazzy-devel-hw
* Add updated ros_components_descriptions
* Update deps
* Fix pre-commit
* Merge branch 'ros2-devel' into jazzy-devel-sim
* Fixes related with building simulation on Jazzy
* Contributors: Dawid Kmak, Rafal Gorecki, Stefan, action-bot, github-actions[bot], kmakd, rafal.gorecki

2.2.1 (2025-04-04)
------------------
* bump components version (`#519 <https://github.com/husarion/husarion_ugv_ros/issues/519>`_)
* bump ros_components_description version
* bump ros_components_description version
* Merge pull request `#509 <https://github.com/husarion/husarion_ugv_ros/issues/509>`_ from husarion/ros2-imu-ros2-controll-fix
* Workaround and remove ros2_controllers custom fork
* Merge branch 'ros2-devel' of https://github.com/husarion/panther_ros into ros2-shutdown-request
* Merge branch 'ros2-devel' of https://github.com/husarion/panther_ros into ros2-enchance-performance
* Contributors: Dawid Kmak, Stefan, kmakd, rafal-gorecki

2.2.0 (2025-03-13)
------------------
* Merge branch 'ros2-devel' of https://github.com/husarion/panther_ros into ros2-devel
* Merge pull request `#496 <https://github.com/husarion/husarion_ugv_ros/issues/496>`_ from husarion/repo-rename
* update links
* Merge branch 'ros2-devel' into lights-new
* Added no device_namespace configuration (`#488 <https://github.com/husarion/husarion_ugv_ros/issues/488>`_)
* Updated deprecated includes (`#487 <https://github.com/husarion/husarion_ugv_ros/issues/487>`_)
* ROS2 docking utils (`#462 <https://github.com/husarion/husarion_ugv_ros/issues/462>`_)
* Ros2 add docker (`#469 <https://github.com/husarion/husarion_ugv_ros/issues/469>`_)
* Merge lynx_description and panther_description into husarion_ugv_descriptions (`#456 <https://github.com/husarion/husarion_ugv_ros/issues/456>`_)
* Merge pull request `#466 <https://github.com/husarion/husarion_ugv_ros/issues/466>`_ from husarion/ros2-add-msgs
* Merge branch 'ros2-devel' into ros2-add-msgs
* Merge branch 'ros2-devel' into add-panther-diagnostics-config
* Merge remote-tracking branch 'origin/ros2-devel' into ros2-devel
* Add husarion_ugv_msgs
* Merge pull request `#457 <https://github.com/husarion/husarion_ugv_ros/issues/457>`_ from husarion/ros2-lynx-devel
* change panther_msgs branch
* change panther_msgs branch
* Merge branch 'ros2-devel' of https://github.com/husarion/panther_ros into ros2-lynx-devel
* Ros2 husarion ugv v2 (`#422 <https://github.com/husarion/husarion_ugv_ros/issues/422>`_)
* Contributors: BOOTCFG, Dawid Kmak, Jakub Delicat, Rafal Gorecki, Stefan, kmakd, rafal-gorecki

2.1.2 (2024-12-02)
------------------
* Merge branch 'ros2-devel' into ros2-lights-tests
* Contributors: pawelirh

2.1.1 (2024-09-05)
------------------
* Merge branch 'ros2-devel' into ros2-ns-refactor
* Merge branch 'ros2-devel' of https://github.com/husarion/panther_ros into ros2-add-nmea-gps
* Merge pull request `#383 <https://github.com/husarion/panther_ros/issues/383>`_ from husarion/ros-sim-estop
* Merge remote-tracking branch 'origin/ros2-devel' into ros2-testing-poc
* Ros2 estop sim gui (`#384 <https://github.com/husarion/panther_ros/issues/384>`_)
* Merge branch 'ros2-devel' into ros2-ns-refactor
* Contributors: Dawid Kmak, KmakD, pawelirh, rafal-gorecki

2.1.0 (2024-08-02)
------------------
* Merge pull request `#375 <https://github.com/husarion/panther_ros/issues/375>`_ from husarion/hotfix-handle-can-timeout
* Update panther_msgs version
* Update repos version
* Ubdate-vcs (`#368 <https://github.com/husarion/panther_ros/issues/368>`_)
* Contributors: Dawid Kmak, pawelirh, rafal-gorecki

2.0.4 (2024-06-28)
------------------
* hotfix-allow-unshallow-copy
* Ros2 battery charger topic (`#353 <https://github.com/husarion/panther_ros/issues/353>`_)
* Update vcs (`#354 <https://github.com/husarion/panther_ros/issues/354>`_)
* Merge pull request `#352 <https://github.com/husarion/panther_ros/issues/352>`_ from husarion/ros2_update_msgs
* Updated msgs
* Merge branch 'ros2-devel' into ros2-gz-lights
* Merge remote-tracking branch 'origin/ros2-devel' into ros2-gpio-controller-revision
* Merge branch 'ros2' into ros2-build-in-animation
* Merge branch 'ros2' into ros2-gz-lights
* Contributors: Dawid Kmak, Jakub Delicat, Paweł Irzyk, pawelirh, rafal-gorecki

2.0.3 (2024-06-06)
------------------

2.0.2 (2024-06-05)
------------------
* Merge pull request `#301 <https://github.com/husarion/panther_ros/issues/301>`_ from husarion/ros2-manager-refactor
* Merge branch 'ros2' of https://github.com/husarion/panther_ros into ros2-manager-refactor
* Cleaned up VCS repos (`#315 <https://github.com/husarion/panther_ros/issues/315>`_)
* Merge branch 'ros2' of https://github.com/husarion/panther_ros into ros2-manager-refactor
* Multi robot spawn working (`#256 <https://github.com/husarion/panther_ros/issues/256>`_)
* Merge pull request `#300 <https://github.com/husarion/panther_ros/issues/300>`_ from husarion/rename_package
* Package rename
* update behaviortree_ros2 repository
* Contributors: Dawid, Jakub Delicat, Paweł Irzyk, rafal-gorecki

2.0.1 (2024-05-01)
------------------
* Merge pull request `#261 <https://github.com/husarion/panther_ros/issues/261>`_ from husarion/ros2-readme
* typo
* Merge branch 'ros2-devel' into ros2-readme
* Merge remote-tracking branch 'origin/ros2-devel' into ros2-os-diagnostics
* Merge remote-tracking branch 'origin/ros2-devel' into ros2-os-diagnostics
* Contributors: Jakub Delicat, Paweł Irzyk, rafal-gorecki

2.0.0 (2024-03-29)
------------------
* Ros2 namespace (`#255 <https://github.com/husarion/panther_ros/issues/255>`_)
  * Preparation for namespace
  * Simulation working
  * Hardware look ok
  * Update panther_controller/config/WH01_controller.yaml
  Co-authored-by: Jakub Delicat <109142865+delihus@users.noreply.github.com>
  * Apply Jakub suggestions
  Co-authored-by: Jakub Delicat <109142865+delihus@users.noreply.github.com>
  * Fix imu
  * Readme
  * Add imu namespace
  * Jakub suggestions
  * Add panther manager to xml
  * pre-commit
  * Fixed ekf
  * Additional remapping
  * fix imu
  * Pawel suggestions (collision with gamepad)
  * cmd_vel
  * Use namespace instead of PushRosNamespace
  ---------
  Co-authored-by: Jakub Delicat <109142865+delihus@users.noreply.github.com>
  Co-authored-by: Jakub Delicat <jakub.delicat@husarion.com>
* Merge pull request `#232 <https://github.com/husarion/panther_ros/issues/232>`_ from husarion/ros2-manager-plugins
  ROS 2 manager plugins
* Merge branch 'ros2-devel' of https://github.com/husarion/panther_ros into ros2-panther-manager
* Merge branch 'ros2-devel' into ros2-ekf-optimalization
* Merge branch 'ros2-devel' into ros2-lights-tests
* Merge branch 'ros2-manager-plugins' of https://github.com/husarion/panther_ros into ros2-panther-manager
* Made  fixed commit for behaviortreee | templated create service function | removed unused warnings
* Merge pull request `#251 <https://github.com/husarion/panther_ros/issues/251>`_ from husarion/ros2-build-depend
  Hardware / Sim Dependencies
* typo
* Add dependencies to panther pkg
* Added package suggestions without tests
* Merge remote-tracking branch 'origin/ros2-devel' into ros2-manager-plugins
* Merge pull request `#227 <https://github.com/husarion/panther_ros/issues/227>`_ from husarion/ros2-add-mecanum-controller
  Add mecanum controller
* Merge branch 'ros2-devel' into ros2-control
  Conflicts:
  panther_gpiod/CMakeLists.txt
  panther_gpiod/package.xml
  panther_gpiod/src/gpio_driver.cpp
* Gazebo - fix collisions (`#225 <https://github.com/husarion/panther_ros/issues/225>`_)
  * Fix collisions
  * remove parent dir
  * Clean up suggestions
  * Clean up suggestions
  * Undo changes
  * Undo commit
* Update panther_hardware.repos
* Add mecanum controller
* remove parent dir
* Fix collisions
* Merge branch 'ros2-devel' into ros2-control
  Conflicts:
  .clang-format
  README.md
  panther_controller/CMakeLists.txt
  panther_controller/launch/controller.launch.py
  panther_controller/package.xml
  panther_description/CMakeLists.txt
  panther_description/config/WH01.yaml
  panther_description/config/WH02.yaml
  panther_description/config/WH04.yaml
  panther_description/meshes/WH01/fl_wheel.dae
  panther_description/meshes/WH01/fr_wheel.dae
  panther_description/meshes/WH01/rl_wheel.dae
  panther_description/meshes/WH01/rr_wheel.dae
  panther_description/meshes/WH02/fl_wheel.dae
  panther_description/meshes/WH02/fr_wheel.dae
  panther_description/meshes/WH02/rl_wheel.dae
  panther_description/meshes/WH02/rr_wheel.dae
  panther_description/meshes/WH04/fl_wheel.dae
  panther_description/meshes/WH04/fr_wheel.dae
  panther_description/meshes/WH04/rl_wheel.dae
  panther_description/meshes/WH04/rr_wheel.dae
  panther_description/meshes/body.dae
  panther_description/meshes/components/external_antenna.dae
  panther_description/package.xml
  panther_description/rviz/panther.rviz
  panther_description/urdf/body.urdf.xacro
  panther_description/urdf/components/external_antenna.urdf.xacro
  panther_description/urdf/panther.urdf.xacro
  panther_description/urdf/panther_macro.urdf.xacro
  panther_description/urdf/wheel.urdf.xacro
* Add pre-commit, clang-format and license to files (`#207 <https://github.com/husarion/panther_ros/issues/207>`_)
  Add pre-commit, clang-format and license to files
* Merge pull request `#201 <https://github.com/husarion/panther_ros/issues/201>`_ from husarion/ros2-gazebo
  Ros2 gazebo
* add imu filter and ekf
* initial sim configuration draft
* ROS 2 add panther package (`#123 <https://github.com/husarion/panther_ros/issues/123>`_)
  * add panther package
  * match package.xml standard
  * Update .gitignore
  Co-authored-by: Maciej Stępień <maciek1284@outlook.com>
  ---------
  Co-authored-by: Maciej Stępień <maciek1284@outlook.com>
* Contributors: Dawid, Dawid Kmak, Jakub Delicat, Krzysztof Wojciechowski, Maciej Stępień, Paweł Irzyk, Paweł Kowalski, rafal-gorecki
