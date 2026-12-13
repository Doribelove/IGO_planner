^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package igo_nav2_controller
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-13)
------------------
* Detect edge and corner contacts with occupied cells and distinguish small
  gaps for rotated footprints. Exercise both cases in the standalone Jazzy tests.
* Initial Nav2 Jazzy controller adaptation of the original IGO Ackermann core.
* Ament/pluginlib export, lifecycle integration, speed-limit and cancel handling.
* Explicitly separate ROS2 validation and release preparation from ROS1 history.
* Add software validation for plugin loading and ControllerServer forward,
  reverse and cancellation scenarios.
* Exclude VCS metadata from prepared source and test both package layouts,
  source hashes, input preservation and output guards with synthetic fixtures.
