^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package autoware_utils_logging
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.13.0 (2026-12-16)
-------------------

1.12.0 (2026-12-14)
-------------------
* refactor: replace ament_target_dependencies with target_link_libraries (`#132 <https://github.com/autowarefoundation/autoware_utils/issues/132>`_)
  ROS 2 Lyrical removed ament_target_dependencies(). The test of autoware_utils_logging was the only call in this repository.
  The test now links ${rclcpp_TARGETS} and ${logging_demo_TARGETS} with target_link_libraries(). Both packages export CMake targets on Humble, Jazzy and Lyrical. The call keeps the plain signature, because ament_add_ros_isolated_gtest() also uses it for the test target.
* Contributors: Mete Fatih Cırıt

1.11.0 (2026-09-17)
-------------------

1.10.0 (2026-08-17)
-------------------

1.9.0 (2026-06-29)
------------------
* feat(autoware_utils_logging): templatize LoggerLevelConfigure (`#113 <https://github.com/autowarefoundation/autoware_utils/issues/113>`_)
  * templatize loggerlevelconfigure
  * style(pre-commit): autofix
  * fix copilot review
  * fix to include rcutils
  ---------
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* Contributors: Koichi Imai

1.8.0 (2026-06-10)
------------------

1.7.2 (2026-05-01)
------------------
* fix: to be consistent version in all package.xml(s)
* Contributors: github-actions

1.7.0 (2026-03-12)
------------------

1.6.0 (2026-02-20)
------------------

1.5.0 (2025-12-30)
------------------

1.4.2 (2025-05-21)
------------------

1.4.1 (2025-05-15)
------------------

1.4.0 (2025-04-22)
------------------

1.3.0 (2025-03-21)
------------------
* unify version
* update changelog
* feat(autoware_utils_logging): split package (`#37 <https://github.com/autowarefoundation/autoware_utils/issues/37>`_)
  * feat(autoware_utils_logging): split package
  * add deprecated message
  ---------
* Contributors: Takagi, Isamu, Yutaka Kondo

* feat(autoware_utils_logging): split package (`#37 <https://github.com/autowarefoundation/autoware_utils/issues/37>`_)
  * feat(autoware_utils_logging): split package
  * add deprecated message
  ---------
* Contributors: Takagi, Isamu

1.2.0 (2025-02-26)
------------------

1.1.0 (2025-01-27)
------------------

1.0.0 (2024-05-02)
------------------
