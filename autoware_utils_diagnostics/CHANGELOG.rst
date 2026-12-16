^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package autoware_utils_diagnostics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.13.0 (2026-12-16)
-------------------

1.12.0 (2026-12-14)
-------------------
* feat: export the CMake targets of the libraries (`#130 <https://github.com/autowarefoundation/autoware_utils/issues/130>`_)
  * feat: export the CMake targets of the libraries
  The six library packages call autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS) instead of ament_auto_package(). Each package now installs a CMake export file, and consumers can link ${<pkg>_TARGETS}. The classic <pkg>_LIBRARIES and <pkg>_INCLUDE_DIRS variables stay.
  The flag needs autoware_cmake 1.5.0, so the package.xml files require that version.
  autoware_utils_system links rclcpp, so rclcpp becomes a <depend>. With only a <build_depend>, consumers do not find the rclcpp::rclcpp target, and the macro stops the build.
  * chore: drop the version requirement on autoware_cmake
  The version_gte attribute only reaches the Debian packages that bloom generates for the ROS build farm. rosdep and colcon ignore it, and autoware.repos pins autoware_cmake 1.5.0.
  * ci: build autoware_cmake from source
  The CI installs autoware_cmake with rosdep, and the ROS build farm still has 1.4.0, which does not know EXPORT_LIBRARY_TARGETS. Build it from main of its repository instead, as autoware_lanelet2_extension does.
  * ci: use build_depends.repos in the build and test workflows
  The sync configuration deleted the build-depends-repos lines from the two workflow templates, so the CI never imported build_depends.repos. It installed every dependency with rosdep from the ROS build farm instead. Keep the template lines, so the CI builds the repositories in build_depends.repos from source.
  ---------
* Contributors: Mete Fatih Cırıt

1.11.0 (2026-09-17)
-------------------

1.10.0 (2026-08-17)
-------------------

1.9.0 (2026-06-29)
------------------

1.8.0 (2026-06-10)
------------------
* perf(autoware_utils_diagnostics): drop per-cycle shrink_to_fit in clear() (`#106 <https://github.com/autowarefoundation/autoware_utils/issues/106>`_)
  clear() called values.shrink_to_fit() right after values.clear(), releasing
  the underlying buffer every cycle and forcing the next add_key_value() push_backs
  to reallocate on hot localization callbacks. Drop the shrink_to_fit() call so the
  buffer capacity is retained across cycles; .clear() and the level/message resets
  are unchanged, so published messages are output-identical.
  Add a pub/sub characterization test that pins the observable behavior across
  clear() cycles (value contents/order, level, message, dedup), proving the removal
  is behavior-preserving.
* feat: make DiagnosticsInterface's node argument as template type (`#102 <https://github.com/autowarefoundation/autoware_utils/issues/102>`_)
  * templatize DiagnosticsInterface
  * copilot review
  * style(pre-commit): autofix
  ---------
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* Contributors: Koichi Imai, Yutaka Kondo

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
* feat: add `timeout_diagnostics` (`#84 <https://github.com/autowarefoundation/autoware_utils/issues/84>`_)
  * add: timeout_diagnostics (see below)
  * This changes are copied from `autoware_control_command_gate`
  - https://github.com/autowarefoundation/autoware_universe/tree/01ff80101dfc78a0288f063e975e6e16ac042bf7/control/autoware_control_command_gate
  * We are going to use `timeout_diagnostics` via `autoware_utils` not `autoware_universe` in near future for adaptation to new ADAPI (>= 1.9.0)
  * style(pre-commit): autofix
  ---------
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* Contributors: Junya Sasaki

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
* feat(autoware_utils_diagnostics): split package (`#45 <https://github.com/autowarefoundation/autoware_utils/issues/45>`_)
* Contributors: Takagi, Isamu, Yutaka Kondo

* feat(autoware_utils_diagnostics): split package (`#45 <https://github.com/autowarefoundation/autoware_utils/issues/45>`_)
* Contributors: Takagi, Isamu

1.2.0 (2025-02-26)
------------------

1.1.0 (2025-01-27)
------------------

1.0.0 (2024-05-02)
------------------
