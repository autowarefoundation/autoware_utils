^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package autoware_utils_system
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* feat(autoware_utils_system): add get_package_share_path (`#128 <https://github.com/autowarefoundation/autoware_utils/issues/128>`_)
  * feat(autoware_utils_system): add get_package_share_path
  ROS 2 Lyrical deprecates ament_index_cpp::get_package_share_directory. The replacement, ament_index_cpp::get_package_share_path, exists only in ament_index_cpp 1.8.3 and later on Jazzy, and not on Humble.
  The new function calls the replacement when its header exists, and the old function otherwise. Autoware packages can then build on Humble, Jazzy and Lyrical without deprecation warnings.
  * fix(autoware_utils_system): call get_package_share_path only from ament_index_cpp 1.13
  Jazzy has ament_index_cpp::get_package_share_path since ament_index_cpp 1.8.4. A Jazzy build against 1.8.4 then imported the new symbol, and the library stopped with an undefined symbol on a system that still has 1.8.2.
  Call the new function only from ament_index_cpp 1.13 (Lyrical), the first version that deprecates get_package_share_directory. Humble and Jazzy keep the old call, which is not deprecated there.
  The test now looks up ament_index_cpp, which is a declared dependency, and not rclcpp.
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
* test(autoware_utils_system): cover LRUCache get/clear/size/empty/capacity and LRU reorder (`#104 <https://github.com/autowarefoundation/autoware_utils/issues/104>`_)
  The existing parameterized test only exercised put() and contains(). Add
  gtest cases that assert concrete values and branches for the previously
  untested API: get() hit/miss, the splice-to-front recency refresh on get(),
  put() overwriting an existing key while refreshing recency, clear(), and the
  size()/empty()/capacity() invariants (size never exceeds capacity).
  Tests only; no production-code change.
* Contributors: Yutaka Kondo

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
* chore: replace INSTANTIATE_TEST_CASE_P with INSTANTIATE_TEST_SUITE_P (`#73 <https://github.com/autowarefoundation/autoware_utils/issues/73>`_)
  replace INSTANTIATE_TEST_SUITE_P with INSTANTIATE_TEST_CASE_P
* Contributors: Daisuke Nishimatsu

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
* feat(autoware_utils_system): split package (`#38 <https://github.com/autowarefoundation/autoware_utils/issues/38>`_)
  * feat(autoware_utils_system): split package
  * update for compatibility
  ---------
  Co-authored-by: Yutaka Kondo <yutaka.kondo@youtalk.jp>
* Contributors: Takagi, Isamu, Yutaka Kondo

* feat(autoware_utils_system): split package (`#38 <https://github.com/autowarefoundation/autoware_utils/issues/38>`_)
  * feat(autoware_utils_system): split package
  * update for compatibility
  ---------
  Co-authored-by: Yutaka Kondo <yutaka.kondo@youtalk.jp>
* Contributors: Takagi, Isamu

1.2.0 (2025-02-26)
------------------

1.1.0 (2025-01-27)
------------------

1.0.0 (2024-05-02)
------------------
