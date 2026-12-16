^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package autoware_utils_geometry
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* feat(autoware_utils_geometry): improve boost_polygon_utils to guard against degenerate inputs (`#117 <https://github.com/autowarefoundation/autoware_utils/issues/117>`_)
  * modify to_polygon2d() and expand_polygon() to guard against degenerate input polygons
  * avoid using std::hypot, guard against division by zero
  * add safe polygon APIs without changing originals
  Keep original to_polygon2d() and expand_polygon() behavior unchanged, and add to_polygon2d_safe() / expand_polygon_safe() that guard against degenerate inputs. Move related tests to the safe APIs.
  ---------
* Contributors: mkquda

1.9.0 (2026-06-29)
------------------
* fix(autoware_utils_geometry): avoid to raise exception if the polygon is empty (`#85 <https://github.com/autowarefoundation/autoware_utils/issues/85>`_)
  * fix: avoid to raise exception if the number of vertices is zero
  * test: fix test not to throw exception
  ---------
  Co-authored-by: Daisuke Nishimatsu <42202095+wep21@users.noreply.github.com>
  Co-authored-by: Yutaka Kondo <yutaka.kondo@youtalk.jp>
* Contributors: Kotaro Uetake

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
* fix(autoware_utils_geometry): handle floating-point errors in segment collision detection (`#86 <https://github.com/autowarefoundation/autoware_utils/issues/86>`_)
  fix(arc_lane_utils): handle floating-point errors in segment collision detection
* ci(pre-commit): autoupdate (`#77 <https://github.com/autowarefoundation/autoware_utils/issues/77>`_)
  * ci(pre-commit): autoupdate
  * style(pre-commit): autofix
  ---------
  Co-authored-by: github-actions <github-actions@github.com>
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* Contributors: Jakub Zeifert, awf-autoware-bot[bot]

1.4.2 (2025-05-21)
------------------
* fix: include tf2/convert.hpp instead of tf2/convert.h (`#67 <https://github.com/autowarefoundation/autoware_utils/issues/67>`_)
* Contributors: Takagi, Isamu

1.4.1 (2025-05-15)
------------------
* fix: include `tf2/utils.hpp` instead of `tf2/utils.h` (`#65 <https://github.com/autowarefoundation/autoware_utils/issues/65>`_)
  * include tf2/utils.hpp
  * style(pre-commit): autofix
  ---------
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* Contributors: Yutaka Kondo

1.4.0 (2025-04-22)
------------------
* chore: sync files (`#61 <https://github.com/autowarefoundation/autoware_utils/issues/61>`_)
  * chore: sync files
  * style(pre-commit): autofix
  ---------
  Co-authored-by: github-actions <github-actions@github.com>
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* feat(autoware_utils_geometry): resolve jazzy maybe-uninitialized (`#63 <https://github.com/autowarefoundation/autoware_utils/issues/63>`_)
  feat(autoware_geometry_utils): resolve maybe-uninitizlied error in jazzy
* ci(pre-commit): quarterly autoupdate (`#60 <https://github.com/autowarefoundation/autoware_utils/issues/60>`_)
  * ci(pre-commit): quarterly autoupdate
  updates:
  - [github.com/igorshubovych/markdownlint-cli: v0.43.0 → v0.44.0](https://github.com/igorshubovych/markdownlint-cli/compare/v0.43.0...v0.44.0)
  - [github.com/adrienverge/yamllint: v1.35.1 → v1.37.0](https://github.com/adrienverge/yamllint/compare/v1.35.1...v1.37.0)
  - [github.com/scop/pre-commit-shfmt: v3.10.0-2 → v3.11.0-1](https://github.com/scop/pre-commit-shfmt/compare/v3.10.0-2...v3.11.0-1)
  - [github.com/pycqa/isort: 5.13.2 → 6.0.1](https://github.com/pycqa/isort/compare/5.13.2...6.0.1)
  - [github.com/psf/black: 24.10.0 → 25.1.0](https://github.com/psf/black/compare/24.10.0...25.1.0)
  - [github.com/pre-commit/mirrors-clang-format: v19.1.6 → v20.1.0](https://github.com/pre-commit/mirrors-clang-format/compare/v19.1.6...v20.1.0)
  - [github.com/cpplint/cpplint: 2.0.0 → 2.0.1](https://github.com/cpplint/cpplint/compare/2.0.0...2.0.1)
  - [github.com/python-jsonschema/check-jsonschema: 0.30.0 → 0.32.1](https://github.com/python-jsonschema/check-jsonschema/compare/0.30.0...0.32.1)
  * style(pre-commit): autofix
  ---------
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* fix(autoware_utils_geometry): fix procedure to check if point is on edge (`#56 <https://github.com/autowarefoundation/autoware_utils/issues/56>`_)
  * fix procedure to check if point is on edge
  * add test cases
  ---------
* fix: convex_full header not found (`#62 <https://github.com/autowarefoundation/autoware_utils/issues/62>`_)
* test(autoware_utils): port unit tests from autoware.universe (`#28 <https://github.com/autowarefoundation/autoware_utils/issues/28>`_)
* fix: boost convex_hull for newer boost versions (`#58 <https://github.com/autowarefoundation/autoware_utils/issues/58>`_)
  * Fix boost convex_hull for newer boost versions
  * Specify the distros for searchability
  * Use boost version for explicity
  ---------
* Contributors: Mitsuhiro Sakamoto, Takagi, Isamu, Tim Clephas, awf-autoware-bot[bot], pre-commit-ci[bot], storrrrrrrrm

1.3.0 (2025-03-21)
------------------
* unify version
* update changelog
* feat(autoware_utils_geometry): split package (`#48 <https://github.com/autowarefoundation/autoware_utils/issues/48>`_)
  * feat(autoware_utils_geometry): split package
  * compatibility header
  * rename namespace
  * fix namespace
  * fix path
  * fix include path
  ---------
* feat(autoware_utils_pcl): split package (`#29 <https://github.com/autowarefoundation/autoware_utils/issues/29>`_)
  * feat(autoware_utils_pcl): split package
  * add maintainer
  * fix build error
  * add compatibility
  * rename package
  * update readme
  ---------
* Contributors: Takagi, Isamu, Yutaka Kondo

* feat(autoware_utils_geometry): split package (`#48 <https://github.com/autowarefoundation/autoware_utils/issues/48>`_)
  * feat(autoware_utils_geometry): split package
  * compatibility header
  * rename namespace
  * fix namespace
  * fix path
  * fix include path
  ---------
* feat(autoware_utils_pcl): split package (`#29 <https://github.com/autowarefoundation/autoware_utils/issues/29>`_)
  * feat(autoware_utils_pcl): split package
  * add maintainer
  * fix build error
  * add compatibility
  * rename package
  * update readme
  ---------
* Contributors: Takagi, Isamu

1.2.0 (2025-02-26)
------------------

1.1.0 (2025-01-27)
------------------

1.0.0 (2024-05-02)
------------------
