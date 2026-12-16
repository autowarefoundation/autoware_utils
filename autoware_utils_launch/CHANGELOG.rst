^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package autoware_utils_launch
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.13.0 (2026-12-16)
-------------------
* fix(autoware_utils_launch): keep global parameters in scope (`#135 <https://github.com/autowarefoundation/autoware_utils/issues/135>`_)
* Contributors: Mete Fatih Cırıt

1.12.0 (2026-12-14)
-------------------
* fix: to be consistent version in all package.xml(s)
* feat(autoware_utils_launch): remove current-ros-namespace substitution (`#125 <https://github.com/autowarefoundation/autoware_utils/issues/125>`_)
* fix(autoware_utils_launch): install actions and substitutions subpack… (`#124 <https://github.com/autowarefoundation/autoware_utils/issues/124>`_)
  fix(autoware_utils_launch): install actions and substitutions subpackages
  setup.py only listed the top-level package, so a non-editable colcon
  build (no --symlink-install) copied just __init_\_.py into install/,
  leaving out the actions and substitutions subpackages. Importing the
  package then failed with an ImportError when loaded as a
  launch.frontend.launch_extension entry point.
* feat(autoware_utils_launch): create launch file utility (`#119 <https://github.com/autowarefoundation/autoware_utils/issues/119>`_)
* Contributors: Takagi, Isamu, Tetsuhiro Kawaguchi, github-actions

* fix: to be consistent version in all package.xml(s)
* feat(autoware_utils_launch): remove current-ros-namespace substitution (`#125 <https://github.com/autowarefoundation/autoware_utils/issues/125>`_)
* fix(autoware_utils_launch): install actions and substitutions subpack… (`#124 <https://github.com/autowarefoundation/autoware_utils/issues/124>`_)
  fix(autoware_utils_launch): install actions and substitutions subpackages
  setup.py only listed the top-level package, so a non-editable colcon
  build (no --symlink-install) copied just __init_\_.py into install/,
  leaving out the actions and substitutions subpackages. Importing the
  package then failed with an ImportError when loaded as a
  launch.frontend.launch_extension entry point.
* feat(autoware_utils_launch): create launch file utility (`#119 <https://github.com/autowarefoundation/autoware_utils/issues/119>`_)
* Contributors: Takagi, Isamu, Tetsuhiro Kawaguchi, github-actions

1.11.0 (2026-09-18)
-------------------

1.10.0 (2026-08-17)
-------------------

1.9.0 (2026-06-29)
------------------

1.8.0 (2026-06-10)
------------------

1.7.2 (2026-05-02)
------------------

1.7.1 (2026-03-21)
------------------

1.7.0 (2026-03-13)
------------------

1.6.0 (2026-02-20)
------------------

1.5.0 (2025-12-30)
------------------

1.4.2 (2025-05-21)
------------------

1.4.1 (2025-05-15)
------------------

1.4.0 (2025-04-23)
------------------

1.3.0 (2025-03-21)
------------------

1.2.0 (2025-02-26)
------------------

1.1.0 (2025-01-27)
------------------

1.0.0 (2024-05-02)
------------------
