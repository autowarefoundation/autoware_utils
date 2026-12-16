^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package autoware_utils
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.13.0 (2026-12-16)
-------------------

1.12.0 (2026-12-14)
-------------------

1.11.0 (2026-09-17)
-------------------

1.10.0 (2026-08-17)
-------------------

1.9.0 (2026-06-29)
------------------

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
* feat: remove managed transform buffer (`#41 <https://github.com/autowarefoundation/autoware_utils/issues/41>`_)
* Contributors: Amadeusz Szymko

1.3.0 (2025-03-21)
------------------
* feat(autoware_utils): update readme as deprecated  (`#51 <https://github.com/autowarefoundation/autoware_utils/issues/51>`_)
  * feat(autoware_utils_geometry): split package
  * compatibility header
  * rename namespace
  * fix namespace
  * feat(autoware_utils_tf): split package
  * fix path
  * fix include path
  * move header
  * feat(autoware_utils): update readme as deprecated
  * add todo comment for test
  * move tests
  ---------
* feat(autoware_utils_tf): split package (`#49 <https://github.com/autowarefoundation/autoware_utils/issues/49>`_)
  * feat(autoware_utils_geometry): split package
  * compatibility header
  * rename namespace
  * fix namespace
  * feat(autoware_utils_tf): split package
  * fix path
  * fix include path
  * move header
  * add todo comment for test
  ---------
* feat(autoware_utils_geometry): split package (`#48 <https://github.com/autowarefoundation/autoware_utils/issues/48>`_)
  * feat(autoware_utils_geometry): split package
  * compatibility header
  * rename namespace
  * fix namespace
  * fix path
  * fix include path
  ---------
* feat: suppress deprecated messages (`#47 <https://github.com/autowarefoundation/autoware_utils/issues/47>`_)
  * use auto-generated header
  * suppress deprecated messages
  ---------
* feat(autoware_utils_tf): rename package (`#46 <https://github.com/autowarefoundation/autoware_utils/issues/46>`_)
* feat(autoware_utils_diagnostics): split package (`#45 <https://github.com/autowarefoundation/autoware_utils/issues/45>`_)
* feat(autoware_utils_debug): split package (`#44 <https://github.com/autowarefoundation/autoware_utils/issues/44>`_)
  * feat(autoware_utils_system): split package
  * update for compatibility
  * feat(autoware_utils_debug): split package
  * apply testing utils
  * feat(autoware_utils_testing): create test utils
  * update test
  * add mock node
  * add test
  * update readme
  * remove testing
  * compatibility
  * fix sample code namespace
  ---------
* feat(autoware_utils_rclcpp): split package (`#40 <https://github.com/autowarefoundation/autoware_utils/issues/40>`_)
  * feat(autoware_utils_rclcpp): split package
  * update test
  * update readme
  ---------
* feat(autoware_utils_uuid): split package (`#39 <https://github.com/autowarefoundation/autoware_utils/issues/39>`_)
  * feat(autoware_utils_uuid): split package
  * update for compatibility
  ---------
* feat(autoware_utils_system): split package (`#38 <https://github.com/autowarefoundation/autoware_utils/issues/38>`_)
  * feat(autoware_utils_system): split package
  * update for compatibility
  ---------
  Co-authored-by: Yutaka Kondo <yutaka.kondo@youtalk.jp>
* feat(autoware_utils_logging): split package (`#37 <https://github.com/autowarefoundation/autoware_utils/issues/37>`_)
  * feat(autoware_utils_logging): split package
  * add deprecated message
  ---------
* feat(autoware_utils_visualization): split package (`#36 <https://github.com/autowarefoundation/autoware_utils/issues/36>`_)
  * feat(autoware_utils_visualization): split package
  * add deprecated message
  * fix test file glob
  ---------
* feat(autoware_utils_math): split package (`#33 <https://github.com/autowarefoundation/autoware_utils/issues/33>`_)
  * feat(autoware_utils_math): split package
  * add math test
  * update readme
  * fix readme
  * move readme code snippets
  * add deprecated message
  * fix test file glob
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
* feat(autoware_utils): porting from universe to core (`#30 <https://github.com/autowarefoundation/autoware_utils/issues/30>`_)
  feat(autoware_utils):replace autoware_universe_utils dependency with autoware_utils for all the packages under universe/planning folder, autoware_utils, solve build conflict: v0.0
* Contributors: 心刚

1.1.0 (2025-01-27)
------------------
* feat(autoware_utils): porting from autoware_universe_utils (`#23 <https://github.com/autowarefoundation/autoware_utils/issues/23>`_)
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
  Co-authored-by: NorahXiong <norah.xiong@autocore.ai>
* chore: sync files (`#17 <https://github.com/autowarefoundation/autoware_utils/issues/17>`_)
* fix(autoware_utils): fix links to issues in CHANGELOG.rst files (`#15 <https://github.com/autowarefoundation/autoware_utils/issues/15>`_)
* Contributors: Esteve Fernandez, JianKangEgon, awf-autoware-bot[bot]

1.0.0 (2024-05-02)
------------------
* Merge pull request `#2 <https://github.com/autowarefoundation/autoware_utils/issues/2>`_ from youtalk/import-from-autoware-common
  feat: import from autoware_common
* add maintainer
* move to autoware_utils
* Contributors: Yutaka Kondo
