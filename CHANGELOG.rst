^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package zed_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.3.1 (2026-12-17)
------------------

* Correct the position of the ZED 2i left and right camera frames (depth origin): 10.8 mm in front of the mounting thread with the wide lens, instead of 18.2 mm
* Add the ``narrow`` lens option to the ZED 2i: 9.3 mm in front of the mounting thread, for the 4 mm narrow lens of the cameras built before May 2026
* Contributors: Walter Lucetti

0.3.0 (2026-12-17)
------------------

* Place the left and right camera frames of the ZED X, ZED X Mini, ZED X Nano and ZED 2i at the measured depth origin (entrance pupil of the left lens)
* Add the ``camera_lens`` argument (``wide``, ``narrow`` or ``fisheye``) to select the lens option of the camera
* Update the 3D models of all the cameras from the Stereolabs CAD files (https://www.stereolabs.com/3dmodels), with one model for each lens option
* Add the ZED R GS, ZED R HDR, ZED R Max HDR, ZED R One GS and ZED R One HDR cameras (``zedrgs``, ``zedrhdr``, ``zedrhdrmax``, ``zedronegs``, ``zedronehdr``)
* Add the ``camera_lens`` argument to ``zed_viz.launch.py``
* Add ``scripts/step_to_stl.py`` to generate the meshes from the Stereolabs STEP files
* Add the ZED R tilting bracket: ``enable_bracket`` and ``bracket_tilt`` (degrees, positive down) options, with ``<camera_name>_bracket_link`` at the center of the base as root
* Contributors: Walter Lucetti

0.2.0 (2026-10-07)
------------------
* Fix URDF offset for some camera models
  * Fix optical frame offset values
* Add zexconecore
* Contributors: Walter Lucetti

0.1.5 (2026-05-05)
------------------
* Fix material issue
  Apply againg PR https://github.com/stereolabs/zed-ros2-wrapper/pull/405 to fix the issue https://github.com/stereolabs/zed-ros2-description/issues/2
* Contributors: Walter Lucetti

0.1.4 (2026-04-28)
------------------
* Add ZED X One S model and description
* Add ZED X Nano model and description
* Contributors: Walter Lucetti

0.1.3 (2026-03-09)
------------------
* Rename optical frame links for consistency in URDF and RViz configuration
* Contributors: Walter Lucetti

0.1.2 (2026-02-05)
------------------
* Merge pull request `#1 <https://github.com/stereolabs/zed-ros2-description/issues/1>`_ from pucciland95/main
  URDF xacro and mesh path fix
* Fix file path in CMakeLists.txt for extra files target
* Fix: update include paths in zed_macro.urdf.xacro to use zed_description instead of zed_wrapper
* Fix: changed include path for zed_macro.urdf.xacro from zed_wrapper -> zed_description
* Contributors: Pucciland95, Walter Lucetti

0.1.1 (2026-01-15)
------------------
* Fix CONTRIBUTING
* Fix ROS2 occurrences
* Fix README
* Fix copyright
* Fix build issue
* Contributors: Walter Lucetti

0.1.0 (2026-01-08)
------------------
* Initial commit
* Contributors: Walter Lucetti
