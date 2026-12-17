# Camera meshes

`step_to_stl.py` generates the STL files of the `meshes` folder from the camera STEP files published on [stereolabs.com/3dmodels](https://www.stereolabs.com/3dmodels). It is a maintenance tool: it is not installed with the package and is not needed to use it.

## Requirements

Python 3 with numpy and the OpenCascade bindings:

```bash
pip install cadquery-ocp numpy
```

## Usage

Download the STEP files and regenerate all the meshes:

```bash
scripts/step_to_stl.py --download --step-dir /tmp/zed_step --out-dir meshes
```

Regenerate some meshes from STEP files already downloaded:

```bash
scripts/step_to_stl.py --step-dir /tmp/zed_step --out-dir meshes zedx_wide zedx_narrow
```

For each mesh the script prints the triangle count, the bounds in mm and the position of the lens (narrow end of the field-of-view cone of the CAD model) in the ROS frame. Use them to check a new or updated model.

## Configuration

`camera_meshes.json` lists, for each mesh:

- `step`: the STEP file name, as published on the 3D models page.
- `axes`: the ROS X (forward), Y (left) and Z (up) axes expressed as signed STEP axes, e.g. `-y,x,z` when the camera looks towards -Y in the STEP file. The STEP files do not share a common orientation.
- `origin`: the ROS origin in STEP coordinates [mm]: the mounting thread under the housing (`<camera_name>_camera_link`). For the ZED, ZED 2, ZED Mini and ZED 2i it is the origin of the previous meshes, to keep the offsets of `zed_macro.urdf.xacro`.
- `bracket_crop` (ZED R and ZED R One only): removes the tilting bracket, which is fused with the housing in the STEP files. The script keeps what is above the housing bottom (z >= 0) and either between the housing sides (|y| <= `half_width`) or in front of the bracket arms (x >= `x_min`), in mm in the ROS frame.

`brackets` lists the ZED R tilting brackets. Each one is taken from the STEP file of a camera (`mesh`) and gives, in mm in the ROS frame of that camera: the outer face of the bracket arms (`arm_outer`, |y|), the tilt axis (`pivot`, [x, z]), the axis of the lock knobs that slide in the arc slots (`lock`, [x, z]) and the center of the base, under the plate (`base_center`, [x, z]). The script writes `<name>.stl`, the fixed part of the bracket with its origin at the base center, and `<name>_lock.stl`, the lock knobs that turn with the camera, with their origin on the tilt axis. The ZED R GS and ZED R HDR share the same bracket.

`tessellation` sets the mesh resolution. Smaller deflections give finer and larger STL files.

To add a camera, add its entry, run the script for it, and check the result: the lens must be at +X, at the expected baseline (Y) and height (Z), and the bottom of the housing at z = 0.
