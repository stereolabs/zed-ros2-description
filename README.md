<h1 align="center">
   <img src="./images/Picto+STEREOLABS_Black.jpg" alt="Stereolabs" title="Stereolabs" />   
</h1>

# ROS 2 Description package for ZED Cameras

The `zed-ros2-description` repository installs the `zed_description` ROS 2 package which defines the ZED Camera models to be used with the  [ZED ROS2 Wrapper](https://github.com/stereolabs/zed-ros2-wrapper) and [ZED ROS2 Examples](https://github.com/stereolabs/zed-ros2-examples).

**Note:** This package does not require CUDA and can be used to receive ZED data on ROS 2 machines without an NVIDIA GPU.

## Install the package from the binaries for ROS 2 Humble

The package `zed_description` is available in binary format in the official Humble repository.

`sudo apt install ros-humble-zed-description`

## Install the package from the source code

You can install the `zed_description` package from the source code to obtain the latest updates or for distributions other than Humble (e.g. ROS 2 Foxy).

### Build the repository

#### Dependencies

The `zed_description` is a colcon package. It depends on the following ROS 2 packages:

- ament_cmake_auto
- builtin_interfaces
- xacro
- rosidl_default_generators
- rosidl_default_runtime
- ament_lint_auto
- ament_cmake_copyright
- ament_cmake_cppcheck
- ament_cmake_lint_cmake
- ament_cmake_pep257
- ament_cmake_uncrustify
- ament_cmake_xmllint

#### Clone and build

Open a terminal, clone the repository, update the dependencies, and build the packages:

```bash
cd ~/catkin_ws/src
git clone https://github.com/stereolabs/zed-ros2-description.git
cd ../
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release
echo source $(pwd)/install/local_setup.bash >> ~/.bashrc
source ~/.bashrc
```

> :pushpin: **Note**: If the command `rosdep` is missing, you can install it using the following method:
>
> `sudo apt-get install python-rosdep python-rosinstall-generator python-vcstool python-rosinstall build-essential`
>
> :pushpin: **Note**: The option `--symlink-install` is important, it allows using symlinks instead of copying files to the ROS 2 folders during the installation, where possible. Each package in ROS 2 must be installed and all the files used by the > nodes must be copied into the installation folders. Using symlinks allows you to modify them in your workspace, reflecting the modification during the next executions without the needing to issue a new colcon build command. This is true only for > all the files that don't need to be compiled (Python scripts, configurations, etc.).
>
> :pushpin: **Note**: If you are using a different console interface like `zsh`, you have to change the `source` command as follows: `echo source $(pwd)/install/local_setup.zsh >> ~/.zshrc and source ~/.zshrc`.

## Visualize a camera in Rviz2

You can visualize the 3D model of each camera in Rviz2 (without starting a ZED ROS2 Wrapper node) by using this command:

```bash
ros2 launch zed_description zed_viz.launch.py camera_model:=<camera_model> [camera_lens:=<camera_lens>]
```

where `camera_model` can be one of 'zed', 'zedm', 'zed2', 'zed2i', 'zedx', 'zedxm', 'zedxnano', 'zedxhdrmini', 'zedxhdr', 'zedxhdrmax', 'zedrgs', 'zedrhdr', 'zedrhdrmax', 'virtual', 'zedxonegs', 'zedxones', 'zedxone4k', 'zedxonehdr', 'zedxonecore', 'zedronegs', 'zedronehdr'.

`camera_lens` selects the lens option of the cameras available with several lenses: 'wide' (default), 'narrow' or 'fisheye'.

| Camera model | Lens options |
| --- | --- |
| `zedx`, `zedxm`, `zedrgs`, `zedrhdr`, `zedrhdrmax`, `zedxonegs`, `zedronegs`, `zedronehdr` | `wide`, `narrow` |
| `zedxones`, `zedxonecore` | `wide`, `narrow`, `fisheye` |
| other models | single option, `camera_lens` is ignored |

The ZED SDK does not distinguish the ZED R cameras from the ZED X cameras, and the ZED X One S from the ZED X One GS. Set `camera_model` explicitly to get the right 3D model: `zedrgs` (ZED R GS, ZED X for the SDK), `zedrhdr` (ZED R HDR, ZED X HDR for the SDK), `zedrhdrmax` (ZED R Max HDR, ZED X HDR Max for the SDK), `zedronegs` (ZED R One GS, ZED X One GS for the SDK), `zedronehdr` (ZED R One HDR, ZED X One HDR for the SDK), `zedxones` (ZED X One S, ZED X One GS for the SDK).

The 3D models are in the `meshes` folder, named `<camera_model>_<camera_lens>.stl` (or `<camera_model>.stl` for the cameras with a single lens option). They follow the ROS convention: X forward, Y left, Z up, with the origin on the mounting thread under the camera (`<camera_name>_camera_link`). The ZED R and ZED R One models do not include the tilting bracket. The meshes are generated from the Stereolabs STEP files with [`scripts/step_to_stl.py`](scripts/README.md).

> :pushpin: **Note**: This command must be used only to debug the correct URDF behaviors. It does not start a working ZED node.
