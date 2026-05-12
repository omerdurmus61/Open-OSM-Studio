# ros2_osm_tools

`ros2_osm_tools` is a ROS 2 `ament_python` package for working with Lanelet2 OSM maps in a Qt-based desktop GUI.

It currently provides tools for:

- merging two Lanelet2 OSM files
- transforming OSM node coordinates with a 4x4 matrix
- inspecting OSM maps in 2D and 3D
- browsing traffic regulations and map features
- showing Autoware map validation issues when `autoware_lanelet2_map_validator` is available

## Package Structure

```text
ros2_osm_tools/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/
│   └── ros2_osm_tools
├── launch/
│   └── osm_merger_gui.launch.py
└── ros2_osm_tools/
    ├── __init__.py
    ├── osm_merge_core.py
    ├── osm_transformation_core.py
    ├── osm_inspection_core.py
    └── osm_merger_gui_node.py
```

## Features

### 1. Merge OSM Files

- select a base OSM file
- select a second OSM file to add
- choose an output OSM file
- use automatic or manual ID offset
- offset node, way, and relation IDs from the second file
- update all internal references
- validate duplicate IDs and missing references before saving

### 2. Transform OSM File

- select input and output OSM files
- select `map_projector_info.yaml`
- paste a 4x4 transformation matrix as text
- review the same matrix in a 4x4 grid
- apply the matrix to `local_x`, `local_y`, and `ele`
- update OSM `lat` and `lon` values after projection conversion

### 3. Map Inspector

- open an OSM file for inspection
- visualize the map in 2D and 3D
- zoom and pan the map views
- rotate the 3D view
- browse regulatory elements / traffic regulations
- inspect tags and relation members
- view map statistics such as:
  - node / way / relation counts
  - estimated route length
  - maximum speed limit in km/h and mph
  - coordinate and reference issues
- display Autoware validation issues when available

## ROS Topics

The GUI publishes status messages to:

- `/osm_tools/merge_status`
- `/osm_tools/transform_status`

Both topics use:

- `std_msgs/msg/String`

## ROS Parameters

Declared parameters:

- `auto_offset` default: `true`
- `default_offset` default: `1000000`
- `default_output_name` default: `"merged_lanelet2_map.osm"`

## Dependencies

Main runtime dependencies:

- `rclpy`
- `std_msgs`
- `python3-pyqt5`
- `python3-yaml`
- `python3-pyproj`
- `launch`
- `launch_ros`

## Build

```bash
cd ~/util_pkgs_ws
colcon build --packages-select ros2_osm_tools
source install/setup.bash
```

## Run

```bash
ros2 run ros2_osm_tools osm_merger_gui_node
```

## Launch

```bash
ros2 launch ros2_osm_tools osm_merger_gui.launch.py
```

## Topic Monitoring

```bash
ros2 topic echo /osm_tools/merge_status
ros2 topic echo /osm_tools/transform_status
```

## Notes

- the package keeps GUI logic separate from core OSM processing logic
- the original files under `~/util_pkgs_ws/src/test` are not required by the package at runtime
- Autoware integration in the inspector depends on a local installation of `autoware_lanelet2_map_validator`
