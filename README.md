# laser_intent

ROS 2 Jazzy: project a Nav2 path onto the floor with a galvo laser (Helios DAC).

```text
/plan (odom) --TF--> base_link floor points --four-corner calibration--> mirror coords [-1,1]
             --> laser frame (blanked travel, rails, optional arrows) --> Helios DAC
```

- `laser_projection_core`: no ROS. Calibration, frame building, Helios/UDP backends,
  `StreamingBackend` (watchdog), SVG renderer.
- `laser_projection_ros`: the node (`/plan`, `/laser_color`, `/laser_brightness`, `/laser_command`, TF, params).

## Build and run

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_jazzy
colcon build --packages-up-to laser_projection_ros --symlink-install
source install/setup.bash
ros2 launch laser_projection_ros laser_projection.launch.py
```

The launch file loads `laser_projection_ros/calibration/calibration.yaml` and uses
`backend:=helios`, the `.timeoutfix` Helios library, `scan_rate:=20000`,
`point_spacing:=0.01`, `robot_width:=0.50`. Override any of them as launch arguments,
e.g. `render_rate_hz:=30` or `calibration_file:=/path/to/other.yaml`.

## Calibration (calibration.yaml)

Four floor points measured by hand in `base_link` (metres, x forward, y left), and
the mirror rectangle `[min_x, min_y, max_x, max_y]` they correspond to. Corner `i`
maps to mirror corner `i` in the order `(min_x,min_y) (max_x,min_y) (max_x,max_y)
(min_x,max_y)`. Path drawing is disabled without it (raw/svg still work).

To measure a point: `ros2 topic pub --once /laser_command std_msgs/msg/String "{data: 'raw 0.5 -0.6'}"`
puts a dot at that mirror coordinate; measure where it lands on the floor.

## Behaviour flags (test one at a time)

| Parameter | Default | Effect |
|---|---|---|
| `render_rate_hz` | `0` | `0`: draw each `/plan` once (original). `>0`: re-draw at this rate with the latest TF so the drawing stays fixed on the floor while the robot moves. |
| `stream_frames` | `false` | Needs `render_rate_hz > 0`. Output thread re-sends frames and blanks if they are not refreshed (100 ms); Helios plays each frame once, so the laser goes dark if the node dies. |
| `path_timeout` | `3.0` | Seconds without a new `/plan` before blacking out. |
| `tf_max_age` | `0.5` | Continuous mode blacks out if the latest robot TF is older than this. |
| `max_scan_rate` | `30000` | Refuses to start if `scan_rate` is higher. |

Safety behaviour (always on): a failed send, TF failure, invalid path, or path with
no calibration blacks out instead of leaving the previous frame playing. Blackout on
Helios = SDK `Stop()` (firmware blanks colours and centres XY) + shutter closed.
Frames over 4095 points or scan rates outside [7, 65535] are rejected instead of
being silently resampled by the SDK.

## Brightness (PWM for on/off laser drivers)

Our laser driver is TTL (on/off): below a low threshold a colour channel is off, above it
fully on, so values like `color_g:=128` don't dim it. With `color_modulation:=pwm` (the
default) every lit point is sent at 0 or 255 per channel, and the share of points that are
on sets the brightness (`channel/255 * brightness`). On-points are spread as evenly as
possible (0.5 = on, off, on, off). This applies to everything drawn: paths, indicators,
SVG and raw frames.

```bash
ros2 launch laser_projection_ros laser_projection.launch.py brightness:=0.5
ros2 topic pub --once /laser_brightness std_msgs/msg/Float32 "{data: 0.25}"  # live
```

| Parameter | Default | Meaning |
|---|---|---|
| `color_modulation` | `pwm` | `pwm` (on/off driver) or `analog` (driver with real dimming) |
| `brightness` | 1.0 | 0.0 to 1.0; changed live on `/laser_brightness` (`brightness_topic`) |
| `pwm_run_length` | 1 | switch in runs of N points if the driver can't follow single-point pulses |

At low brightness the lit points are visibly separated (gap ~ `point_spacing / brightness`).
Brightness doesn't depend on spacing, so a smaller `point_spacing` gives finer dashes at the
cost of more points per frame. Single-point pulses last `1 / scan_rate` (50 us at 20 kpps).

## Intent indicators (experimental)

Shapes are built in `base_link` metres (`laser_projection_core/indicators.hpp`) and
drawn through the calibration; `~/debug_path` in RViz shows exactly what is drawn.

| Parameter | Default | Effect |
|---|---|---|
| `path_style` | `rails` | `rails` (robot width), `chevrons` (">" of `chevron_size` 0.18 m every `chevron_spacing` 0.35 m, flowing at `chevron_speed`), `none` |
| `turn_arrow` | `false` | Curved arrow ahead of the robot when the path heading `turn_lookahead` (1.0 m) ahead differs by more than `turn_threshold_deg` (30); curls left for counter-clockwise, right for clockwise; sweep follows the turn up to a U-turn. When the robot turns on the spot or the path points behind it, the direction comes from the yaw rate on `cmd_vel_topic` (`/cmd_vel`). Once `cmd_vel` is seen, the arrow only shows while the robot is being driven, so it disappears when the robot stops. `turn_arrow_x` (1.0 m), `turn_arrow_radius` (0.375 m) size it. |
| `stop_line` | `false` | Bar across the goal once it is within `stop_line_range` (2.5 m) |

Chevrons animate only with `render_rate_hz > 0`. The turn arrow's default size fits
inside the measured calibration area (checked by a unit test).

## Commands on `/laser_command`

`raw <x> <y>` (dot at mirror coords in [-1,1]), `svg <file>` (see below), `clear`.

## Tests

```bash
colcon test --packages-select laser_projection_core && colcon test-result --verbose
tools/sim/run_sim.sh 30   # no-hardware end-to-end check (UDP backend + fake robot)
```

## Limitations

The four-corner homography assumes a flat floor and an ideal projector; a galvo is
not exactly projective, so expect cm-level error mid/far field. Robot pitch moves far
points a lot (roughly 40 cm per degree at 3 m). Dwell points at corners/blank edges
are not implemented yet.

## Earlier notes (before the safety-streaming branch)

The `map`/`laser_projector` static TF and the projector-TF projection mode below no
longer exist; paths are drawn only through the four-corner calibration.

start tf2:
ros2 run tf2_ros static_transform_publisher   0 0 1 0 0 0 map laser_projector

start laser:
ros2 run laser_projection_ros laser_projection_node --ros-args   -p backend:=helios   -p helios_library:=/home/agx/helios_dac/sdk/cpp/shared_library/libHeliosDacAPI.so.new -p scan_rate:=15000.0 -p point_spacing:=0.001

Draw an arrow:

ros2 topic pub --once /plan nav_msgs/msg/Path "{header: {frame_id: map}, poses: [{header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.995, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.95, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.1, y: -0.952, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.95, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.04, y: -0.952, z: 0.0}, orientation: {w: 1.0}}}]}"

ros2 topic pub --once /plan nav_msgs/msg/Path "{header: {frame_id: map}, poses: [{header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.98, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.96, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.085, y: -0.962, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.96, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: map}, pose: {position: {x: 0.055, y: -0.962, z: 0.0}, orientation: {w: 1.0}}}]}"

draw a single point
ros2 topic pub --once /plan nav_msgs/msg/Path "{header: {frame_id: map}, poses: [{header: {frame_id: map}, pose: {position: {x: 0.07, y: -0.95, z: 0.00}, orientation: {w: 1.0}}}]}"

 ros2 run laser_projection_ros laser_projection_node --ros-args -p backend:=helios -p helios_library:=/home/agx/helios_dac/sdk/cpp/shared_library/libHeliosDacAPI.so.new -p scan_rate:=15000.0 -p point_spacing:=0.001 -p color_r:=0 -p color_g:=100 -p color_b:=0

 ## SVG to Helios

 The ROS node accepts `svg <path>` on `/laser_command` and sends the rendered
 raw-coordinate frame through its configured backend. For Helios, start the
 same node used for the arrow demo:

 ```bash
 source /opt/ros/jazzy/setup.bash
 cd /home/agx/ros2_jazzy
 colcon build --packages-up-to laser_projection_ros --symlink-install
 source install/setup.bash
 ros2 run laser_projection_ros laser_projection_node --ros-args \
   -p backend:=helios \
   -p helios_library:=/home/agx/helios_dac/sdk/cpp/shared_library/libHeliosDacAPI.so.new \
   -p scan_rate:=15000.0 \
   -p svg_bottom_left_x:=-0.8 -p svg_bottom_left_y:=-0.8 \
   -p svg_top_right_x:=0.8 -p svg_top_right_y:=0.8 \
   -p svg_scale_x:=1.0 -p svg_scale_y:=1.0 \
   -p svg_rotation_degrees:=0.0
 ```

 In another terminal, send an SVG. This draws the bundled face sample:

 ```bash
 source /opt/ros/jazzy/setup.bash
 ros2 topic pub --once /laser_command std_msgs/msg/String \
   "{data: 'svg /home/agx/ros2_jazzy/src/laser_intent/test_images/face.svg'}"
 ```

 SVG rendering uses raw mirror coordinates and does not require the projector
 TF. It uses the node's already-initialized Helios backend directly; `svg`
 does not go through the standalone UDP sender. The requested box must be
 ordered and within `[-1, 1]`. Artwork preserves aspect ratio, is centered in
 the box, and SVG top/bottom map to the box's top/bottom. The X/Y scale factors
 are applied around the box center. If scaling would exceed `[-1, 1]`, the
 whole image is uniformly reduced until it fits.
 Wide text keeps its original aspect ratio, so use a wide target box (for example
 `svg_bottom_left_y:=-0.25` and `svg_top_right_y:=0.25`) instead of the default
 square when the lettering appears too short. Native SVG `<text>` must be
 converted to vector paths before rendering.

 Parameters `svg_bottom_left_x/y`, `svg_top_right_x/y`, `svg_scale_x/y`,
 `svg_rotation_degrees`, `svg_hatch_spacing`, `svg_point_spacing`, and
 `svg_max_points` control placement and rendering (`svg_max_points` defaults to
 `500000`). Positive rotation is counterclockwise, around the image center.
 Parameters are read for each `svg` command, so they can be adjusted while the
 node is running, then the SVG command can be sent again. For example:

 ```bash
 ros2 param set /laser_projection_node svg_scale_x 0.7
 ros2 param set /laser_projection_node svg_scale_y 0.7
 ros2 param set /laser_projection_node svg_rotation_degrees 15.0
 ros2 topic pub --once /laser_command std_msgs/msg/String \
   "{data: 'svg /home/agx/ros2_jazzy/src/laser_intent/test_images/face.svg'}"
 ```

 For an image
 with empty or spaced paths, its colors come from the SVG; opacity is ignored.
 `clear` turns the beam off. Observe the laser enclosure, interlocks, and beam
 stop precautions before sending any drawing.

 The renderer supports SVG paths (`M/L/H/V/C/S/Q/T/A/Z`), lines, polylines,
 polygons, rectangles, circles, ellipses, nested groups, common transforms,
 solid hex/RGB colors and common color names, and fill/stroke styling. Filled
 shapes are rendered as horizontal scan-line hatches; tune their spacing in raw
 units with `svg_hatch_spacing` (default `0.1`). `svg_point_spacing` controls
 the maximum distance between output points (default `0.05`).
 Stroke width is treated as a centerline, SVG opacity is ignored with a warning,
 and unsupported SVG elements are reported and skipped. Gradients,
 clipping, and embedded images are not rendered; clipping and masks produce
 warnings and are not applied. The core library also provides a standalone UDP
 sender (`ros2 run laser_projection_core laser_svg_sender --help`) for use with
 the existing `LASER_FRAME` receiver; use the ROS command above to send to
 Helios through the laser node. Invalid settings, oversized frames, and
 malformed SVGs are reported instead of silently clipped.


command to run:
 ros2 run laser_projection_ros laser_projection_node --ros-args   --params-file /home/agx/ros2_jazzy/src/laser_intent/laser_projection_ros/calibration/calibration.yaml   -p backend:=helios   -p helios_library:=/home/agx/helios_dac/sdk/cpp/shared_library/libHeliosDacAPI.so.timeoutfix   -p scan_rate:=20000.0   -p point_spacing:=0.01   -p robot_width:=0.50


 ros2 launch scout_mini_nav custom_navigation.launch.py params_file:=src/scout_mini_nav/config/nav2_params.yaml use_sim_time:=False


ros2 launch scout_base scout_base.launch.py     is_scout_mini:=true is_omni_wheel:=false port_name:=can0

 ros2 launch nav2_bringup rviz_launch.py


ros2 topic pub --once /plan nav_msgs/msg/Path \
  "{header: {frame_id: base_link}, poses: [{pose: {position: {x: 1.0, y: -0.3}, orientation: {w: 1.0}}}, {pose: {position: {x: 1.0, y: 0.3}, orientation: {w: 1.0}}}]}"


# Terminal 1
ros2 launch laser_projection_ros laser_projection.launch.py
# Expect: "Using four-corner calibration..." and "Laser backend initialized (helios)"

# Terminal 2
ros2 topic pub --once /plan nav_msgs/msg/Path "{header: {frame_id: base_link}, poses: [{pose: {position: {x: 1.0, y: -0.3}, orientation: {w: 1.0}}}, {pose: {position: {x: 1.0, y: 0.3}, orientation: {w: 1.0}}}]}"

ros2 topic pub --once /laser_command std_msgs/msg/String "{data: 'raw 0 -0.6'}"