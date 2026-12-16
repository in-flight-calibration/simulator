# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

The workspace rules live in AGENTS.md and apply in full:

@AGENTS.md

## Commands

- Full integration run (builds everything, then launches): `./simulator.sh` from the workspace root.
- Focused build: `source /opt/ros/lyrical/setup.bash && source install/setup.bash && colcon build --packages-select <package>`. For `px4_msgs`, add `--cmake-force-configure` so the `msg/*.msg` glob is re-evaluated.
- Building `px4` (or the whole workspace) needs `PX4_CMD` in the environment: `set -a; source .env; set +a` first. Don't print `.env` values.
- Launch without the bundled router: `ros2 launch simulator launch.py config:=config.yaml zenoh_router:=false`.
- Record and replay: `scripts/record.sh [output_path]` while the simulator runs (after Ctrl+C it writes `video.mp4` into the bag); `scripts/replay.sh <record>` starts its own Zenoh router, so stop the simulator first.
- Regenerate PX4 message definitions: `python3 src/px4_msgs/sync.py`. It shallow-clones `px4_repo`/`px4_branch` from `src/px4_msgs/config.yaml` and copies every message type referenced in `dds_topics_file`, plus their nested dependencies, into `src/px4_msgs/msg/`. Generated files are tracked in `msg/.px4_msgs_generated`. The script refuses to overwrite `.msg` files it did not generate and deletes generated files that are no longer referenced.
- Nothing has unit tests or linters. Check changes with a package build plus a runtime smoke check, such as `src/flightgear/scripts/fgfs_videotest.sh` for the video stream.

## Architecture

- **Transport:** PX4 SITL (built as `px4_sitl_zenoh`) publishes uORB topics directly over Zenoh, and ROS 2 nodes use `rmw_zenoh_cpp`. There is no micro-XRCE agent. Topics such as `/fmu/out/vehicle_attitude` are typed by `px4_msgs`, so the definitions in `src/px4_msgs/msg/` must match the PX4 checkout's `msg/` for the topics in `ifc_dds_topics.yaml`.
- **Configuration:** `config.yaml` is a ROS 2 params file. Everything sits under `/**: ros__parameters`, grouped as `ap.*` (PX4 topics), `camera.*`, `delay.*`, `fg.*` and `gst.*`, and is passed to the `flightgear` executable with `--params-file`. Nodes declare each parameter themselves; there is no yaml-cpp.
- **FlightGear bridge** (`src/flightgear/`): one executable (`main.cpp`) runs four nodes on a MultiThreadedExecutor:
  - `FlightgearProcessNode` reads the camera parameters and `fg.metar` (static weather, passed as `FGFS_METAR`), builds the `Camera` object, publishes the true `CameraInfo` (latched) and starts `scripts/fgfs.sh` through `process.cpp`. The scripts path is compiled in as `SCRIPTS_DIR`, which points at the source tree.
  - `FlightgearControlNode` subscribes to the PX4 attitude and ground-truth position and sends the pose to FlightGear over UDP (`fg.port.control`).
  - `FlightgearVideoNode` receives the GStreamer multicast stream (`gst.*`), remaps it with the camera pixel map and publishes it on `fg.image.fg_image_topic` (`/flightgear/image`, which `record.sh` records as `/compressed`). It stamps each frame with its capture time plus the added delay and holds it until then.
  - `FlightgearDelayNode` follows the `delay.*` schedule from take-off (PX4 status and attitude `timestamp`s) and publishes the added delay on `fg.groundtruth.delay_topic` (latched) on every change.
- **Camera model** (`camera.hpp`/`camera.cpp`, kept free of ROS): this is a pinhole camera with plumb_bob distortion. It computes a larger undistorted render size and FOV for FlightGear, plus a pixel map that the video node applies with OpenCV to produce the published, distorted image. Control and video receive the camera by const reference. The README section "Camera optics" covers what the parameters mean and the barrel-distortion validity limit; invalid optics stop the node.
- **Timers:** use `rclcpp::create_timer(this, get_clock(), rclcpp::Duration, cb)`, not `create_wall_timer` or `std::chrono` (a convention from `.github/copilot-instructions.md`).
