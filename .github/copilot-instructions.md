# Copilot Instructions

ROS 2 (Lyrical) colcon workspace: PX4 SITL + FlightGear camera simulation, bridged over Zenoh. See [README.md](README.md) and [AGENTS.md](AGENTS.md).

## Build and run

- `./simulator.sh` (from workspace root): sources the newest `/opt/ros/*`, loads `.env` (provides `PX4_DIR`, `PX4_CMD`, `PX4_TARGET`), runs `colcon build` for the whole workspace, then `ros2 launch simulator launch.py config:=config.yaml`. It is an integration run, not build-only.
- Focused build: source `/opt/ros/lyrical/setup.bash` (and `install/setup.bash`), then `colcon build --packages-select <package>`. For `px4_msgs`, add `--cmake-force-configure`.
- Docker: `./docker/build.sh`, start a host router (`rmw_zenohd` on `localhost:7447`), then `./simulator_docker.sh`. Don't run native and Docker simultaneously (shared host network/ports).
- No automated tests or linters exist for the workspace-owned packages; validate with a package build plus a launch/runtime smoke check. `src/flightgear/scripts/fgfs_videotest.sh` smoke-tests the video stream.
- Docker host router: `export RMW_IMPLEMENTATION=rmw_zenoh_cpp; ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447"]' ros2 run rmw_zenoh_cpp rmw_zenohd`. Host and image must share ROS distro, `rmw_zenoh_cpp`, message definitions, and `ROS_DOMAIN_ID` (PX4 `ZENOH_DOMAIN_ID` too). Apply `config.yaml` edits with `docker compose -f docker/compose.yaml restart`; rebuild the image after source changes; init submodules first (`git submodule update --init --recursive`).
- `setup/ubuntu.sh` makes machine-level changes; inspect before running.

## Architecture

- `src/simulator/launch/launch.py` is the top-level launch: Zenoh router (skip with `zenoh_router:=false`), PX4 launch, FlightGear, and IFC's `mavlink_bridge` (submodule `src/mavlink_bridge`, parameters `mavlink_bridge.*`, connected to the IFC MAVLink link of PX4 instance 0 on UDP 14620; `record.sh` also records its `/mavlink_bridge/*` topics). `config.yaml` is a ROS 2 parameter file (everything under `/**: ros__parameters`, grouped as `ap.*` (PX4 topics), `camera.*`, `delay.*`, `fg.*`, `gst.*`) passed via `--ros-args --params-file`; nodes declare every parameter themselves (no yaml-cpp). Use `rclcpp::create_timer(this, get_clock(), rclcpp::Duration, cb)`, not `create_wall_timer`/`std::chrono`.
- `src/px4/launch/px4.launch.py` runs PX4 SITL via `make px4_sitl_zenoh sihsim_ifc` in the nested `src/px4/PX4-Autopilot/` submodule (follow its own `AGENTS.md` when editing there). The fork adds a MAVLink link for IFC's `mavlink_bridge` (mode `ifc`, PX4 UDP 14600+instance → 14620+instance); SIH steps its lockstep loop at `IMU_GYRO_RATEMAX` (400 Hz) paced by absolute deadlines, so PX4 time does not drift against wall time, and the SITL logger polls `sensor_gyro` so lockstep never waits on it. With default IMU settings attitude comes at 200 Hz and positions at 100 Hz, as on hardware.
- `src/px4_msgs/` is generated from uORB topics (via `-DDDS_TOPICS_FILE` in `PX4_CMD`, default `ifc_dds_topics.yaml`); `src/ifc_msgs/` holds custom interfaces (also the `Autopilot*` messages of `mavlink_bridge`). Both are consumed by `flightgear` and the PX4 build, so keep changes compatible.
- `src/flightgear/` is the C++ ROS 2 bridge: four nodes in one executable: `flightgear_control_node` (pose -> FlightGear UDP), `flightgear_video_node` (GStreamer stream -> image topic; stamps each frame with its capture time plus the added delay from the ground-truth delay topic, holds it until then, polling every 1 ms, and publishes it once), `flightgear_process_node` (starts `fgfs.sh` via `process.cpp`, passing `fg.metar` as `FGFS_METAR` for static weather; owns the `Camera` params and passes it by const& to the other nodes; `camera.hpp` stays ROS-free; publishes the true `CameraInfo` once), `flightgear_delay_node` (publishes the added `Delay` on every change, following `delay.time`/`delay.value` from take-off, timed by the PX4 status and attitude `timestamp`s). `scripts/fgfs.sh` starts FlightGear (headless Xvfb; VirtualGL if installed, else software rendering) plus a GStreamer video sender.
- PlotJuggler packages are in the workspace but not part of the launch path.
- The other workspace scripts live in `scripts/` and find the workspace root themselves. `scripts/swing.py` (run with `.venv/bin/python3`, MAVSDK) starts the simulator, then `take_off` (arm + take-off, returns at take-off detection, when `record.sh` starts recording into the given path or `records/<YYYYmmdd_HHMMSS>`), `climb` (until the take-off ends), `fly_to` (navigation point offset from home) and `swing` (Position mode, sine on the normalized roll stick), then stops the recording and the simulator; settings are constants at the top.
- `scripts/record.sh` ignores Ctrl+C itself; once `ros2 bag record` ends it runs `bag_video.py`, which writes the camera images into `<bag>/video.mp4` (30 fps).

## Conventions

- Keep launch orchestration in `src/simulator/`, FlightGear process/control/video in `src/flightgear/`, schema changes in the relevant msgs package.
- Native `./simulator.sh` behavior must stay unchanged when changing Docker files (all in `docker/`; the container launches with `zenoh_router:=false`, mounts `config.yaml` read-only, uses the same `.env` copied into the image (sourced at build and by `docker/entrypoint.sh`; rebuild after changing it), and requires an NVIDIA GPU).
- Video issues: separate the GStreamer sender from the ROS receiver; check `/tmp/fgfs.log`, `/tmp/gst.log`, node output, then capture/publish rates.
- Don't expose or overwrite `.env`; don't clean/regenerate `build/`, `install/`, `log/`; preserve untracked message-package files.
- Prefer the smallest change consistent with existing code; avoid new state, timing abstractions, or dependencies unless required.
