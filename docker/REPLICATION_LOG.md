---
venue: IROS
year: 2026
repo: naval-group__LOTUSim
url: https://github.com/naval-group/LOTUSim
commit: 508b11c
paper: "LOTUSim: Multi-Domain Simulator for Marine Robotics"
languages: C++ (Gazebo plugins), Python (examples)
ros: ROS 2 Jazzy (Gazebo Harmonic)
upstream_docker: Dockerfile.dev present, not built as-is (needs LOTUSim-UI-backend/frontend repos beside it and has no way to cap build parallelism); its apt recipe (lotusim install_lotus) reused in docker/Dockerfile.demo
replication_files: docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/entrypoint.sh, docker/run_demo.sh, docker/demo_client.py
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled (assets/models, assets/worlds) + downloaded xdyn physics server (lxdyn 26.12.1 release binary, 9.8 MB)
demo: colcon gtest suite; LRAUV spawned via the multi-agent system and driven at 200 rpm on an xdyn server over ROS 2 (controlling_ships example); two DTMB frigates on two xdyn servers in JONSWAP waves (xdyn_multithread_test.world); gpu_lidar rendered on Mesa llvmpipe (check.sh case)
run_command: docker build -f docker/Dockerfile.demo -t osrr/naval-group__lotusim:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=92 --name osrr_lotusim osrr/naval-group__lotusim:demo
result: partial
result_detail: "gtest 12/12 pass; LRAUV moved 20.1 m in 30 s at 200 rpm (SOG 0.92 m/s, 176 pose msgs on /lotusim/poses); 2 frigates on 2 xdyn servers heave 0.44-2.10 m in Hs 1.5 m waves, 32 poses each; gpu_lidar LaserScan 360 beams on CPU; RESULT: PASS in 95 s"
fixes: physics/xdyn-for-cs is a Git LFS pointer -> xdyn static binary from lxdyn 26.12.1 release (sha256-pinned), invoked as 'xdyn serve-cs'; UI repos omitted (lotusim install_lotus instead of install_ui); colcon parallel-workers 3 via COLCON_DEFAULTS_FILE + MAKEFLAGS=-j3; Mesa EGL/llvmpipe added for headless gpu_lidar
image_size: 4.57 GB
build_minutes: 8
work_minutes: 55
date: "2026-12-15"
---

## Summary

LOTUSim (Gazebo Harmonic + ROS 2 Jazzy world plugins, with vessel dynamics from the external
xdyn physics server) builds unchanged on Ubuntu 24.04 with the upstream apt installer
(`lotusim install_lotus`). The CPU-only headless demo runs the gtest suite, the paper's
"controlling ships" example (spawn an LRAUV through the multi-agent system, drive its propeller
over ROS 2, xdyn integrates the dynamics), the two-frigate multi-server xdyn world in waves, and
a gpu_lidar rendering check. All four parts pass. No upstream file was changed.

## Repository

- Gazebo world plugins in `systems/` (multi-agent system, physics engine interface to xdyn over
  websockets, render interface, custom sensors, power subsystem, waypoint follower) and ROS 2
  interfaces in `interfaces/`. Models, worlds and scenarios in `assets/`; Python/C++/Jupyter
  clients in `examples/`.
- Upstream install routes: Nix flake (main route, binary caches on cachix) and an apt route
  (`scripts/install_dep.sh`, `scripts/lotusim`, `Dockerfile.dev`, which also builds the web UI
  from two separate repos). The physics server xdyn comes from `naval-group/lxdyn` (flake input
  or GitHub release); `physics/xdyn-for-cs` in this repo is a 158 MB Git LFS pointer.
- No neural networks; nothing to train.

## Steps

1. Read README, `Dockerfile.dev`, `scripts/lotusim`, `scripts/install_dep.sh`, `mise.toml`,
   `scripts/check.sh`, `flake.nix`, examples. Upstream `Dockerfile.dev` uses the workspace `src/`
   as build context with `LOTUSim-UI-backend`/`LOTUSim-UI-frontend` cloned beside it, and its
   colcon build runs with all cores, so it was not built as-is (our host allowed at most 3 parallel jobs);
   its apt recipe (`lotusim install_lotus`) is what `docker/Dockerfile.demo` runs.
2. xdyn: `physics/xdyn-for-cs` is an LFS pointer. The flake pins lxdyn rev 3b41fd1
   (2026-11-24), whose release 26.11.2 has no Linux tarball, so the static binary from lxdyn
   26.12.1 (`lxdyn-26.12.1-x86_64-linux.tar.gz`, sha256-pinned) is installed. In that version the
   co-simulation server is `xdyn serve-cs <yml> --dt 0.2 --port <p>` (instead of `xdyn-for-cs`);
   the websocket protocol works with this LOTUSim commit.
3. `docker/Dockerfile.demo`: ubuntu:24.04, copies the repo (all but `docker/`) to
   `/lotusim_ws/src/LOTUSim`, runs `lotusim install_lotus` (ROS 2 Jazzy, gz-harmonic, clang as
   c++, colcon build --merge-install), adds Mesa EGL/DRI, xdyn; non-root `USER lotus`.
   Build parallelism capped with `MAKEFLAGS=-j3` and a colcon defaults file
   (`parallel-workers: 3`); containers run with `--cpus=3`. First build ~8 min (apt ~5 min,
   colcon 17 packages 1 min 38 s, clang warnings only). A first attempt with `COPY .` was
   cancelled and restructured so that editing the demo scripts does not rebuild the workspace.
4. `docker/run_demo.sh` + `docker/demo_client.py` (rclpy client adapted from
   `examples/python-scripts/controlling_ships.py`). The first run passed all parts; the sensor
   case originally followed `check.sh` (no `[Err]` in log within a bounded run), and was then
   strengthened to require an actual LaserScan message on the lidar's gz topic.
5. The second (final) run of the default command, without volumes, passed in 95 s; no container
   left behind.

## Result

```
[demo] xdyn: xdyn 26.12.1 (ad18e57)
[demo] gz sim: Gazebo Sim, version 8.16.0
[demo] === 0. colcon test (gtest suite) ===
[demo] Summary: 12 tests, 0 errors, 0 failures, 0 skipped
[demo] === 1. spawn and drive an LRAUV (controlling_ships example) ===
[client] spawned lrauv_0
[client] drift phase 5s done, pose x=3541.52 y=2043.89 z=-31.31
[client] drive phase 30s at 200 rpm, pose x=3561.39 y=2046.89 z=-31.31
[demo] === 2. two DTMB frigates on two xdyn servers (xdyn_multithread_test.world) ===
[demo] === 3. gpu_lidar sensor rendering on CPU (check.sh case) ===
[demo] ===== summary =====
[demo] PASS  unit tests: Summary: 12 tests, 0 errors, 0 failures, 0 skipped
[demo] PASS  LRAUV control: {"mode": "control", "vessel": "lrauv_0", "pose_msgs": 176, "start_xyz": [3541.521, 2043.892, -31.313], "end_xyz": [3561.389, 2046.892, -31.313], "moved_m": 20.093, "sog_end": 0.918, "ok": true}
[demo] PASS  two frigates: {"mode": "observe", "vessels": {"frigate": {"pose_msgs": 32, "moved_m": 1.803, "z_min": 0.442, "z_max": 2.096}, "frigate1": {"pose_msgs": 32, "moved_m": 3.374, "z_min": 0.442, "z_max": 2.082}}, "ok": true}
[demo] PASS  gpu_lidar render: LaserScan received on /world/sensor_check/model/dtmb/link/base_link/sensor/lidar_sensor/scan, 360 beams (0 finite), no [Err] in gz log
[demo] RESULT: PASS
```

LRAUV trace (from `control_poses.csv`): speed over ground rises from 0.02 m/s (0 rpm) to
0.24, 0.48, 0.64, 0.75, 0.82, 0.87, 0.90 m/s at 4 s intervals under 200 rpm, the first-order
surge response expected from xdyn's Wageningen propeller and hull model. The frigates' altitude
oscillates between 0.44 m and 2.1 m (heave in the JONSWAP Hs 1.5 m sea of `dtmb-xdyn.yml`) while
both servers are stepped from a single Gazebo world (the multi-server case).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/naval-group__LOTUSim.git
cd naval-group__LOTUSim
docker build -f docker/Dockerfile.demo -t osrr/naval-group__lotusim:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=92 \
  --name osrr_lotusim osrr/naval-group__lotusim:demo
# keep the logs, CSV pose traces and xdyn/gz logs:
mkdir -p out && chmod 777 out
docker run --rm -e DEMO_OUT=/out -v $PWD/out:/out osrr/naval-group__lotusim:demo
# options: -e DEMO_SIM_SECONDS=60  -e DEMO_SKIP_TESTS=1
```

## Limitations / notes

- CPU only (GPU containers unavailable on this host at the time); gpu_lidar rendered with Mesa
  llvmpipe via EGL (`--headless-rendering`). No GPU is required for anything in the demo. The
  scan's ranges are all `inf` (the beam is tilted 15 degrees up in an otherwise empty world), so
  this shows the render pipeline works, not range accuracy.
- The web UI (two separate repositories, Node.js) and the Unity 3D renderer were not built; the
  paper's human-in-the-loop UI and immersive interface are therefore not exercised. Aerial (PX4
  x500) scenarios were not run.
- xdyn is lxdyn 26.12.1 rather than the flake-pinned rev 3b41fd1 (no Linux binary released for
  it); the Nix route (`nix run github:naval-group/LOTUSim`) was not tried.
- In part 1, `gz sim` segfaults when stopped with SIGINT after the measurement is complete
  (shutdown-only crash, printed by bash as "Segmentation fault (core dumped)"); it does not
  affect the results.
- xdyn prints a Wageningen advance-ratio warning at 0 rpm (J outside its domain, saturated) and
  a deprecation warning on the DTMB YAML keys; both harmless.
- No quantitative tables from the paper were reproduced (it is a simulator paper; real-time
  performance figures depend on hardware and the Unity renderer).

## Reviewer note (2026-12-15)
Downgraded from success to partial. The simulator core works: tests pass, an LRAUV is driven over ROS 2, two xdyn-backed frigates move in waves, and a lidar renders on CPU. But no number from the paper was compared. The web UI, the Unity renderer and the aerial (PX4) scenarios, all part of what the paper presents, were not built or run. The physics server is the xdyn 26.12.1 release, because the repo's xdyn-for-cs is an LFS pointer and the flake-pinned revision has no Linux binary.
