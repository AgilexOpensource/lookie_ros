# lookie_bringup

[中文](README.zh-CN.md)

Whole-robot launch files for Lookie: drivers with optional RViz, joint sliders without a robot, kstone_ros whole-body control and VR teleop, each using the config of the selected model.

## Install

Follow the [install guide](../docs/install.md) with [lookie_bringup.repos](lookie_bringup.repos), which lists every repository the robot needs, and all Python SDKs.

## Usage

Each launch file reads the model from `LOOKIE_MODEL`, a directory under [`config/`](config/). Set it once in `~/.bashrc`:

```bash
sed -i '/^export LOOKIE_MODEL=/d' ~/.bashrc
echo 'export LOOKIE_MODEL=lookie__pf-lookie_trio_r01__ee-revo2std_r01' >> ~/.bashrc
source ~/.bashrc
```

| Launch file | Starts |
| --- | --- |
| `lookie.launch.py` | Drivers, `robot_state_publisher` and optionally RViz |
| `kstone.launch.py` | kstone_ros whole-body control; check it with `ros2 topic echo /trio/kstone/state --qos-durability transient_local --full-length` |
| `teleop.launch.py` | VR teleop, see [VR teleop](#vr-teleop) |

Start them in this order, one per terminal, after the CAN interfaces listed in [lookie_driver](../lookie_driver/README.md#can-interfaces) are up.

> **Warning:** With the default `driver_ros.yaml` (`auto_enable: true`, `control_enabled: true`), `lookie.launch.py` enables every motor as soon as the drivers start. `kstone.launch.py` drives the robot as soon as it receives fresh feedback: it starts from the measured pose, then the arms settle for a few seconds (null space). Keep the area around the robot clear before starting either.

### lookie.launch.py

```bash
ros2 launch lookie_bringup lookie.launch.py
```

This starts `lookie_driver` and `robot_state_publisher` from `lookie_description` `display.launch.py`, which follows `driver/feedback/joint_states` and never publishes commands. `rviz:=true` also opens RViz.

Without a robot, `sim:=true` skips the drivers and starts joint sliders at the `initial` pose; the Center button returns to it. The sliders publish `driver/feedback/joint_states`, so kstone and RViz see them as the robot. There is no chassis odometry, so add `fixed_frame:=base_footprint`:

```bash
ros2 launch lookie_bringup lookie.launch.py sim:=true rviz:=true fixed_frame:=base_footprint
```

> **Note:** In simulation kstone's `base` feedback group stays stale (`fresh: false` in the state) and the chassis cannot move; kstone's joint commands do not reach the sliders either, so the robot in RViz follows the sliders only. Use [kstone_viewer](../README.md#viewer) to see what kstone commands.

Launch arguments:

- `model`: a directory under `config/`; defaults to `$LOOKIE_MODEL`. `model:=<model>` overrides it for one launch. An unset or unknown model fails with the list of available models.
- `config`: absolute bringup YAML path; empty selects `config/<model>/bringup.yaml`.
- `namespace`: see [Namespaces](#namespaces).
- `sim`: defaults to `false`. `true` skips the drivers and starts joint sliders on the feedback topic.
- `driver`: defaults to `true`; `false` attaches to drivers that are already running.
- `gui`: defaults to `true`. With `sim:=true`, `false` holds the `initial` pose without sliders.
- `rviz`: defaults to `false`; `true` opens RViz. `robot_state_publisher` publishes TF either way.
- `fixed_frame`: RViz Fixed Frame without the namespace; defaults to `odom`. Use `base_footprint` when no chassis odometry is running.

### kstone.launch.py arguments

`model`, `config` and `namespace` are as above. Also:

- `realtime`: defaults to `inherit`, keeping the engine config; `true` / `false` override it.
- `debug_port`: defaults to `inherit`; `7311` enables the debug server, `0` disables it.
- `use_sim_time`: defaults to `false`; use `true` only with a `/clock` publisher. Joint-slider simulation does not publish `/clock` itself.

## Namespaces

Every launch takes `namespace`; empty uses `namespace` from `bringup.yaml` (`trio` or `neo`). Robot nodes and relative topics follow it; shared XR uses `/xr_media`, and chassis `/diagnostics` is absolute. With `trio`:

| Part | Nodes and topics |
| --- | --- |
| Drivers | `/trio/driver/{head,torso,left_arm,right_arm}/...` |
| Chassis | `/trio/driver/chassis/{cmd_vel,odom,battery_state,rc/joy}` |
| Joint bridge | `/trio/driver/feedback/joint_states`, `/trio/driver/control/joint_states` |
| kstone_ros | `/trio/kstone/...` |
| Teleop | `/trio/lookie_teleop` |
| Velocity arbitration | `/trio/twist_mux`; inputs `/trio/lookie_teleop/cmd_vel` and `/trio/navigation/cmd_vel`, output `/trio/kstone/chassis/control/cmd_vel` |
| XR | `/xr_media` (shared, not namespaced) |

TF frames use the prefix `<namespace>/`. kstone uses `trio/odom` as its world frame. The chassis driver broadcasts `trio/odom` → `trio/base_footprint`. The URDF root is `base_footprint` (the ground point under the chassis), so `robot_state_publisher` continues the tree from there, and kstone reads that odometry directly as its root pose. RViz uses Fixed Frame `trio/odom` to show chassis motion. Without a chassis driver or another `odom` source, `trio/odom` does not exist and RViz cannot place the robot; use `fixed_frame:=base_footprint` in that case.

## Configuration

Each model has its own directory under `config/`. The directory name is the model name:

```text
config/
├── <model>/
│   ├── bringup.yaml              # selects every file below
│   ├── driver_motors.yaml        # lookie_driver: head and torso motors
│   ├── driver_ros.yaml           # lookie_driver: node parameters
│   ├── driver_joint_bridge.yaml  # lookie_driver: joint bridge mapping
│   ├── kstone.yaml               # lookie_control: kstone engine config
│   └── teleop.yaml               # lookie_teleop: model-specific values
├── lookie_teleop/common.yaml     # shared by all models
├── lookie_teleop/fastdds.xml     # Fast DDS profile of lookie_teleop
├── xr_media_ros/xr_media.yaml    # shared by all models
└── twist_mux.yaml               # chassis velocity sources, priorities and timeouts
```

`bringup.yaml` paths are `package://<pkg>/<relative>`, absolute, or relative to `bringup.yaml`:

```yaml
namespace: trio
description:
  urdf: package://lookie_description/urdf/lookie__pf-lookie_trio_r01__ee-revo2std_r01.urdf
  collision_urdf: package://lookie_description/urdf/lookie__pf-lookie_trio_r01__ee-revo2std_r01_collision.urdf
  initial: package://lookie_description/config/lookie__pf-lookie_trio_r01__ee-revo2std_r01_initial.yaml
driver:
  robot_yaml: driver_motors.yaml
  params_file: driver_ros.yaml
  bridge_config: driver_joint_bridge.yaml
teleop:  # see VR teleop
  ...
kstone:
  config: kstone.yaml
```

Driver configs are checked against the URDF before any node starts.

To add a model or a URDF revision, add the URDF to `lookie_description` and a new `config/<model>/` directory, then rebuild. No code lists the models.

## VR teleop

```bash
ros2 launch lookie_bringup teleop.launch.py
```

This starts `xr_media_ros` (XR card plus head, left and right camera previews), `lookie_teleop` and `twist_mux`. It does not start `kstone_ros`; start it with `kstone.launch.py` first.

`twist_mux` sits in front of the kstone chassis velocity input: teleop publishes on `lookie_teleop/cmd_vel` and the mux forwards it to `kstone/chassis/control/cmd_vel`. Sources, priorities and timeouts are listed in `config/twist_mux.yaml`; adding a source is one entry there. Teleop is quiet when idle, so it does not hold the topic with zeros and block another source. Without `twist_mux` installed, a warning is logged and teleop writes the kstone chassis input directly (`mux:=false` does the same).

The teleop source currently has priority 100 and timeout 0.15 s; the `navigation` source (`navigation/cmd_vel`) has priority 10 and timeout 0.3 s, so teleop takes over whenever it is active. After joystick release, stopping zeros continue until settling or a 2 s wait expires; that source remains active during the tail. kstone's velocity lease is 0.25 s, and fresh velocity (including zero) outranks pose targets. Without the mux, the kstone velocity input must have only one publisher; other sources must not bypass the mux and write the chassis driver directly.

`lookie_teleop` runs with `config/lookie_teleop/fastdds.xml` so it reaches the loopback-only `xr_media_ros` without `ROS_LOCALHOST_ONLY`; other readers of `/xr_media` (e.g. `ros2 topic echo`) need `ROS_LOCALHOST_ONLY=1` or that file in `FASTRTPS_DEFAULT_PROFILES_FILE`.

Arguments: `model`, `config`, `namespace` (same as above), `xr`, `teleop` and `mux` (default `true`; `false` skips that node).

The `teleop` section of `bringup.yaml` selects the shared files under `config/xr_media_ros/` and `config/lookie_teleop/`, then `teleop.yaml` of the model:

```yaml
teleop:
  xr_media: package://lookie_bringup/config/xr_media_ros/xr_media.yaml
  lookie_teleop:  # applied in order, later files override earlier ones
    - package://lookie_bringup/config/lookie_teleop/common.yaml
    - teleop.yaml
```

`teleop.yaml` holds model-specific `body_axes`, `controller_tcp`, `lean_pivot_m`, end effectors, and Neo waist joints, Home modules, ranges and rate overrides. Effective parameters follow: node defaults → common.yaml → model teleop.yaml → launch overrides.
