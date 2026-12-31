# delsys_trignosdk_client_ros2

[![Build](https://github.com/horus-arch/delsys_trignosdk_client_ros2/actions/workflows/build.yml/badge.svg)](https://github.com/horus-arch/delsys_trignosdk_client_ros2/actions/workflows/build.yml)
[![Test](https://github.com/horus-arch/delsys_trignosdk_client_ros2/actions/workflows/test.yml/badge.svg)](https://github.com/horus-arch/delsys_trignosdk_client_ros2/actions/workflows/test.yml)
[![Lint](https://github.com/horus-arch/delsys_trignosdk_client_ros2/actions/workflows/lint.yml/badge.svg)](https://github.com/horus-arch/delsys_trignosdk_client_ros2/actions/workflows/lint.yml)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

ROS 2 node for the **Delsys Trigno wireless EMG sensors**, through the Trigno SDK. It uses the library [delsys_trignosdk_client](https://github.com/horus-arch/delsys_trignosdk_client) and the messages of [human_msgs](https://github.com/horus-arch/human_msgs).

<p align="center">
  <img src="docs/images/trigno_base.png" width="420" alt="The base of the Trigno with its sensors">
</p>

## Features

- Raw EMG of up to 16 sensors, in volts
- Acceleration, angular velocity, magnetic field and orientation
- Name of the muscle and of the body segment
- All sensors in one message, or a topic for each
- Messages as soon as the data arrives
- Gyroscope calibration
- Pairing
- Critical and optional sensors
- Rate and calibration on `/diagnostics`
- Optional reconnection after a loss
- Lifecycle node

The node does not offer everything that the library [delsys_trignosdk_client](https://github.com/horus-arch/delsys_trignosdk_client) can do, for example the filters of each mode, the foot switches, load cells and analog inputs, and the triggers of the base. That is out of the scope of this package, but [contributions](#contributing) are welcome. It was only tested with the **Trigno Avanti**.

## Architecture

The node is a lifecycle node, and only wraps the library: that does the connection and all calculations. The library calls the node on its own thread, and the data is published there.

```mermaid
flowchart LR
    base(["Trigno Control Utility<br/>on Windows"])
    config["config/delsys_trignosdk.yaml"]
    services(["~/calibrate_imu<br/>~/pair"])

    subgraph node["delsys_trignosdk, a lifecycle node"]
        lifecycle["<b>DelsysTrignosdkNode</b><br/>steps of the lifecycle<br/>and the services"]
        client["<b>delsys_trignosdk_client</b><br/>connection · units · time<br/>filter · calibration · report"]
        publisher["<b>DataPublisher</b><br/>values to messages"]
        diagnostics["<b>diagnostics</b><br/>report to words"]
        lifecycle --> client
        client -->|"EMG, inertial data"| publisher
        client -->|"report"| diagnostics
    end

    config -->|"parameters"| lifecycle
    services --> lifecycle
    base <-->|"network"| client
    publisher --> data(["~/emg<br/>~/inertial<br/>~/emg_info"])
    diagnostics --> state(["/diagnostics"])
```

## The folder

| Folder | What goes in |
|---|---|
| `include/delsys_trignosdk_client_ros2/`, `src/` | the node |
| `parameters/` | [the declaration of all parameters](parameters/delsys_trignosdk_parameters.yaml) |
| `config/` | the parameter file to copy and change |
| `launch/` | the launch file, which is also the example |
| `test/` | the tests, without and with a base |
| `docs/` | the pictures |

## Requirements

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [delsys_trignosdk_client](https://github.com/horus-arch/delsys_trignosdk_client#requirements)
- [human_msgs](https://github.com/horus-arch/human_msgs)

## Build

In the `src` folder of a workspace:

```bash
vcs import . < delsys_trignosdk_client_ros2/delsys_trignosdk_client_ros2.repos
```

In the workspace:

```bash
rosdep install --from-paths src --ignore-src -y
```

```bash
colcon build --packages-up-to delsys_trignosdk_client_ros2
```

After this first build, there are short commands in the folder of this package, with the workspace sourced: `make build`, `make test`, and `make` alone shows all of them.

## Usage

1. Start the Trigno Control Utility, and find the places of your sensors: [how to do it](https://github.com/horus-arch/delsys_trignosdk_client#usage).
2. Copy [the parameter file](config/delsys_trignosdk.yaml), and write the address of the Windows computer and your sensors into the copy:

```yaml
/**:
  ros__parameters:
    address: "192.168.1.10"
    sensors: [right_thigh]
    right_thigh:
      number: 1
      muscles: [right_rectus_femoris]
      segment: right_upper_leg
```

3. Start the node:

```bash
ros2 launch delsys_trignosdk_client_ros2 delsys_trignosdk.launch.py config:=$HOME/my_sensors.yaml
```

4. Look at the data:

```bash
ros2 topic echo /sensors/delsys_trignosdk/emg
```

The launch file does the first two steps of the lifecycle by itself:

| Step | What the node does |
|---|---|
| `configure` | reads the parameters, connects, gives each sensor its mode, and waits for its data |
| `activate` | turns the data on |
| `deactivate` | turns the data off; the connection stays |
| `cleanup` | disconnects |

When a step fails, the log says what to do. Then try it again, here for `configure`:

```bash
ros2 lifecycle set /sensors/delsys_trignosdk configure
```

The log also says when a warning begins and when it is over, for example that too little data arrives. `/diagnostics` shows how it is now.

### When something is lost

A sensor that is silent for a short time sends its data again by itself. But after some time without data its calibration is lost, because nobody knows how it has turned. After `lost_timeout` it is lost.

What happens then depends on `critical`:

| A sensor that is lost, or its calibration | What the node does |
|---|---|
| critical | goes through `on_error` to `unconfigured`, and stays there. `configure` and `activate` connect again |
| not critical | warns in the log and on `/diagnostics`; the rest goes on. When nothing is left, it goes to `unconfigured` too |

`critical` is `[all]`, `[none]`, or the names of some sensors.

With `critical: [none]` and `reconnect_attempts` the node connects to a lost base again by itself, and stays `active` meanwhile. Then call `~/calibrate_imu` again. A utility that is just starting refuses at once, so some attempts are short: allow enough of them.

### Parameters

The most important ones. All of them are in [the parameter file](config/delsys_trignosdk.yaml), with their explanation: check it before the first start. The node reads them in the step `configure`.

| Parameter | Description |
|---|---|
| `address` | of the computer with the Trigno Control Utility |
| `sensors` | a name for each sensor. Each one has its own block with the next four |
| `<name>.number` | its place in the base, 1 to 16 |
| `<name>.mode` | [what it measures](https://github.com/horus-arch/delsys_trignosdk_client#modes), and how fast. 64: raw EMG and inertial sensor |
| `<name>.muscles` | the muscle of each EMG channel, as `right_rectus_femoris` |
| `<name>.segment` | the part of the body, as `right_upper_leg` |
| `publish_together` | one message with all sensors, or a topic for each sensor |
| `publish_inertial` | also what the inertial sensors measure. `false`: nothing needs a calibration |
| `critical` | what must work: `[all]`, `[none]`, or the names of some sensors |
| `lost_timeout` | after so many seconds without data a sensor is lost |
| `reconnect_attempts` | only with `critical: [none]`: so often the node connects to a lost base again by itself. Each attempt lasts up to `connect_timeout` |
| `backwards_compatibility` | `false`: the rates come from the modes, as 2148 Hz of EMG in mode 40. `true`: fixed rates, whatever the modes: EMG at 2000 Hz, inertial data at 148 Hz |
| `upsampling` | only with `backwards_compatibility`: EMG at 2000 Hz, or at 1111 Hz with `false` |
| `time_source` | the time of the messages: `estimate`, made regular with the rate of the radio, or `arrival` |
| `diagnostics_period` | seconds between two messages on `/diagnostics`. A loss is looked for at the same time |
| `filter` | who calculates the orientation: `vqf`, `complementary`, `device` or `none`. `device`: the sensor itself, only in [the modes that have it](https://github.com/horus-arch/delsys_trignosdk_client#modes), and without acceleration and angular velocity |

The names of the muscles and of the segments are those of [human_msgs](https://github.com/horus-arch/human_msgs), but any name works.

### Topics

| Topic | Description |
|---|---|
| `~/emg` | the raw EMG of all sensors, one message for each radio frame of 13.5 ms |
| `~/inertial` | what the inertial sensors of all sensors measure, and their orientation |
| `~/emg_info` | how the EMG is measured: device, range and filter. Sent once, also to a late listener |
| `/diagnostics` | how the base and each sensor work, each `diagnostics_period` while the data is on |

With `publish_together: false` the first two are `~/<name>/emg` and `~/<name>/inertial`. What the radio has lost is `NaN`. The axes and the units: see [delsys_trignosdk_client](https://github.com/horus-arch/delsys_trignosdk_client#axes-and-units). The node publishes no transforms.

### Services

| Service | When | Description |
|---|---|---|
| `~/calibrate_imu` | after `configure` | measures the offset of each gyroscope for 3 s, with **all sensors still**. The orientation begins again with heading 0. The answer comes at the end, and each call measures again |
| `~/pair` | before `configure`, **only once for each sensor**: [the base remembers it](https://github.com/horus-arch/delsys_trignosdk_client#pairing) | pairs the first sensor of `sensors` that the base does not have. Then hold its button for 3 s; an Avanti has none: touch a magnet with it. The answer comes when it is paired, or after 30 s |

With each new calibration the topic with the orientation gets a new publisher, so that a listener can notice it.

```bash
ros2 service call /sensors/delsys_trignosdk/calibrate_imu std_srvs/srv/Trigger
```

To pair, start the launch file with `autostart:=false`.

> [!IMPORTANT]
> - **The time is that of the reception,** made regular with the rate of the radio. The delay of the radio, of Windows and of the network is not known, and is not in it.
> - **Nothing calibrates by itself,** unless you set `calibrate_imu_at_connect`. Until then the log and `/diagnostics` say "not calibrated". It is lost at `cleanup`.
> - **Only raw EMG is published.** A mode with the RMS of the EMG is refused.

What to do with an error of the base or of a sensor: see [delsys_trignosdk_client](https://github.com/horus-arch/delsys_trignosdk_client#when-something-goes-wrong).

## Tests

The unit tests need no device: a small fake base simulates the behavior of a real one.

| Tests | Needs | What they check |
|---|---|---|
| Unit | nothing | parameters, messages, lifecycle, services and diagnostics |
| Feature | a base | lifecycle, topics and calibration |
| Performance | a base | rate, jitter, and the latency of each layer |

The unit tests:

```bash
make test
```

For the other two, lay the sensors flat and still on a table. They start the node themselves, with your parameters.

```bash
ros2 run delsys_trignosdk_client_ros2 feature_test --ros-args --params-file $HOME/my_sensors.yaml
```

```bash
ros2 run delsys_trignosdk_client_ros2 performance_test --seconds 60 --ros-args --params-file $HOME/my_sensors.yaml
```

The performance test prints its results, and saves them with all values in `performance_results/`. A failed limit is not always a fault of the software: the distance to the base, the network or a busy computer can cause it too.

## Documentation

- **The sensors and their values:** [delsys_trignosdk_client](https://github.com/horus-arch/delsys_trignosdk_client), with the [manual of Delsys](https://delsys.com/downloads/USERSGUIDE/MAN-025-3-5-Trigno-SDK.pdf)
- **The messages:** [human_msgs](https://github.com/horus-arch/human_msgs)

## Contributing

- Install the tools once, and the checks at each commit once in your clone:

```bash
sudo apt install make clang-format clang-tidy cppcheck pre-commit
```

```bash
pre-commit install
```

- `make format` corrects the format. `make check` runs everything quick: do it before a push.
- Only the unit tests run on GitHub. Before a pull request, run the feature and performance tests with a base.
- A new feature needs a test.

## License

MIT, see [LICENSE](LICENSE).
