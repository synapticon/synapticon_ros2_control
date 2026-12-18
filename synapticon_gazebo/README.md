# synapticon_gazebo

A HAL for simulated Synapticon drives whose joints move in Gazebo.
With it, a robot runs in simulation on the same hardware interface and controllers as on real drives.
Only the `hal` value differs.

| Part | Role |
|---|---|
| `GazeboCia402Hal` | the `SynapticonHalI` implementation, loaded by `SynapticonSystemInterface` as `hal` value `gazebo_cia402` |
| `gazebo_1dof.urdf.xacro` | an example robot: one drive that turns a flywheel |
| `gazebo_1dof.launch.xml` | Gazebo, the example robot and its controllers |

The package needs Gazebo, which the rest of this repository does not.
It is built only with `SYNAPTICON_HAL_GAZEBO=ON`, otherwise it builds nothing:

```bash
export SYNAPTICON_HAL_GAZEBO=ON
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Export the variable before running rosdep or colcon so both tools see the Gazebo HAL dependencies.
The CMake option alone only enables compilation if those dependencies are already available.
Use `--cmake-clean-cache` on the first build after changing the setting.

## How it works

Each joint has a simulated CiA 402 drive in the HAL, with the state machine of a real one: the drive must be
enabled before the joint moves, and a quick stop brakes it on the quick stop ramp.
The joint itself is simulated by Gazebo. The HAL talks to two systems of the model through gz-transport:

| Gazebo system | Topic | Use |
|---|---|---|
| `JointStatePublisher` | `/world/<world>/model/<model>/joint_state` | position, velocity and effort of every joint |
| `JointController`, one per joint | `/model/<model>/joint/<joint>/cmd_vel` | the velocity the drive asks of its joint |

The model needs both systems, see the example robot.
The hardware interface runs in its own `ros2_control_node` with `use_sim_time: true`, next to Gazebo.

What differs from a real drive:

- Only the velocity mode (CSV, `mode_of_operation` 9) is served. `setup()` refuses any other mode.
- A drive without power holds its joint at rest, like a drive with a holding brake. The joint does not coast.
- The drive never faults.
- The timeouts of the drive actions run on wall time, not on the time of the simulation.
- `state_timeout` runs on wall time too. A paused simulation is fine, since the control loop then waits as well.
  When Gazebo stalls for longer while the loop runs, `read()` fails and ros2_control reports the hardware.
- Without fresh joint states, a joint counts as following its drive. So the drives still go down in an orderly way
  when Gazebo ends first.

## Parameters

In the `<hardware>` tag:

- `world` and `model`, the names of the Gazebo world and of the spawned model. They name the topics above.
- `joint_state_topic`, for a model whose joint states are on another topic.
- `control_frequency` [500], in Hz, equal to the `update_rate` of the controller manager.
- `connect_timeout` [30], in s: how long `connect()` waits for fresh joint states and a subscriber to each joint's
  command topic, so Gazebo may start later than the controller manager.
- `state_timeout` [1], in s of wall time: `read()` fails when the last joint states are older.

In a `<joint>` tag:

- `command_topic`, for a joint whose `JointController` listens on another topic.
- `energize` [true], `quick_stop_option_code` [6] and `quick_stop_deceleration` [20, in rad/s^2].
  Quick stop option codes 2 and 6 require a positive deceleration.

## Example

```bash
ros2 launch synapticon_gazebo gazebo_1dof.launch.xml
```

The drive comes up without power. Enable it, then turn the joint at 2 rad/s:

```bash
ros2 service call /drive_controller/set_drive_action synapticon_control_msgs/srv/SetDriveAction "{action: enable}"
ros2 topic pub -1 /forward_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [2.0]}"
```

`headless:=true` runs the Gazebo server without its window.

## Tests

```bash
colcon test --packages-select synapticon_gazebo
colcon test-result --verbose --test-result-base build/synapticon_gazebo
```

The unit tests run the drive and the HAL without Gazebo, and the link to Gazebo against a gz-transport node of the
test.
The launch test starts the example in a Gazebo server without a window, enables the drive, turns the joint and
stops it again. It ends with the joint turning, and checks that every process then shuts down cleanly.

The drive action suite of `synapticon_hardware` does not run on this HAL: most of it needs the position or the
impedance mode, or a drive that faults.
