# The frames file

Which thing a [path](path-file.md) moves, and from where it is seen. Without this file it is the flange, seen from the
base of the arm. With it, it can be a gripper, seen from a corner of the table. `ec-plan` and `ec-play` read it with
`--frames frames.yaml`. It is YAML:

```yaml
format: ec-driver frames
version: 1
tool:  # seen from the flange
  position: {x: 0, y: 0.05, z: 0.12}  # m
  orientation: {x: 0, y: 0, z: 0, w: 1}
work:  # seen from the base of the arm
  position: {x: -0.4, y: -0.1, z: 0.03}  # m
  orientation: {x: 0, y: 0, z: 0.7071, w: 0.7071}
```

| Entry | Meaning |
|---|---|
| `tool` | the thing that the path moves, seen from the flange. The z axis of the flange points away from the arm, and the hole for the locating pin is on the side of -y (user manual 6.11.3) |
| `work` | the origin and the axes of the path, seen from the base of the arm |
| `position` | the place, in metres |
| `orientation` | the direction: a unit quaternion. Four decimals are enough. The one of `tool` above is no turn |

- So the flange is at `work` · pose · `tool`⁻¹, with the pose from the path file.
- The entries have the names of a [pose in ROS](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Pose.html).
- Every entry has to be there, and no other. A mistake is reported with its line and column.

`ec-info` writes one with a tool and a user frame that were taught on the pendant, here those with the numbers 2 and 1.
What is not given is the flange, or the base:

```
ec-info 192.168.1.200 --save-frames frames.yaml --tool 2 --user 1
```

The controller itself gets joints, so what is chosen on the pendant does not move the path. It only has to know the load,
which belongs to the tool that is chosen for remote: without it the arm holds itself up wrongly (user manual 4.4, 6.11.4).

`ec::parse_frames()` in [`ec-arm/frames_file.hpp`](../ec-arm/frames_file.hpp) reads the file, and `ec::to_text()` writes
it. `ec::plan()` in [`ec-arm/trajectory.hpp`](../ec-arm/trajectory.hpp) takes both frames.
