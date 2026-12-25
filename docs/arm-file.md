# The arm file

What planning has to know of an arm: how long its links are, and what its joints may do. `ec-info ADDRESS --save
arm.yaml` writes one, `ec-plan` and `ec-play` read it. It is YAML:

```yaml
format: ec-driver arm
version: 1
kinematics:  # m
  d1: 0.095431
  a2: 0.418604
  a3: 0.399137
  d4: 0.122387
  d5: 0.097806
  d6: 0.088343
joint_limits:  # rad, rad/s, rad/s^2, and the same in degrees behind the #
  joint1:
    min_position: -6.283185  # -360.0
    max_position: 6.283185  # 360.0
    max_velocity: 2.617994  # 150.0
    max_acceleration: 5.235988  # 300.0
  joint2:
    # and so on until joint6
```

| Entry | Meaning |
|---|---|
| `kinematics` | the lengths of the arm as the user manual names them (3.1.2.2), in metres. `d1` is the height of the shoulder, `a2` and `a3` are the two long links, `d4` to `d6` the wrist. `ec-info` writes those that the controller has for its own arm |
| `min_position`, `max_position` | how far the joint may turn, in rad |
| `max_velocity` | how fast, in rad/s |
| `max_acceleration` | how quickly it may change its speed, in rad/s². The maker gives no number. `ec-info` writes what takes the joint to its highest speed in half a second |

- **The limits are yours to change.** `ec-info` writes what the arm is built for. Where a wall or a table is near, let a
  joint turn less. The number counts, and what stands behind the `#` is only for the eye.
- The limits have the names that they have in [ROS](https://control.ros.org/master/doc/api/namespacejoint__limits.html).
- Every entry has to be there, and no other. A mistake is reported with its line and column.
- `ec-play` compares the lengths with those of the arm that it is about to move: its flange has to be where the file says.

`ec::parse_arm()` in [`ec-arm/arm_file.hpp`](../ec-arm/arm_file.hpp) reads the file, and `ec::to_text()` writes it.
