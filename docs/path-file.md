# The path file

Where the flange of the arm is to be, and when. A text with one waypoint per line, in the format that the
[RGB-D benchmark of TUM](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats) uses for trajectories:

```
# time x y z qx qy qz qw
0 -0.35 -0.086 0.436 0 1 0 0
4 -0.25 -0.086 0.436 0 1 0 0
6 -0.25 -0.086 0.436 0 1 0 0
10 -0.35 -0.086 0.436 0 1 0 0
```

This one goes 10 cm to the side in 4 s, rests for 2 s and comes back, with the flange looking down.

| Column | Meaning |
|---|---|
| `time` | seconds since the start. The first is 0, and each is later than the one before |
| `x y z` | the centre of the flange in the frame of the arm's base, in metres |
| `qx qy qz qw` | the direction of the flange in that frame: a unit quaternion, the scalar last. Four decimals are enough |

- Blanks separate the numbers: spaces or tabs, any number of them. The decimal sign is a point.
- Lines that begin with `#` are comments. Empty lines mean nothing.
- Between two waypoints the flange goes straight and turns evenly, at a steady speed. A curve is a path with many
  waypoints.
- The same pose in two lines is a pause.
- The arm rests at the first and at the last waypoint.

`ec::parse_path()` in [`ec-arm/path_file.hpp`](../ec-arm/path_file.hpp) reads it, and `ec::plan()` in
[`ec-arm/trajectory.hpp`](../ec-arm/trajectory.hpp) says whether an arm can follow it.
