# ec-driver

Drives an EC66 robot arm of Elite Robots, also sold as Annuo EA66, from a PC, and records what it does.

It has moved one real arm, an EA66 with version 3.15.3 of the controller, on 25 December 2026. What that arm did is in
[docs/controller.md](docs/controller.md). **Newer than that day, and only tried with the simulated arm:** the tool and the
frame of a path, the wait for the brakes after an emergency stop, the look at the speed that is set on the pendant, and
everything on Windows.
What the driver does not do is under [Limits](#limits).

## Build

On Linux with CMake 3.25, Ninja, GCC 15 and [vcpkg](https://vcpkg.io), as of 24 December 2026 or later:

```
git submodule update --init
export VCPKG_ROOT=~/vcpkg
git -C $VCPKG_ROOT pull
cmake --workflow --preset release
```

On Windows with Git and Visual Studio 2026 or its Build Tools. The workload "Desktop development with C++" brings CMake,
Ninja and vcpkg. In the "x64 Native Tools Command Prompt" of the start menu:

```
git submodule update --init
cmake --workflow --preset windows
```

The first build also builds the libraries: Asio, CLI11, Eigen, Glaze and GoogleTest. The programs are then in
`build/release/apps/` or `build/windows/apps/`. Those for Windows run on other PCs too, from Windows 10 on, and each
run of [CI](https://github.com/ArshiaS07/ec-driver/actions) keeps them as `ec-driver-windows` for 90 days.

## Programs

| Program | What it does | The arm |
|---|---|---|
| `ec-info` | asks the controller for its version, the lengths of its arm, its tools, the last alarms | rests |
| `ec-monitor` | shows what the arm is doing | is only watched |
| `ec-record` | records what the arm is doing | is only watched |
| `ec-plan` | says whether the arm can follow a path | is not needed |
| `ec-move` | turns joints to a place | **moves** |
| `ec-play` | follows a path | **moves** |
| `ec-call` | sends one call of the SDK manual. One that may change something needs `--changes` | depends on the call |
| `ec-sim` | plays a controller with its arm | is simulated |

Each has `--help`. The exit code is 0 if all went well, 1 if not, and 2 for wrong arguments.

### Without an arm

`ec-sim` is an arm at the address 127.0.0.1. All other programs work with it, in another terminal:

```
ec-sim --from 174 -95 91 -86 90 -6
```

```
ec-monitor 127.0.0.1
ec-move 127.0.0.1 --joint 6 --by 10
```

A word typed into `ec-sim` lets something happen to its arm: `stop` presses the emergency stop, `teach` turns the key.

### Follow a path

A [path](docs/path-file.md) says where the flange is to be, and when. `ec-info` writes the [arm](docs/arm-file.md) into a
file, with its lengths and limits:

```
ec-info 192.168.1.200 --save arm.yaml
ec-plan path.txt --arm arm.yaml --from 174 -95 91 -86 90 -6
ec-play 192.168.1.200 path.txt --arm arm.yaml
```

`ec-play` checks the whole path before anything moves: whether the arm reaches every point, and whether each joint stays
within its limits. Then it asks. After a `y` it switches the servos on, turns the joints slowly to the start of the path,
follows it, and switches the servos off. `ec-move` does the same with a single motion.

- The key on the pendant has to be at remote. If the emergency stop is pressed, or somebody else moves the arm, nothing is
  sent. Once the emergency stop is released, the program clears the alarm itself and waits about 5 s for the brakes.
- The speed that is set on the pendant for play and remote slows the arm down here too. The program says so and asks
  anyway.
- **Ctrl-C stops the arm**, and so does closing the terminal. Whatever ends the program, the servos go off. While text is
  marked in the terminal of Windows, the first Ctrl-C only copies it.
- **Only `kill -9`, the task manager, a failing PC or a broken cable prevent that, and then the arm goes on to the end of
  its path.** This does not replace a hand at the emergency stop. When the arm gets out of sight, the program says so
  within about a second.
- `--journal calls.jsonl` writes every call and its answer into a [journal](docs/journal.md).

### With a tool, in a frame of your own

With a [frames file](docs/frames-file.md) the path says where a tool is to be, seen from a corner of the table for example.
`ec-info` copies both from the pendant, or you write the file yourself:

```
ec-info 192.168.1.200 --save-frames frames.yaml --tool 2 --user 1
ec-play 192.168.1.200 path.txt --arm arm.yaml --frames frames.yaml
```

The driver turns poses into joints, and sends joints only. So the tool and the user frame that are chosen on the pendant
move nothing. **The weight of the tool still has to be set there**, for the tool that is chosen for remote, or the arm holds
itself up wrongly.

### Record

`ec-record` stores every byte that the controller says about the arm, with the time at which it came, until Ctrl-C or,
with `--seconds 60`, for a time:

```
ec-record 192.168.1.200 arm.bsr
```

It only listens. Other programs can listen at the same time, and move the arm. **Start it first:** beside other programs
some states come 9 ms late, and fewer of them do for the one that connected first. The time in each state stays right.
That is so even if the PC is too busy to listen: beside a large build, states were read up to 3 s late, and none was
missing. An hour takes 440 MB. If the connection ends, the recording ends too, with exit code 1. What came before is in
the file. Only on Windows a killed `ec-record` may lose up to 4 kB, the last four states.

The file is one of [pl-record](https://github.com/ArshiaS07/pl-record), whose library `pl::record` reads it.
`ec::StateDecoder` turns the bytes into states of the arm:

```cpp
#include <ec-protocol/state_decoder.hpp>
#include <pl_record.hpp>

auto recording = pl::record::Reader::open("arm.bsr");
ec::StateDecoder decoder;
while (const auto chunk = recording->next()) {
    for (const ec::State& state : decoder.decode(chunk->bytes)) {
        // state.time on the controller's clock, chunk->arrival on the PC's
    }
}
```

## Use the libraries

`ec::driver` is the arm on the network. A robot looks and asks. Once it is powered it can move, and when the last copy of
that is gone the arm stands and its servos are off, however the program got there:

```cpp
#include <ec-driver/robot.hpp>

std::stop_source stop;  // stop.request_stop() stops the arm, from any thread
const ec::Result<void> done =
    ec::Robot::connect("192.168.1.200")
        .and_then([&](ec::Robot robot) { return robot.power_up(stop.get_token()); })
        .and_then([&](ec::PoweredRobot arm) { return arm.move(trajectory, stop.get_token()); });
if (!done) {
    std::println("{}", done.error().message);
}
```

`ec::arm` is the arm as geometry: where the flange is, which joints put it there, and whether the arm can follow a path.

```cpp
#include <ec-arm/arm_file.hpp>
#include <ec-arm/path_file.hpp>
#include <ec-arm/trajectory.hpp>

const ec::Arm arm = ec::parse_arm(text_of_the_arm).value();
const Eigen::Isometry3d flange = ec::forward(arm.geometry, joints);
for (const ec::Joints& way : ec::inverse(arm.geometry, flange)) {  // up to eight
    // way[0] to way[5], rad
}

const auto path = ec::parse_path(text_of_the_path);
const auto trajectory = ec::plan(arm, path.value(), joints);
if (!trajectory) {
    std::println("{}", ec::describe(trajectory.error()));  // why the arm cannot follow it, and where
}
```

`ec::protocol` is what the controller says, and what one can say to it. It knows no network: bytes come in, states and
lines come out. [docs/controller.md](docs/controller.md) says what the numbers are. The joints and the flange, for example,
are not measured: they are where the controller wants the arm to be.

`ec::sim` is the simulated controller, for the tests of a program that moves the arm.

With CMake: `add_subdirectory(ec-driver)`, and link `ec::arm` or `ec::protocol`. With `EC_BUILD_APPS` on there are
`ec::driver` and `ec::sim` too.

## Limits

- **Nobody checks what is in the way** of the arm, on the path or on the way to its start.
- **A path is sent as a whole.** On the way it can be stopped, but not changed: there is no steering by a joystick or a
  camera. The controller has a mode for that (2.2.7), which is not used here.
- **The controller does not watch the PC.** When the program dies the arm goes on. Another program can stop it:
  `ec-call 192.168.1.200 stop_trajectory --changes`.
- **The place in the states is the command.** The motors are 22 ms behind it. Nothing here measures where the flange
  really is.
- The arm slows down and speeds up by the times in the path. No program looks for the fastest way to follow it.
- Digital inputs and outputs, a gripper and forces have no functions of their own, only `ec-call`.
- There is no window, only the terminal.

## Layout

```
ec-arm/        the arm as geometry
ec-protocol/   what the controller says, and what one can say to it
ec-sim/        a simulated controller with its arm
ec-driver/     the arm on the network
apps/          the programs
docs/          the files, the controller, and the documents that are cited
testdata/      frames.bin: three states as the arm sent them
external/      pl-record, as a submodule
```

Each source has its test beside it.

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, `host-tsan` runs them under ThreadSanitizer, `tidy` runs clang-tidy 22.1.8 on every
file, and `windows` runs the tests on Windows. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
