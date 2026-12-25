# ec-driver

Drives an EC66 robot arm of Elite Robots, also sold as Annuo EA66, from a PC, and records what it does.

**Not yet tried on a real arm:** everything that makes a call to the controller, so all motions. It has only met the
simulated arm of this repository. The states of the real one, and paths planned for it, have been checked with recordings.

## Build

Linux, CMake 3.25, Ninja, GCC 15 and [vcpkg](https://vcpkg.io), as of 24 December 2026 or later:

```
git submodule update --init
export VCPKG_ROOT=~/vcpkg
git -C $VCPKG_ROOT pull
cmake --workflow --preset release
```

The first build also builds the libraries: Asio, Eigen, Glaze and GoogleTest. The program is then in
`build/release/apps/`.

## Record

`ec-record` stores every byte that the controller says about the arm, with the time at which it came, until Ctrl-C or,
with `--seconds 60`, for a time:

```
ec-record 192.168.1.200 arm.bsr
```

It only listens. Other programs can listen at the same time, and move the arm. An hour takes 440 MB.

If the connection ends, the recording ends too, with exit code 1. What came before is in the file.

## Look at a recording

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

`ec::arm` is the arm as geometry: where the flange is, which joints put it there, and whether the arm can follow a
[path](docs/path-file.md).

```cpp
#include <ec-arm/arm.hpp>
#include <ec-arm/path_file.hpp>
#include <ec-arm/trajectory.hpp>

const ec::Geometry geometry{0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343};  // m
const Eigen::Isometry3d flange = ec::forward(geometry, joints);
for (const ec::Joints& way : ec::inverse(geometry, flange)) {  // up to eight
    // way[0] to way[5], rad
}

const auto path = ec::parse_path(text);
const auto trajectory = ec::plan({geometry, limits}, path.value(), joints);
if (trajectory) {
    // trajectory->points(): the joints every 20 ms
} else {
    // trajectory.error(): why the arm cannot follow the path, and where
}
```

`ec::protocol` is what the controller says, and what one can say to it. It knows no network: bytes come in, states and
lines come out. [docs/controller.md](docs/controller.md) says what the numbers are. The joints and the flange, for example,
are not measured: they are where the controller wants the arm to be.

`ec::sim` is the simulated controller, for the tests of a program that moves the arm.

With CMake: `add_subdirectory(ec-driver)`, and link `ec::arm` or `ec::protocol`. With `EC_BUILD_APPS` on there are
`ec::driver` and `ec::sim` too.

## Layout

```
ec-arm/        the arm as geometry
ec-protocol/   what the controller says, and what one can say to it
ec-sim/        a simulated controller with its arm
ec-driver/     the arm on the network
apps/          ec-record
docs/          the files, the controller, and the documents that are cited
testdata/      frames.bin: three states as the arm sent them
external/      pl-record, as a submodule
```

Each source has its test beside it.

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, `host-tsan` runs them under ThreadSanitizer, and `tidy` runs clang-tidy 22.1.8 on every
file. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
