# ec-driver

Drives an EC66 robot arm of Elite Robots, also sold as Annuo EA66, from a PC, and records what it does.

So far it plans, records, and knows the calls of the controller. The part that sends them is still to come, so nothing
here moves the arm yet.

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

## Use the library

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

`ec::protocol` is what the controller says, and what one can say to it. It takes the bytes of port 8056 as they come:

```cpp
#include <ec-protocol/state_decoder.hpp>

ec::StateDecoder decoder;
for (const ec::State& state : decoder.decode(bytes)) {  // pieces of any size
    // state.time, state.commanded, state.flange, state.speed, state.activity ...
}
```

[docs/controller.md](docs/controller.md) says what these numbers are. The joints and the flange, for example, are not
measured: they are where the controller wants the arm to be.

And it makes the lines for port 8055, where each has to be answered before the next goes out:

```cpp
#include <ec-protocol/motion.hpp>
#include <ec-protocol/obstacle.hpp>

for (const ec::Obstacle obstacle : ec::obstacles(state)) {  // what keeps the arm from moving
    // ec::remedy(obstacle): the command that removes it, if that does not take a person
}
for (const ec::Command& command : ec::commands(trajectory.value())) {
    // ec::to_line(command.request, id): the line to send
    // ec::to_answer(line): what came back
    // ec::confirm(command, result): whether the controller has done it
}
```

With CMake: `add_subdirectory(ec-driver)` and link `ec::arm` or `ec::protocol`. The programs and the tests are not built
then, and only Eigen and Glaze are needed.

## Layout

```
ec-arm/        the arm as geometry
ec-protocol/   what the controller says, and what one can say to it. No network, it takes and gives bytes
apps/          ec-record
docs/          the path file, the controller, and the documents that are cited
testdata/      frames.bin: three states as the arm sent them
external/      pl-record, as a submodule
```

Each source has its test beside it.

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, and `tidy` runs clang-tidy 22.1.8 on every file. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
