# ec-driver

Drives an EC66 robot arm of Elite Robots, also sold as Annuo EA66, from a PC, and records what it does.

## Build

Linux, CMake 3.25, Ninja, GCC 15 and [vcpkg](https://vcpkg.io), as of 24 December 2026 or later:

```
export VCPKG_ROOT=~/vcpkg
git -C $VCPKG_ROOT pull
cmake --workflow --preset release
```

The first build also builds the libraries, Eigen and GoogleTest.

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

`ec::protocol` is what the controller says. It takes the bytes of its port 8056 as they come:

```cpp
#include <ec-protocol/state_decoder.hpp>

ec::StateDecoder decoder;
for (const ec::State& state : decoder.decode(bytes)) {  // pieces of any size
    // state.time, state.commanded, state.flange, state.speed, state.activity ...
}
```

[docs/controller.md](docs/controller.md) says what these numbers are. The joints and the flange, for example, are not
measured: they are where the controller wants the arm to be.

With CMake: `add_subdirectory(ec-driver)` and link `ec::arm` or `ec::protocol`. The tests are not built then.

## Layout

```
ec-arm/        the arm as geometry
ec-protocol/   what the controller says. No network, it takes and gives bytes
docs/          the path file, the controller, and the documents that are cited
testdata/      frames.bin: three states as the arm sent them
```

Each source has its test beside it.

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, and `tidy` runs clang-tidy 22.1.8 on every file. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
