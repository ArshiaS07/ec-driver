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

`ec::arm` is the arm as geometry: where the flange is, and which joints put it there.

```cpp
#include <ec-arm/arm.hpp>

const ec::Geometry arm{0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343};  // m
const Eigen::Isometry3d flange = ec::forward(arm, joints);
for (const ec::Joints& way : ec::inverse(arm, flange)) {  // up to eight
    // way[0] to way[5], rad
}
```

With CMake: `add_subdirectory(ec-driver)` and link `ec::arm`. The tests are not built then.

## Layout

```
ec-arm/      the arm as geometry. No network, no files
docs/        the documents that are cited
```

Each source has its test beside it.

## Develop

`pre-commit run --all-files` checks the formatting. The presets `host` and `host-clang` run the tests with GCC and Clang
under AddressSanitizer and UBSan, and `tidy` runs clang-tidy 22.1.8 on every file. CI runs all of them.

## License

MIT, see [LICENSE](LICENSE).
