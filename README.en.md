# VoxelDeghost

[![CI](https://github.com/hhhycr/voxel-deghost/actions/workflows/ci.yml/badge.svg)](https://github.com/hhhycr/voxel-deghost/actions/workflows/ci.yml)

[<kbd>简体中文</kbd>](README.md) · **English**

**LiDAR point-cloud ghost removal using continuous free-space evidence.**
VoxelDeghost is a header-only C++17 filter with no runtime dependencies outside
the standard library. It removes transient returns from an accumulated voxel
map. It does not detect or classify people.

## Before and after

These views come from a real LiDAR field capture. The unfiltered baseline and
the 0.5-second result use the same recording and the same final frame (1,348
frames). The first figure uses the same local crop, scale, and height slice
throughout and preserves the original RGB in the left and middle panels.
Coral in the third panel marks XY cells occupied in the baseline but absent
after cleanup. It does not mark verified pedestrian points.

![Mid-height field crop: unfiltered map, 0.5-second cleanup, and lost XY occupancy](docs/images/field-residuals.png)

### Additional RGB close-up

The left image shows the cloud before cleanup; the right shows it after
cleanup. The two crops have different framing, so compare them visually.

![RGB close-up comparison: before cleanup on the left, after cleanup on the right](docs/images/field-close-up.png)

## Algorithm

1. Record the current endpoints as hits. Keep the latest point and optional
   RGB payload per voxel, except in voxels already confirmed as free.
2. Traverse the voxels from the sensor origin toward each valid return with a
   3D grid ray traversal. Stop at the return voxel or the configured ray radius;
   the ray does not mark its own return voxel as free. A hit in the same frame
   takes precedence over a ray crossing that voxel.
3. A voxel becomes confirmed free after at least **0.5 seconds** of free
   evidence on consecutive frames. A hit, a frame without free evidence for
   that voxel, or a discontinuity breaks the pending run. A gap of 150 ms or
   more, or an explicitly marked source discontinuity, resets pending runs.
4. Remove the voxel's stored point, if any, and block future points in that
   voxel for the lifetime of the `Cleaner` instance. This also applies to
   voxels that were confirmed free before ever storing a point. A new instance
   starts a new map and clears these decisions.

Defaults: 5 cm voxel size and 3 m free-space ray radius. Points beyond the
radius can still enter the map; only the free-space traversal is range-limited.

## Input and output

Call `process` once per frame, in acquisition order. Supply acquisition time as
nonnegative, strictly increasing integer nanoseconds, plus the sensor origin and
all return coordinates in the same fixed map frame, in meters. Set the optional
fourth argument to `true` when an upstream frame is known to be missing, even
if the timestamp gap is small. A frame with no usable returns provides no free
evidence. Origins and returns must be finite and within +/-200 m per axis;
invalid returns are skipped, and invalid origins or timestamps are rejected.

```cpp
#include <voxel_deghost/cleaner.hpp>

int main() {
    voxel_deghost::Cleaner cleaner;
    const voxel_deghost::Origin origin{0.025, 0.025, 0.025};
    cleaner.process(0, origin, {{1.025f, 0.025f, 0.025f}});
    for (int i = 1; i <= 6; ++i) {
        cleaner.process(i * 100'000'000LL, origin, {{2.025f, 0.025f, 0.025f}});
    }
    // The near point has been cleared; the far return is still in the map.
    return cleaner.voxel_points().size() == 1 && cleaner.erased_points() == 1 ? 0 : 1;
}
```

`voxel_points()` returns a borrowed, unordered map keyed by opaque voxel IDs.
Copy the values if you need a snapshot across future calls to `process`. Use one
instance per mapping session. Synchronize access externally if used across
threads. The caller supplies registered points, poses, and any file I/O.

## Build and test

From the repository root, with a C++17 compiler:

```sh
c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude tests/cleaner_test.cpp -o voxel-deghost-test
./voxel-deghost-test
```

The tests generate their own inputs; no datasets or sensor hardware are needed.

## Limitations

The filter cannot distinguish a pedestrian from another transient object. An
object that is never followed by a valid ray through its former position may
stay in the map. Pose error, occlusion, or sparse returns can cause residual
ghosts or remove static structure. Once confirmed, a voxel will not accept even
a legitimate later return in the same session. Do not use the filtered map as
evidence that an area is currently obstacle-free. This is a map cleanup filter,
not a live obstacle detector or a safety system.

## License

The source code is provided under the Apache License, Version 2.0. See
[LICENSE](LICENSE). The field-capture illustrations are not covered by the
source-code license.
