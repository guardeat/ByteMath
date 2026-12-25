# ByteMath

Header-only 3D math for the ByteEngine family ([ByteRender](https://github.com/guardeat/ByteRender), ByteECS,
ByteAnimation) in C++23: vectors, quaternions, matrices, transforms and projections, namespace `bytee::math`. No
dependencies.

```cpp
#include <bytee/math/math.hpp>

namespace math = bytee::math;
using math::Quat, math::Transform, math::Vec3;

// Defaults mean "nothing": zero vectors, identity rotations / matrices / transforms.
Transform hips{.translation = {0, 1, 0}};
Transform knee{.translation = {0, -0.5f, 0}, .rotation = math::from_axis_angle(math::axis::x, math::radians(30))};
const Transform knee_in_model = hips * knee;                  // child in parent's space, like matrices
const Vec3 foot = math::transform_point(knee_in_model, Vec3{0, -0.5f, 0});

// Blending and animation-grade quaternions.
const Transform blended = math::lerp(walk_pose, run_pose, 0.3f);           // nlerp for rotations, shortest path
const Quat turn = math::slerp(a, b, t);                                    // constant angular speed
const Vec3 angular_velocity = math::to_rotation_vector(b * math::conjugate(a)) / dt;   // log map
const auto [swing, twist] = math::swing_twist(joint_rotation, math::axis::y);         // joint limits
const Quat aim = math::look_rotation(target - eye);                        // -Z toward the target

// Camera (reverse-Z, depth in [0, 1]).
const math::Mat4 view = math::look_at(eye, target);
const math::Mat4 projection = math::perspective_reverse_z(math::radians(60), aspect, 0.1f);
const auto floats = math::to_array(projection * view);                     // column-major, ready for the GPU
```

## Features
- **Plain aggregates**: `Vec2/3/4`, `Quat`, `Mat3`, `Mat4`, `Transform` — public fields, designated initializers,
  trivially copyable, exact sizes (`Vec3` is 12 bytes, `Mat4` 64).
- **Free functions with clear names**, written once for all vector sizes (`concept Vector`).
- **Quaternions for animation**: `nlerp` / `slerp` along the shortest path, rotation vectors (`from_rotation_vector`
  / `to_rotation_vector`) for angular velocities and inertialization, `swing_twist`, `from_to` (opposite vectors
  included), `look_rotation`, `angle_between`, `approx_same_rotation` (`q` equals `-q`).
- **Transforms** (TRS, the glTF order): composition, inverse, blending, conversion to and from matrices.
- **Matrices**: products, `transpose`, `determinant`, `inverse` / `try_inverse`, quaternion conversion.
- **Projections**: `look_to` / `look_at`, reverse-Z perspective (infinite or finite far plane) and orthographic.
- **`constexpr`** for everything that does not need `sqrt` or trigonometry.
- **Checked preconditions**: `BYTEE_MATH_ASSERT` in Debug (zero-length `normalize`, singular `inverse`, parallel
  `look_rotation` input, ...), compiled out in Release. Checked variants where a fallback is natural:
  `normalize_or`, `try_inverse`. Never throws.

## Conventions
Right-handed, **Y up**, cameras look along **-Z**; column vectors (`a * b` applies `b` first); column-major storage
like GLSL; `float`; radians; Hamilton quaternions stored `x, y, z, w` like glTF; reverse-Z depth in [0, 1].
Details: [`docs/architecture.md`](docs/architecture.md) §3.

## Performance
1M elements, Apple M5 Pro, Release + LTO (`build/release/bin/bytee_math_benchmarks`), best of 5 runs, scalar code
(no SIMD yet):

| Operation | ns/op |
|---|---|
| `normalize(Vec3)` | 0.22 |
| `Quat * Quat` | 0.60 |
| `Quat * Vec3` | 0.65 |
| `nlerp` | 0.97 |
| `slerp` | 8.7 |
| log + exp (rotation vectors) | 6.1 |
| `swing_twist` | 0.53 |
| `Mat4 * Mat4` | 3.9 |
| `inverse(Mat4)` | 3.7 |
| `to_mat4(Transform)` | 2.1 |
| `lerp(Transform)` (pose blend) | 2.2 |
| Transform hierarchy, local → model, per joint | 5.8 |

## Requirements
- C++23: Apple Clang 15+, Clang 17+, GCC 13+, MSVC 2022 (17.6+).
- CMake 3.25+ to build the tests and benchmarks.

## Use
```cmake
include(FetchContent)
FetchContent_Declare(ByteMath
    GIT_REPOSITORY https://github.com/guardeat/ByteMath.git
    GIT_TAG main   # better: pin a commit
)
FetchContent_MakeAvailable(ByteMath)        # or add_subdirectory(ByteMath)
target_link_libraries(my_game PRIVATE bytee::math)
```
`BYTEE_MATH_ASSERTS` = `AUTO` (Debug only, default), `ON` or `OFF`. On Windows the target defines `NOMINMAX`.

## Build, test, benchmark
```sh
cmake --preset debug && cmake --build --preset debug && ctest --preset debug      # presets: debug release asan tsan
cmake --preset release && cmake --build --preset release && ./build/release/bin/bytee_math_benchmarks
```
Moved the directory? CMake's caches record absolute paths: configure once with `cmake --fresh --preset <preset>` (CMake
older than 3.30: delete `build/`).

## Layout
```
include/bytee/math/   math.hpp (umbrella), config, scalar, vec, quat, mat, transform, projection
tests/                doctest unit tests (identities over random inputs) and death tests
benchmarks/           micro-benchmarks
docs/                 architecture.md, roadmap.md
```

- Rules: [`CLAUDE.md`](CLAUDE.md)

## License
MIT — see [LICENSE](LICENSE).
