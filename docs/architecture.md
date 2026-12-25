# ByteMath — Architecture

## 1. Goals
- **The math every ByteEngine library shares**: ByteRender (cameras, projections), ByteECS users (positions,
  velocities), ByteAnimation (quaternions, transforms, blending). One set of types, one set of conventions.
- **Easy to use correctly**: plain aggregates, defaults that mean "nothing" (zero / identity), free functions with
  names that say what they do, every precondition written down and asserted in Debug.
- **Animation-grade quaternions**: shortest-path `nlerp` / `slerp`, rotation vectors (log / exp) for angular
  velocities and inertialization, swing-twist decomposition for joint limits, `from_to`, `look_rotation`.
- **Fast without tricks**: small trivially copyable types, `constexpr` where possible, no hidden work. SIMD later,
  measured, with unchanged layouts.
- **Header-only, dependency-free, C++23**, ByteEngine conventions (namespace `bytee::math`, `BYTEE_MATH_` macros).

## 2. Layout
```
include/bytee/math/
  math.hpp          umbrella header
  config.hpp        BYTEE_MATH_ASSERT and build switches
  scalar.hpp        constants (k_pi, k_epsilon), radians / degrees, clamp, saturate, lerp, smoothstep,
                    approx_equal, wrap_angle
  vec.hpp           Vec2, Vec3, Vec4, concept Vector, axis::x / y / z, dot, cross, length, normalize, ...
  quat.hpp          Quat, Hamilton product, rotation of vectors, axis-angle, rotation vectors, from_to,
                    nlerp / slerp, swing-twist, angle_between
  mat.hpp           Mat3, Mat4 (column-major), products, transpose, determinant, inverse, quaternion conversions
  transform.hpp     Transform (translation, rotation, scale), composition, inverse, blending, matrix conversion
  projection.hpp    look_to / look_at, reverse-Z perspective (finite and infinite) and orthographic
tests/              doctest unit tests (one file per header) and death tests
benchmarks/         micro-benchmarks
```
Each header includes only the ones before it (`config` ← `scalar` ← `vec` ← `quat` ← `mat` ← `transform`,
`projection`).

## 3. Conventions
| | |
|---|---|
| Handedness | Right-handed: X right, **Y up**, Z toward the viewer. Cameras and `look_rotation` look along **-Z**. |
| Vectors | Column vectors: `m * v`, and `a * b` applies `b` first. |
| Storage | Column-major (`Mat4::columns[c]` is column `c`), identical to GLSL — uploads with `memcpy` / `to_array`. |
| Scalars | `float` only. |
| Angles | Radians. Positive rotation is counter-clockwise looking down the axis toward the origin. |
| Quaternions | Hamilton convention, stored `x, y, z, w` (like glTF). `a * b` rotates by `b`, then `a`. |
| Depth | Reverse-Z in [0, 1]: depth 1 at the near plane, 0 at the far plane (or infinity). Clear to 0, test GREATER. |
| Clip space | Y up. Vulkan's flipped Y is the RHI's business (ByteRender flips the viewport). |

These match ByteRender's conventions, so matrices built with ByteMath can be handed to it unchanged. ByteRender itself
does not depend on ByteMath.

## 4. Types
All types are aggregates, trivially copyable, standard layout, with exact sizes (static_asserted):

| Type | Fields | Size | Default |
|---|---|---|---|
| `Vec2` / `Vec3` / `Vec4` | `x, y[, z[, w]]` | 8 / 12 / 16 | zero |
| `Quat` | `x, y, z, w` | 16 | identity (`w = 1`) |
| `Mat3` | `std::array<Vec3, 3> columns` | 36 | identity |
| `Mat4` | `std::array<Vec4, 4> columns` | 64 | identity |
| `Transform` | `Vec3 translation; Quat rotation; Vec3 scale` | 40 | identity (`scale = 1`) |

- No alignment beyond `float`: `Vec3` stays 12 bytes so it can describe vertex data and packed arrays directly.
  SIMD-friendly layouts (SoA batches) are a ByteAnimation concern; ByteMath may add batch helpers later.
- Element access by name (`v.x`), by index (`v[i]`, asserted, `constexpr`), and for matrices `m.columns[c][r]`.
- `==` is exact (defaulted); `approx_equal(a, b, tolerance = k_epsilon)` compares with a tolerance relative to the
  magnitude (`|a - b| <= tolerance * max(1, |a|, |b|)` per component).
- `Vector` is the concept for `Vec2 | Vec3 | Vec4`; functions shared by all three (`length`, `normalize`, `lerp`,
  `distance`, `approx_equal`, ...) are written once against it.

## 5. Operations
### Vectors
`+ - * /` (with scalars and component-wise between vectors), unary `-`, compound assignment; `dot`, `cross`
(`Vec3`), `length`, `length_squared`, `distance`, `distance_squared`, `normalize` (asserts non-zero),
`normalize_or(v, fallback)`, `lerp`, `min`, `max`, `abs`, `clamp`, `reflect`, `project`, `perpendicular` (`Vec3`,
any unit vector perpendicular to the input), `angle_between`, swizzles `xy()` / `xyz()`, `extend(Vec3, w)`.

### Quaternions
- `a * b` (Hamilton product), `q * v` (rotates a `Vec3`, `q` unit length), `dot`, `length`, `normalize`,
  `conjugate`, `inverse` (any non-zero quaternion; for unit ones it equals `conjugate`).
- Construction: `from_axis_angle(axis, angle)`, `from_rotation_vector(v)` (exp: direction = axis, length = angle),
  `from_to(from, to)` (shortest rotation between unit vectors, including opposite ones), `look_rotation(forward, up)`
  (maps -Z to `forward`, +Y toward `up`; in `mat.hpp`, since it builds a rotation matrix).
- Inspection: `to_axis_angle(q)`, `to_rotation_vector(q)` (log, shortest path, `|v| <= pi`), `angle_between(a, b)`,
  `swing_twist(q, axis)` → `{swing, twist}` with `q == swing * twist` and `twist` about `axis`.
- Interpolation: `nlerp(a, b, t)` (fast, shortest path — the default for blending), `slerp(a, b, t)` (constant
  angular speed, shortest path, falls back to `nlerp` for nearly equal rotations).
- `approx_equal` compares components; `approx_same_rotation(a, b)` treats `q` and `-q` as equal.

### Matrices
`Mat3` and `Mat4`: products with matrices and vectors, `transpose`, `determinant`, `inverse` (asserts a non-zero
determinant), `try_inverse` (`std::optional`), `transform_point` / `transform_vector` (`Mat4` with an implied
`w = 1` / `0`), `project_point` (divides by `w`), `translation_matrix`, `scale_matrix`, `to_mat3(Quat)`,
`to_mat4(Quat)`, `to_mat4(Mat3)`, `to_mat3(Mat4)` (upper-left), `to_quat(Mat3)` (rotation matrices only),
`to_array(Mat4)` → `std::array<float, 16>`.

### Transforms
`Transform` = scale, then rotate, then translate (TRS, the glTF order).
- `parent * child`: `child` expressed in `parent`'s space. `transform_point`, `transform_vector`,
  `inverse_transform_point`, `inverse`.
- **Exact for uniform scale.** With non-uniform scale, composition multiplies scales component-wise and drops the
  shear a matrix would carry (the standard animation trade-off; use `Mat4` when shear matters).
- `lerp(a, b, t)`: translation and scale linearly, rotation with `nlerp` — what pose blending needs.
- `to_mat4(t)`, `to_transform(m)` (decomposes an affine matrix without shear; a negative determinant becomes a
  negative X scale), `approx_equal`.

### Projections
`look_to(eye, forward, up)`, `look_at(eye, target, up)`, `perspective_reverse_z(fov_y, aspect, z_near)` (infinite
far plane), `perspective_reverse_z(fov_y, aspect, z_near, z_far)`, `orthographic_reverse_z(left, right, bottom, top,
z_near, z_far)`. The planes are `z_near` / `z_far` because `<windows.h>` defines `near` and `far` as macros.

## 6. Errors and preconditions
- `BYTEE_MATH_ASSERT(condition, "message")` reports the condition, message and source location, then aborts. On
  unless `NDEBUG`, or forced with `BYTEE_MATH_ENABLE_ASSERTS` / `BYTEE_MATH_DISABLE_ASSERTS` (CMake:
  `BYTEE_MATH_ASSERTS` = `AUTO` / `ON` / `OFF`). All translation units of a program must agree.
- Asserted: zero-length `normalize`, singular `inverse`, out-of-range indices, parallel `look_rotation` / `look_to`
  inputs, invalid projection parameters. Unit-length inputs are documented but not asserted (too costly to check
  everywhere, and slightly-off inputs are normal after accumulation).
- In constant evaluation a failing assert is a compile error.
- `bytee::math` defines `NOMINMAX` for its users on Windows: `<windows.h>`'s `min` / `max` macros would break
  `math::min` / `math::max`.

## 7. Build and testing
- CMake INTERFACE target `bytee::math`; presets `debug`, `release` (LTO), `asan` (ASan + UBSan), `tsan`.
- Options: `BYTEE_MATH_ASSERTS`, `BYTEE_MATH_WARNINGS_AS_ERRORS`, `BYTEE_MATH_LTO`, `BYTEE_MATH_BUILD_TESTS`,
  `BYTEE_MATH_BUILD_BENCHMARKS`, `BYTEE_MATH_SANITIZE`.
- Tests check identities rather than single values where possible (`inverse(m) * m == identity`,
  `to_quat(to_mat3(q))` is the same rotation, `swing * twist == q`, ...) over many random inputs with a fixed seed,
  plus `static_assert`s for the `constexpr` subset. Death tests check every assert's report.
