# ByteMath — Project Rules

ByteMath is a small, header-only 3D math library in C++23 for the ByteEngine family (ByteRender, ByteECS,
ByteAnimation): vectors, quaternions, matrices, transforms and projections, namespace `bytee::math`. It is
standalone: no dependencies. **Correctness, readability and performance, in that order — none optional.**

- Design: `docs/architecture.md`
- Plan: `docs/roadmap.md`

## Workflow
1. One roadmap step at a time. Never implement beyond the current step.
2. Plan the step before coding it; discuss design changes first, update `docs/architecture.md`, then implement.
3. Every step ends with a from-scratch build of **every preset** (`debug`, `release`, `asan`, `tsan`), tests
   passing, benchmarks building, `format_check` clean — then **one commit**. Judge every stage by its **exit code**,
   not only by searching logs for warnings.
4. If a step reveals a problem with an earlier decision, stop and raise it — never silently work around it.

## Zero-noise policy (100% clean)
- Configure, build, link and tests produce **zero warnings** (compiler, linker, CMake, third-party build scripts).
- Running tests and benchmarks produces no output beyond their own results.
- Fix root causes. Suppressing a message is only acceptable when it is provably harmless, and is documented where done.

## Architecture rules (non-negotiable)
1. **Header-only and dependency-free.** Only the C++ standard library. Tests and benchmarks may use pinned
   third-party code (doctest), never the library itself.
2. Layering: `config` ← `scalar` ← `vec` ← `quat` ← `mat` ← `transform` / `projection` ← user code. Lower headers
   never include higher ones.
3. **Conventions are fixed** (architecture §3): right-handed, Y-up, column vectors, column-major storage, `float`,
   reverse-Z depth in [0, 1]. Every function documents what it expects (unit length, non-zero, ...).
4. **Default construction is the neutral value**: zero vectors, identity quaternion / matrices / transform.
5. Plain aggregates with public fields (`v.x`, `q.w`, `m.columns[1]`, `t.rotation`). No getters, no invariants
   hidden in classes, no virtual functions. All types are trivially copyable and standard layout.
6. Operations are free functions found by ADL (`dot(a, b)`, `normalize(v)`, `slerp(a, b, t)`), plus arithmetic
   operators where the meaning is unambiguous. **No static classes, no singletons, no global mutable state**;
   constants are `inline constexpr`.
7. `constexpr` wherever the standard library allows it (everything not needing `sqrt` / trigonometry).
8. No `-ffast-math` assumptions: results must be correct under strict IEEE semantics.

## Performance rules
- No heap allocation, exceptions, RTTI or virtual calls anywhere in the library.
- Small types (`Vec2/3/4`, `Quat`) pass by value; `Mat3`, `Mat4`, `Transform` by `const&`.
- Asserts compile out in Release. Release builds use LTO.
- SIMD only after measuring it against the scalar code (benchmarks in `benchmarks/`); it must not change layouts or
  results beyond rounding.

## Error handling
- The library never throws.
- Programmer errors (normalizing a zero vector, inverting a singular matrix, index out of range):
  `BYTEE_MATH_ASSERT(condition, "message")` — on in Debug, compiled out otherwise (`BYTEE_MATH_ASSERTS`:
  `AUTO` / `ON` / `OFF`). Messages are plain string literals (no `<format>`: these headers are included everywhere).
- Functions with a natural fallback offer a checked variant instead of asserting (`normalize_or(v, fallback)`,
  `try_inverse(m)`).
- No `dynamic_cast` / `typeid`.

## Code style
- Types, classes, enums, concepts: `PascalCase` — `Vec3`, `Quat`, `Mat4`, `Transform`, `Vector`
- Functions, variables: `snake_case` — `normalize()`, `from_axis_angle()`, `look_rotation()`
- **Template parameters: `PascalCase_` (trailing underscore)** — `template <Vector Vector_>`
- Private members: trailing underscore. Public fields of plain structs: plain — `v.x`, `t.translation`
- Constants: `k_` prefix — `k_pi`, `k_epsilon`; axis constants in namespace `axis` (`axis::y`)
- Macros: `BYTEE_MATH_` prefix, `UPPER_SNAKE_CASE`
- Namespaces (all lowercase): `bytee::math`, internals in `bytee::math::detail`.
- Files: `snake_case.hpp` under `include/bytee/math/`. CMake modules: `snake_case.cmake`.
- Formatting enforced by `.clang-format` (the ByteRender style: 4 spaces, 120 columns). Warnings are errors.
- Comments: plain `//`, explaining why and contracts (units, expected lengths, conventions); no Doxygen markup.
- Angles are radians everywhere; `radians()` / `degrees()` convert.

## Modern C++ (C++23)
- `[[nodiscard]]`, `constexpr`, `noexcept` on every function where they apply.
- `std::bit_cast` for type punning (never `reinterpret_cast` between math types and `float` arrays).
- `std::source_location` instead of `__FILE__` / `__LINE__`.
- Templates when they are the right fit, **always constrained with concepts**.

## Platforms & toolchain
- C++23: Apple Clang 15+, Clang 17+, GCC 13+, MSVC 2022 (17.6+).
- Minimum CMake 3.25. Tests: doctest (FetchContent, pinned by version and SHA-256).
