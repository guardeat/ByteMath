# ByteMath — Roadmap

One step per prompt. Each step: plan → implement → from-scratch build of every preset, tests, benchmarks build
(zero noise) → one commit.

- [x] **Step 0 — Rules & design.** `CLAUDE.md`, `docs/architecture.md`, `docs/roadmap.md`. Decisions: header-only,
  C++23, `float` only, aggregates with identity defaults, ByteRender's conventions (right-handed, Y-up,
  column-major, reverse-Z).
- [x] **Step 1 — Build system.** CMake (INTERFACE target `bytee::math`), presets (debug / release / asan / tsan),
  warnings as errors, LTO, sanitizers, `.clang-format` + `format` / `format_check`, doctest harness, `config.hpp`
  with `BYTEE_MATH_ASSERT`, death-test harness.
- [x] **Step 2 — Scalars & vectors.** `scalar.hpp`, `vec.hpp`. Tests.
- [x] **Step 3 — Quaternions.** `quat.hpp`. Tests (identities over random rotations).
- [x] **Step 4 — Matrices & projections.** `mat.hpp`, `projection.hpp`. Tests.
- [ ] **Step 5 — Transforms.** `transform.hpp`. Tests (composition against matrices).
- [ ] **Step 6 — Benchmarks & docs.** Micro-benchmarks, README.

## Later
- ByteRender: replace `samples/common/sample_math.hpp` with ByteMath (a ByteRender roadmap step)
- Euler angles (explicit rotation order), `Mat3` / `Mat4` decomposition with shear
- SIMD (`Quat` / `Mat4` products) — only if benchmarks show a win; layouts stay
- Batch (SoA) helpers for ByteAnimation
- Optional `std::formatter` header (kept out of the core headers for compile time)
- Packaging: `install()` + `find_package(ByteMath)`, like ByteRender step 19
