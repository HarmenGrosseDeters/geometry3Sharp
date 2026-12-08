# Plan: .NET 11 migration (rounding policy, CI leg, optional target evaluation)

- **Board row:** OPEN_TOPICS.md §3 "Ready to start", row "Platform/QA/CI: .NET 11 migration"
- **Kind:** owner decision recorded 2026-12-05 (Berlin); PR 1 (`#2333`) and PR 2 (`#2351`) merged 2026-12-07; `#2261` closed
- **Tier:** L for PR 1 (exact arithmetic: `math/Exact*`, `FixedPoint3`, `DeterministicApis.txt`, error bounds); M for
  PR 2 (CI / tooling, gate files: review class 13); M for the optional PR 3
- **Plan status:** decided policy; [initial probe](../research/DOTNET11_COMPATIBILITY_2026-12.md) recorded 2026-12-04.
  Status 2026-12-08: the library-owned conversion is merged (`#2333`), the `.NET 11` CI leg runs on master batches and manual runs (`#2351`), and the O12 decimal-grid contract was restated (`#2377`, `#2357` closed); the optional PR 3 (a `net11.0` target) is not started. The "Current state" section below describes the state before `#2333`.

## Current state

- Recorded in [platform.md](../roadmap/platform.md#open):
  - Library targets `net10.0` (LTS) + `netstandard2.0`; tests target `net10.0` + `net48`.
  - .NET 11 is a standard-term release (STS).
- The [2026-12-04 probe](../research/DOTNET11_COMPATIBILITY_2026-12.md) ran the same net10.0 harness assembly on .NET 10
  and .NET 11: 240 traces matched, six differed. Cause: .NET 11 converts `BigInteger` to `double` correctly rounded
  (nearest, ties to even); .NET 10 and .NET Framework 4.8 truncate toward zero (and keep doing so). Consequences found:
  `ExactPoint3.ApproxVector3d` bits differ, and `FixedArith.ToDouble` (which mimics truncation) no longer matches the
  `BigInteger` path on .NET 11 (`ExactPlanesFixedWidthTests.ToDouble_SameAsBigIntegerConversion` fails there).
- The kernel's raw conversion is `M:System.Numerics.BigInteger.op_Explicit(System.Numerics.BigInteger)~System.Double`, a
  `[sites]` entry in `DeterministicApis.txt` with 11 site lines (master `55e76449`), enforced by the analyzers G3D0001-9.

## Decision (owner, 2026-12-05)

Adopt the .NET 11 semantics instead of working against them, and keep cross-runtime bit identity:

- The library gets its **own correctly rounded conversion** `BigInteger` -> `double` (nearest, ties to even, the
  semantics Microsoft documents for .NET 11) and uses it on **every** runtime (net48 / netstandard2.0, net10.0, net11.0).
- `FixedArith.ToDouble(FixedInt)` switches from truncation to the same rounding, so the fixed-width and `BigInteger`
  paths agree bit for bit again.
- The raw cast leaves `DeterministicApis.txt`; G3D then rejects any raw `(double)BigInteger` left in the kernel scope.
- The determinism contract stays as it is: results are bit-identical across runtimes. It is **not** relaxed to
  "per runtime".
- Rejected: (a) relaxing the contract to per-runtime identity (net10 and net11 would diverge permanently and the
  fixed-width path would need a runtime-dependent rounding); (b) emulating truncation everywhere (keeps the less accurate
  semantics, ie working against .NET 11).
- Accepted consequence: on net10.0 and net48, approximation bits (eg the public `ApproxVector3d`, plane approximations
  of the filters) change **once**, within their documented bounds. `ToVector3d` is already correctly rounded (#1410) and
  does not change. Filters decide only when certain, so exact results and topology are expected to stay the same; this
  must be shown (acceptance below), and the change goes into the release notes.

## Goal

Correctly rounded `BigInteger` -> `double` everywhere in the kernel with unchanged cross-runtime bit identity, reviewed
error bounds, and a .NET 11 CI leg; decide via A/B benchmark whether a `net11.0` library TFM pays off.

## Scope

- PR 1 (Tier L): `math/` (new conversion, eg `ExactConvert.ToDouble(BigInteger)`; `FixedPoint3.cs`
  `FixedArith.ToDouble`), the 11 call sites in `math/Exact*`, `math/FixedPoint3.cs`, `mesh_ops/ExactMeshArrangement.cs`,
  `mesh_ops/ExactMeshBoolean.cs`; `DeterministicApis.txt` and the generated ledger line in
  `docs/design/DETERMINISM_PROOF.md` §5.4; the affected bound comments; tests.
- PR 2 (Tier M, gate files): `.github/workflows/ci.yml`, `.github/workflows/determinism.yml` (gate files: review class 13, coordinator /
  owner), `tools/DeterminismHarness/` (mark raw runtime probes), `docs/QA.md`, `docs/roadmap/platform.md`,
  `docs/OPEN_TOPICS.md`.
- PR 3 (optional): `geometry3Sharp_netstandard.csproj`, `addons/geometry3Sharp.Clipper2/geometry3Sharp.Clipper2.csproj`
  (only if a `net11.0` TFM is approved after the benchmark).

## Non-goals

Never drop `net10.0` (LTS), `netstandard2.0` (Unity/.NET Framework), or `net48` test coverage; never break 1.0.324 API
compatibility (`dotnet pack` validation); never allow JIT FMA contraction in exact code. Tightening error bounds from
2^-52 to 2^-53 is out of scope (a separate Tier L PR with its own benchmark). No change to `mutation.yml` or
`tests/mutation/`.

## Interface

No public API changes. The new conversion is internal. `ApproxVector3d` keeps its signature and documented bound; only
its bits change once on net10.0 / net48. Optional extra TFM `net11.0` in the NuGet pack layout only if benchmarked faster.

## Look before you build

1. Library: `DeterministicApis.txt` (the `op_Explicit ... ~System.Double` entry and its 11 site lines with their bound
   arguments), `math/FixedPoint3.cs` (`FixedArith.ToDouble`, `ToDoubleRounded`), `math/ExactPoint3.cs`
   (`ToDoubleRounded`, `BitLength`, `ApproxVector3d`), `tools/analyzers/G3ExactCodeAnalyzers/DeterminismAnalyzers.cs`,
   `tools/DeterminismHarness/`, `.github/workflows/ci.yml`, `.github/workflows/determinism.yml`, `tools/gate_files.txt`.
2. External docs: [.NET 11 BigInteger floating-point conversions](https://learn.microsoft.com/en-us/dotnet/core/compatibility/core-libraries/11/decimal-biginteger-floating-point-conversions),
   [.NET 11 Math.Round with digits](https://learn.microsoft.com/en-us/dotnet/core/compatibility/core-libraries/11/math-round-digits),
   .NET 11 release notes (JIT/FMA codegen), Stryker.NET / Coverlet compatibility.

## Steps

### PR 1: correctly rounded conversion on every runtime (Tier L, one feature, clean commits)

1. **Conversion.** Bit length (existing `BitLength`, works on netstandard2.0), top 54 bits plus a sticky bit, round to
   nearest even in integer arithmetic, assemble with `Int64BitsToDouble`; exact fast path below 2^53; infinity from the
   midpoint between `double.MaxValue` and 2^1024 on. Do **not** use `(double)ulong` (.NET Framework rounded it
   incorrectly). Reuse the pattern of `FixedArith.ToDouble` / `ToDoubleRounded`.
2. **Tests.** Oracle `ExactPoint3.ToDoubleRounded(v, 1, 0)` (correctly rounded, #1410); ties, sticky bit, carry into the
   next binade, 2^1024 boundary, negatives, the inputs that differed in the probe (incl. `2^54+2^29+3` ->
   `2^54+2^29+4`); a test that the result equals the runtime cast, meaningful on the .NET 11 leg. Hand-applied mutants
   (each with its killing input): tie with `>` vs `>=`, sticky bit dropped, no binade carry, truncation instead of
   rounding.
3. **Call sites.** Replace the 11 sites (`ExactDyadic.Quotient`, `ExactPoint3.ApproxVector3d`, `FixedPoint3.DoubleOf`,
   `ExactMeshArrangement.Direction..ctor`, `InputTriangle.compute_planes`, `ExactMeshBoolean.LocalFrame..ctor`,
   `antipodal_grid`, `far_points`, `front_crossings`, `grid_double`, `input_segment`). Switch `FixedArith.ToDouble`
   to rounding and fix its doc comment and the one of `TrianglePlanes`. Remove the raw-cast entry and its sites from
   `DeterministicApis.txt`, add the new member with `[body:h]`, regenerate the §5.4 ledger line. Search outside the
   kernel scope for `(double)` on `BigInteger` and decide per site (switch, or document as runtime-dependent).
4. **Bounds review.** Nearest is at most 1/2 ulp (relative error at most 2^-53), truncation below 1 ulp (2^-52), so
   bounds charging 2^-52 stay valid. Rewrite every site argument that relies on the **direction** of the error
   (truncation gives |approx| <= |exact|; rounding can exceed it), eg the `ApproxVector3d` argument "under truncation
   X and W are each off by less than 1 ulp".
5. **Evidence.** `DeterminismHarness` on net10.0 before/after: only approximation traces may change, no result trace;
   full test suite on net10.0 and net48; micro-benchmark of the conversion and `BooleanComparison` before/after with
   commands.

### PR 2: .NET 11 in CI (Tier M, gate files)

1. `ci.yml`: a test leg that runs the net10.0 test assemblies on the .NET 11 runtime (roll-forward, as in the probe), and
   a build with SDK 11 so the analyzers are checked.
2. `determinism.yml`: harness on net10.0, net48 and .NET 11; library traces must be bit-identical.
3. Harness: tag raw runtime probes (`probe.bigint-double`, `probe.cast-range`, `probe.round-remainder`,
   `probe.hash-seeded`, and `ledger.biginteger` if it records only raw conversions) as "runtime probe, expected to differ";
   `compare` reports them without failing. All other traces stay strict.
4. Verify Stryker.NET and Coverlet on the runner (the local probe was inconclusive: zero covered lines on .NET 10 too).
   Update `DETERMINISM_PROOF.md` probe table and `docs/QA.md`.

### PR 3 (optional): `net11.0` library TFM

A/B benchmark `BooleanComparison` (T6 subset) and `Quadtree` / `TetMesh` micro-benchmarks on `net10.0` vs `net11.0`
(order-balanced, median of 5); present the delta to the owner. After PR 1 the TFM no longer affects numerical results.

## Acceptance

- PR 1: `ToDouble_SameAsBigIntegerConversion` holds against the new conversion; the new conversion equals the .NET 11
  runtime cast on the tested inputs; `DeterministicApis.txt` no longer lists the raw cast and G3D passes; harness
  before/after on net10.0 differs only in approximation traces; success-path tests check the result (closed, manifold,
  finite); bounds review names the hand-applied mutants and their killing inputs; benchmark before/after with command.
- PR 2: full test suite (`geometry3Sharp.Tests`, `g3cli.Tests`, `geometry3Sharp.Clipper2.Tests`), analyzers (`G3E*`,
  `G3D*`), and `dotnet pack` + smoke tests green on .NET 11; `DeterminismHarness` library traces on .NET 11 are
  **bit-identical** to `net10.0` and `net48` across all stage 0/1/2 cases (zero FMA drift); gate-file review (class 13)
  done before merge.
- PR 3: benchmark before/after table + command.

## Sources and licences

Microsoft .NET 11 compatibility notes (linked above); own code (the rounding follows the standard quotient-plus-sticky
method already used in `ExactPoint3.ToDoubleRounded`).

## Budget and stop rule

PR 1: 1 L session. PR 2: 1 M session. Stop if Stryker.NET or Roslyn analyzers fail to load on the .NET 11 SDK (wait for
an upstream tooling release rather than disabling any analyzer). Stop and report if the harness shows a changed
**result** trace on net10.0 after PR 1.

## Risks and open questions

- New JIT optimizations in .NET 11 (eg aggressive FMA fusion or vectorization) could silently break exact-predicate
  rounding guarantees: `DeterminismHarness` + `ExactArithmeticTests` + `GeneratedPredicatesTests` are mandatory gates.
- `Math.Round(x, digits)` changed in .NET 11. The kernel scope lists only `Math.Round(Double)` (unchanged), but library
  code outside it does call the digits overload: `Round(int nDecimals)` of `Vector2d`, `Vector3d`, `Vector4d` and their
  `float` twins, and `SVGWriter` (`Precision`). The decimal snap grid of `QualityMesh2` / `ConstrainedDelaunayMesh2`
  (`OutputDecimalPlaces`) does not call it but documents its output as bit-identical to `Math.Round(double, int)`, and
  `SnapRounding2TestsDecimalGrid` / `QualityMesh2OptimizationTests` compare against it. In PR 1 (or PR 2 at the
  latest, before the .NET 11 leg goes green): check what the change does to these, then keep the documented
  bit identity (a library-owned rounding, as for the conversion) or restate the contract against one runtime; the
  `MidpointRounding` overloads (`CoreMath`, `Colorb`) need the same check.
- `probe.cast-range`: the cause of the 22 differences is not established; check whether library code relies on
  out-of-range casts (inside the kernel the `cast` entries of `DeterministicApis.txt` forbid it).
- Golden data: tests that pin approximation bits change once in PR 1; list them in the PR.
- Performance of the own conversion vs the runtime cast is unmeasured; it lies on filter and setup paths only.
