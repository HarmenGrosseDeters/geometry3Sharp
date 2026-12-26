# Mesh Edge Bevel (`MeshEdgeBevel`)

Status: **Stage 0 design and independent geometric oracle specification (Tier L, docs only, no library code yet)** — branch `feat/mesh-edge-bevel-design`, anchored on `origin/master` commit `bf7e8d92`.

License and provenance rule: clean-room computational geometry from published papers and standard textbooks only. Zero GPL/LGPL source code (including Blender BMesh, CGAL, or Triangle) may be read, opened, referenced, or ported. Sources will be added to `docs/sources/meshing-and-repair.md` in the Stage 1 code PR.

---

## 1. Problem Statement, Scope & Non-Goals

### 1.1 Problem Statement

Hard-surface CAD meshes and CSG boolean results need exact, watertight edge chamfers (`Segments = 1`) and smooth rolling-ball or superellipse fillets (`Segments >= 2`) along selected sharp edges or boolean operand-transition seams.

Existing repository offsets ([`MeshMiteredOffset`](../../../mesh_ops/MeshMiteredOffset.cs), `MeshOffset`) displace the entire solid surface rather than rounding a selected edge subset. `MeshEdgeBevel` fills this gap as a local, topology-aware bevel operator on manifold `DMesh3` meshes.

### 1.2 Scope & Conflict Isolation

- **New standalone library files:** `mesh_ops/MeshEdgeBevel*.cs` in `namespace g3` (reusing `g3.DMesh3`, `g3.ExactPredicates`, `g3.ExactPoint3`, `g3.ConstrainedDelaunayMesh2`, `g3.QualityMesh2`, `g3.SourceMap`, `g3.MeshBoundaryLoops`, and `gs.MeshRobustRepair`, `gs.MeshRepairMetrics`, `gs.MeshPostRepairCleanup` — the `gs.*` helpers include `internal` members accessible inside `geometry3Sharp`).
- **Additive seam helper:** `mesh_ops/SourceMap.TransitionEdges.cs`, adding `FindTransitionEdges` as a partial file on `public sealed partial class SourceMap`.
- **Zero edits to existing hot files:** no modifications to `ExactMeshBoolean*`, `MeshMiteredOffset*`, `MeshRobustRepair*`, `SourceMap.cs`, or any upstream 1.0.324 type behavior.
- **Zero `libm` calls:** all transcendental evaluations go through `g3.CoreMathPort.CoreMath` (`Sin`, `Cos`, `Tan`, `Acos`, `Atan2`, `Exp`, `Log`, `Ldexp`; note `CoreMath` has no `Pow`), plus IEEE-754 `Math.Sqrt` and pure algebraic forms.
- **Cross-target determinism:** must build and behave bit-identically across `net10.0`, `netstandard2.0`, and `net48` tests (no `double.IsFinite` in net48 test code; serial execution by default; canonical ascending ID ordering everywhere).

### 1.3 Non-Goals (v1)

- Beveling non-manifold edges, meshes containing bowtie vertices (anywhere in the mesh), or boundary edges directly (rejected with `InvalidSelection`).
- Asymmetric two-distance bevels or custom user Bezier profile curves (deferred until a concrete caller exists).
- Global surface offsetting or full Minkowski rounding across disconnected shells (handled by `MeshMiteredOffset` and `ExactMeshMinkowskiSum`).
- Split-wedge UV seams or split-vertex hard-normal duplication (which would break `DMesh3` watertightness; see section 6).
- In-place mutation of the input `DMesh3` (every `Compute()` allocates a fresh output `DMesh3`).

### 1.4 Clean-Room Prior Art & Literature

- **Rossignac & Requicha (1986)** (*Offsetting operations in solid modelling*, CAGD 3(2)): constant-radius blending definitions on polyhedral edges.
- **Rockwood & Owen (1987)** (*Blending surfaces in solid modeling*, Geometric Modeling: Algorithms and New Trends, SIAM): rolling-ball edge blends and corner transition regions.
- **Chiyokura & Kimura (1983)** (*Design of solids with free-form surfaces*, SIGGRAPH 1983) and **Nielson (1979)** (*The side-vertex method for interpolation in triangles*, J. Approx. Theory 25(4)): transfinite triangular blending patches across three-sided corners.
- **Loop & DeRose (1989)** (*A multisided generalization of Bézier surfaces*, ACM TOG 8(3)) and **Zheng & Ball (1997)** (*Control point surfaces over non-four-sided areas*, CAGD 14(9)): symmetric multi-sided corner patch parameterization.
- **Floater (2003)** (*Mean value coordinates*, CAGD 20(1)): smooth barycentric lifting across general planar polygons.
- **Shewchuk (1997, 2002)** (*Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates*, DCG 18(3); *Delaunay Refinement Algorithms for Triangular Mesh Generation*, CGTA 22(1–3)): exact orientation predicates and locked-boundary CDT/quality refinement.
- **Knuth (1969)** (`TwoDiff` exact error-free subtraction) and **Sterbenz (1974)** (exact floating-point subtraction lemma): exact per-axis centering in the working frame.

### 1.5 Existing Repository Building Blocks

| Building Block | Namespace & File | Reuse Role |
|---|---|---|
| `SourceMap` | `g3`, `mesh_ops/SourceMap.cs` | Partial class extended with `FindTransitionEdges` |
| `MeshRobustRepair` | `gs`, `mesh_ops/MeshRobustRepair.cs` | Public `NotCleanReason`; `internal` `HasDegenerateTriangles` |
| `MeshRepairMetrics` | `gs`, `mesh_ops/MeshRepairMetrics.cs` | `HasSelfIntersections` and `InconsistentlyOrientedEdges` |
| `MeshPostRepairCleanup` | `gs`, `mesh_ops/MeshPostRepairCleanup.cs` | `internal` `OrientationFlips` for mixed open+closed meshes |
| `MeshBoundaryLoops` | `g3`, `mesh_selection/MeshBoundaryLoops.cs` | Open-mesh loop count and span/orientation diagnostic flags |
| `ConstrainedDelaunayMesh2` | `g3`, `comp_geom/ConstrainedDelaunayMesh2.cs` | Locked-boundary fill for flat/small valence `n >= 4` patches |
| `QualityMesh2` | `g3`, `comp_geom/QualityMesh2.cs` | Locked-boundary refined fill for smooth valence `n >= 4` patches |
| `ExactPredicates` | `g3`, `math/ExactPredicates.cs` | `Orient2d` and `Orient3d` for convexity, winding, and simplicity |
| `ExactPoint3` | `g3`, `math/ExactPoint3.cs` | `ScaleB` power-of-two scaling for frame normalization and unscaling |
| `CoreMath` | `g3.CoreMathPort`, `math/CoreMath/` | Internal portable `Sin`, `Cos`, `Atan2`, `Exp`, `Log`, `Ldexp` |

---

## 2. Public API & Honest Status Contract

### 2.1 Enumerations

```csharp
namespace g3
{
    public enum BevelProfile : byte
    {
        Flat = 0,          // Straight chamfer (forces 1 effective segment)
        CircularArc = 1,   // Exact constant-radius rolling-ball arc
        SuperEllipse = 2   // Affine tangent superellipse parameterized by exponent p
    }

    public enum BevelWidthMode : byte
    {
        FaceSlideWidth = 0,   // Constant setback distance d = w along each incident face
        RollingBallRadius = 1 // Radius r = w; setback d = r * cot(psi / 2)
    }

    public enum BevelFaceGroup : int
    {
        Original = 0,
        BevelStrip = 1,
        CornerPatch = 2
    }

    public enum TransitionEdgeMode : byte
    {
        AnyOperandSetChange = 0, // O(t0) != O(t1), including coplanar-overlap boundaries
        StrictOperandChange = 1  // O(t0) != O(t1) and O(t0) intersect O(t1) == empty
    }

    public enum MeshEdgeBevelStatus : byte
    {
        Success = 0,
        SuccessClamped = 1,
        RefusedGeometryTooThin = 2,
        InvalidSelection = 3,
        NotClean = 4,
        Cancelled = 5
    }
}
```

### 2.2 Options, Entry Point & Result Types

```csharp
namespace g3
{
    public sealed class MeshEdgeBevelOptions
    {
        public double Width = 0.0;                 // required > 0 unless EdgeWidths covers all edges
        public IReadOnlyDictionary<int, double> EdgeWidths = null; // optional per-edge override
        public BevelWidthMode WidthMode = BevelWidthMode.FaceSlideWidth;
        public BevelProfile Profile = BevelProfile.Flat;
        public int Segments = 1;                   // >= 1; Flat forces 1
        public double SuperEllipseExponent = 2.0;  // finite, in [0.5, 16.0]
        public bool ClampOverlap = true;
        public double ClampSafetyFactor = 0.95;    // finite, strictly in (0, 1)
        public double MinEffectiveWidthRatio = 1e-4; // finite, strictly in (0, 1)
        public double MiterLimit = 4.0;            // finite, >= 1.0; caps valence-2 spikes
        public bool PreserveOriginalGroups = false;
        public bool InterpolateUVs = true;
        public bool InterpolateColors = true;
        public bool ComputeVertexNormals = true;
        public int MaxClampIterations = 32;        // >= 1
        public int MaxGlobalBackoffSteps = 8;      // >= 0
        public long MaxWorkUnits = 2_000_000;      // >= 1
        public bool UseParallel = false;           // reserved; serial commit guarantees parity
    }

    public sealed class MeshEdgeBevelResult
    {
        public MeshEdgeBevelStatus Status { get; }
        public DMesh3 Mesh { get; }                // null on every non-Success/SuccessClamped status
        public int[] SelectedEdgeIds { get; }      // canonical ascending input edge IDs
        public double[] EffectiveWidths { get; }   // parallel to SelectedEdgeIds (world units)
        public int ClampedEdgeCount { get; }
        public double MinEffectiveWidth { get; }
        public double MaxEffectiveWidth { get; }
        public int OriginalGroupId { get; }        // 0, or -1 when PreserveOriginalGroups = true
        public int BevelStripGroupId { get; }      // 1, or maxG + 1
        public int CornerPatchGroupId { get; }     // 2, or maxG + 2
        public int CornerCount { get; }
        public int FallbackPatchCount { get; }     // valence n >= 4 CDT/QualityMesh2 fills
        public long GlobalWorkCount { get; }
        public string Reason { get; }              // human-readable refusal/failure detail
        public string NotCleanReason { get; }      // "" on Success/SuccessClamped (closed & open)
        public IReadOnlyList<string> Diagnostics { get; }
    }

    public sealed class MeshEdgeBevel
    {
        public MeshEdgeBevelResult Compute(
            DMesh3 mesh,
            IReadOnlyList<int> selectedEdges,
            MeshEdgeBevelOptions options,
            CancellationToken cancellationToken = default(CancellationToken));

        public static int[] FindSharpEdges(
            DMesh3 mesh,
            double minDihedralDeviationDeg,
            bool skipBoundaryEdges = true);
    }
}
```

### 2.3 Validation, Selection Helpers & `SourceMap.FindTransitionEdges`

- **Input validation (returns `InvalidSelection`):** reject `mesh == null`, `mesh.TriangleCount == 0`, `selectedEdges == null`, `selectedEdges.Count == 0`, `options == null`, any bowtie vertex anywhere in `mesh` (`IsBowtieVertex`), and any non-finite triangle vertex.
- **Option validation (returns `InvalidSelection`):** reject `Segments < 1`, non-finite or out-of-range `SuperEllipseExponent` (`[0.5, 16.0]`), `ClampSafetyFactor` (`(0, 1)`), `MinEffectiveWidthRatio` (`(0, 1)`), `MiterLimit` (`>= 1.0`), `MaxClampIterations < 1`, `MaxGlobalBackoffSteps < 0`, `MaxWorkUnits < 1`, unknown/non-selected `EdgeWidths` keys, non-positive/non-finite `EdgeWidths` values, or `Width <= 0` / non-finite when `EdgeWidths` omits any selected edge.
- **Explicit edge IDs:** sorted and deduplicated in ascending order. Every edge must exist in `mesh`, be non-boundary (manifold with 2 incident triangles), have non-zero length, and have non-coplanar incident triangles (`ExactPredicates.Orient3d != 0`).
- **Mixed sharp + coplanar rejection:** `Compute()` rejects **any** coplanar edge (`Orient3d == 0`) or razor-fold `180°` edge (`||n_L + n_R|| == 0`) in `selectedEdges` with `InvalidSelection`, naming the offending edge ID. Callers pass `minDihedralDeviationDeg > 0` to `FindSharpEdges` or `FindTransitionEdges` to exclude flat edges beforehand.
- **`FindSharpEdges(mesh, minDihedralDeviationDeg, skipBoundaryEdges)`:** throws `ArgumentNullException` if `mesh == null`, and `ArgumentOutOfRangeException` if `minDihedralDeviationDeg` is `NaN`, `< 0`, or `> 180`. Inspects manifold interior edges (and skips boundary edges when `skipBoundaryEdges` is true; otherwise throws `InvalidOperationException` on boundary edges) in ascending `eid` order inside a per-edge power-of-two normalized frame. Computes bend angle `alpha = 2 * CoreMath.Atan2(||n_L - n_R||, ||n_L + n_R||)` and keeps edges where `alpha >= minRad`.
- **`public int[] FindTransitionEdges(DMesh3 mesh, TransitionEdgeMode mode = TransitionEdgeMode.AnyOperandSetChange, double minDihedralDeviationDeg = 0.0)`:**
  - Validates `mesh != null` and `mesh.MaxTriangleID <= MaxTriangleID` (else throws `ArgumentException`), and `minDihedralDeviationDeg` finite in `[0, 180]` (else throws `ArgumentOutOfRangeException`).
  - For each triangle `tid`, forms the canonical sorted unique set `O(tid)` of valid `Source(tid, i).MeshIndex` values (`SourceKind.On` and `SourceKind.Carried`; empty for `SourceKind.New` or `SourceKind.Unknown`).
  - **Coplanar-fan cleanup boundary rule:** after `ExactPlanarSimplify`, merged coplanar triangles cover multiple input triangles (`SourceCount(tid) >= 1`), sometimes spanning mixed operands (e.g., `O(t0) = {0}` adjacent to `O(t1) = {0, 1}`). Comparing full `O(tid)` (never only `Primary(tid)`) handles this accurately.
  - Under `TransitionEdgeMode.AnyOperandSetChange`, an interior manifold edge `(t0, t1)` matches when both `O(t0)` and `O(t1)` are non-empty and `O(t0) != O(t1)`. Under `TransitionEdgeMode.StrictOperandChange`, it additionally requires `O(t0) ∩ O(t1) == ∅`.
  - When `minDihedralDeviationDeg > 0`, applies the cancellation-free `Atan2` dihedral filter so flat coplanar-overlap boundaries are excluded before passing to `MeshEdgeBevel`.
  - `SourceKind.Unknown` and `SourceKind.New` edges are skipped deterministically. Output IDs are returned in ascending `eid` order.
  - **`SourceKind.Carried` single-source caveat:** after `SafeRounding`, `ExactMeshBoolean.Sources.cs` (`best_source`) replaces any triangle moved beyond rounding slack with a **single** nearest `TriangleProvenance`, collapsing mixed `{0, 1}` coplanar provenance to one operand. That can shift or suppress a `{0}`-vs-`{0, 1}` transition edge on repaired near-tangent outputs; `ExactMeshBoolean*` is left untouched.

### 2.4 Honest Status Contract

| Status | Preconditions / Trigger | `Mesh` | Contract |
|---|---|---|---|
| `Success` | Clean verified output; zero edges clamped (`ClampedEdgeCount == 0`) | Non-null | `NotCleanReason == ""` (closed gate or 6-clause open gate) |
| `SuccessClamped` | Clean verified output; `>= 1` edge clamped with `ClampOverlap == true` | Non-null | Same cleanliness gate; `EffectiveWidths` records reduced widths |
| `RefusedGeometryTooThin` | Width hits floor, violates constraint with `ClampOverlap == false`, or corner/rail fails | `null` | `Reason` names bottleneck edge ID and constraint; zero silent overlap |
| `InvalidSelection` | Null/empty mesh or options, bowtie input, bad ranges, missing/boundary/coplanar edge ID | `null` | Rejected cleanly before geometry construction |
| `NotClean` | Failed cleanliness gate, `AppendTriangle < 0`, valence limit, `maxG` overflow, or work cap | `null` | Never emits broken, flipped, or self-intersecting geometry |
| `Cancelled` | `CancellationToken` observed before or during computation | `null` | Instance remains clean and reusable for subsequent `Compute()` calls |

---

## 3. Exact Geometry & Offset-Rail Mathematics

### 3.1 Local Power-of-Two Normalized Working Frame

Following the centering convention in `MeshMiteredOffset` (`mesh_ops/MeshMiteredOffset.cs`):

1. **Referenced-vertex bounds only:** iterate triangles (`t.a, t.b, t.c`), verify finiteness (`!NaN && !Infinity`), skip coincident-vertex triangles before expanding the bounding box so unused far vertices cannot distort bounds.
2. **Overflow-safe extent (`±1e308` guard):** scale per-axis endpoints by `-eMax` (where `eMax = max(pow2_exp(|min[c]|), pow2_exp(|max[c]|))`) before subtracting so `max - min` never overflows. Check the **unscaled** extent exponent `unscaledExp = eMax + pow2_exp(scaledSpan)` against `[-900, 900]`, rejecting non-finite spans or extents outside `[2^-900, 2^900]` with `InvalidSelection`.
3. **Per-axis exact origin shift (UTM `1e8` guard):** for axis `c`, compute `mid = 0.5 * min[c] + 0.5 * max[c]`. Shift by `mid` iff `|mid| >= 2^-1020` (`MinNormalShift`, matching `ExactOriginAxis` so subnormal shifts are skipped) AND `fl(v[c] - mid) == v[c] - mid` is IEEE-754 exact (zero rounding error via Knuth's `TwoDiff`) for every referenced vertex; else shift by `0`. Always centers UTM coordinates (`632117.25, 5712043.5, 113.75`) so `|workVerts| < 4` with zero drift.
4. **Power-of-two scaling (`2^-540` and `2^540` guards):** set `scaleExp = unscaledExp` and transform `vWork = ExactPoint3.ScaleB(v - origin, -scaleExp)` and `wWork = ExactPoint3.ScaleB(w, -scaleExp)`. Unscaling uses `ExactPoint3.ScaleB(vWork, +scaleExp) + origin`.
   - Squaring coordinates at `2^-540` underflows to `2^-1080` (zero); squaring at `2^540` overflows to `2^1080` (`+Inf`). Normalization places `extent` in `[1, 2)`.
   - Under uniform `2^k` scaling (`Similarity.Pow2Small`, `Pow2Large`), `scaleExp` shifts by `+k`, keeping every normalized coordinate, angle, clamping factor, and output topology **bit-for-bit identical**.
5. **Unconditional world-resolution floor:** whenever `maxCoord > 0 && IsFinite(maxCoord)` (**regardless of whether `origin == 0`**), reject any requested width below `w_minWorld = 1024 * ulp(maxCoord)` (`ExactPoint3.ScaleB(1.0, pow2_exp(maxCoord) - 42)`), preventing silent collapse to zero on unscaling (including UTM coordinates where `origin != 0`).
6. **Per-vector scaled normalization:** every cross product and normal normalization scales its input vectors by `-pow2_exp(maxAbsComp)` first so tiny sliver edges at mixed exponents never underflow before `Normalize`.

### 3.2 Dihedral Sign & Cancellation-Free Setback Formula

Let interior manifold edge `e = (a, b)` have unit direction `e_hat = normalize(b - a)` and CCW outward incident triangles `T_L = (a, b, c_L)` and `T_R = (b, a, c_R)` with unit outward normals `n_L` and `n_R`.

- **Exact convexity sign:** `s_e = -ExactPredicates.Orient3d(a, b, c_L, c_R)`:
  - `s_e = +1`: **convex** outer edge (`c_R` lies behind `T_L`'s outward plane).
  - `s_e = -1`: **concave** (reflex) inner corner (`c_R` lies in front of `T_L`'s outward plane).
  - `s_e = 0`: **coplanar** flat edge (rejected with `InvalidSelection`).
- **In-plane inward face tangents** (pointing from `e` into `T_L` and `T_R`): `t_L = n_L × e_hat`, `t_R = e_hat × n_R`.
- **Dihedral angles:** let `psi ∈ (0, pi)` be the angle between the two face half-planes on the side of the rolling ball, and `alpha = pi - psi ∈ (0, pi)` be the angle between outward normals `n_L` and `n_R`.
- **Cancellation-free algebraic half-angle ratio** (zero `libm`):
  $$k_e = \cot(\psi / 2) = \tan(\alpha / 2) = \frac{\|n_L - n_R\|}{\|n_L + n_R\|}$$
  - **Explicit division-by-zero & finiteness guards:** reject `||n_L - n_R|| == 0` (coplanar) and `||n_L + n_R|| == 0` (exact `180°` razor fold) with `InvalidSelection`. Reject `||n_L + n_R|| < 1e-12` or non-finite/overflowed `k_e`, `d_e`, or `r_e` with `RefusedGeometryTooThin`.
- **Setback distance `d_e` from width `w_e`:**
  - `BevelWidthMode.FaceSlideWidth`: `d_e = w_e`; rolling radius `r_e = d_e / k_e` (guarded for `k_e > 0` and finite `r_e`).
  - `BevelWidthMode.RollingBallRadius`: `r_e = w_e`; setback `d_e = r_e * k_e` (guarded finite).
- **Offset rail points** along edge `e` at any point `p_e` on `e`:
  $$P_L(p_e) = p_e + d_e\, t_L, \qquad P_R(p_e) = p_e + d_e\, t_R$$
- **Exact angle between normals:** `alpha = 2 * CoreMath.Atan2(||n_L - n_R||, ||n_L + n_R||)`.

### 3.3 Profile Discretization & Normal Interpolation

Let `S = (Profile == Flat) ? 1 : Segments` (`S >= 1`). For `t_k = k / S` (`k = 0..S`), strip endpoint rails at `p_e` are `P_L = P_0` and `P_R = P_S`:

1. **`Flat` (`S = 1`):** `P_0 = P_L`, `P_1 = P_R`. Single flat chamfer quad split into two triangles. Strip normal is `normalize((P_R - P_L) × e_hat)`.
2. **`CircularArc` (`S >= 2`):** exact rolling-ball arc of radius `r_e` centered at:
   $$C = p_e + d_e\, t_L - s_e\, r_e\, n_L = p_e + d_e\, t_R - s_e\, r_e\, n_R$$
   - Short-circuit `k == 0 -> (P_L, n_L)` and `k == S -> (P_R, n_R)`. For `0 < k < S`, use exact **non-cancellative** frame `u_0 = s_e n_L`, `w_0 = -t_L` (zero cancellation for all `alpha ∈ (0, pi)`) and `theta_k = t_k * alpha`:
     $$P_k = C + r_e \bigl(\operatorname{CoreMath.Cos}(\theta_k)\, u_0 + \operatorname{CoreMath.Sin}(\theta_k)\, w_0\bigr)$$
   - Exact smooth normal: `N_k = s_e * (CoreMath.Cos(theta_k) * u_0 + CoreMath.Sin(theta_k) * w_0)`. Identical for convex (`s_e = +1`) and concave (`s_e = -1`).
3. **`SuperEllipse` (`S >= 2`, exponent `p ∈ [0.5, 16.0]`):** let `C_se = p_e + d_e (t_L + t_R)`, `u_a = -d_e t_R`, `u_b = -d_e t_L`, and `m = 2 / p`.
   - **Mandatory endpoint short-circuit BEFORE trig/exp/log:** if `k == 0`, return `(P_L, n_L)`; if `k == S`, return `(P_R, n_R)`. This avoids `cos(pi/2) ≈ 6.12e-17` raised to `m = 2/16 = 1/8` creating a `~0.94%` gap at `k = S`.
   - For `0 < k < S`, set `theta_k = t_k * (pi / 2)`, `c_k = CoreMath.Cos(theta_k)`, `s_k = CoreMath.Sin(theta_k)`:
     $$P_k = C_{\text{se}} + c_k^m\, u_a + s_k^m\, u_b$$
     Evaluate `x^m` using exact shortcuts for `p == 2` (`x`), `p == 1` (`x * x`), and otherwise `CoreMath.Exp(m * CoreMath.Log(x))` (zero `Math.Pow`).
   - **Outward analytic normal (no `s_e` flip):** compute `dP/dθ = -m * c_k^(m-1) * s_k * u_a + m * s_k^(m-1) * c_k * u_b` (with `c_k > 0, s_k > 0` guaranteed for `0 < k < S`), and set `N_k = normalize((dP/dθ) × e_hat)`. This vector is already outward-oriented for both convex and concave edges. Fall back to linear endpoint normal blend if `||dP/dθ||` underflows.
   - Note: for `p > 1`, the curve is $G^1$ tangent to `T_L` and `T_R`; for `p = 1`, it reduces to `Flat`; for `p ∈ [0.5, 1)`, it curves inward (cove). On non-90° edges at `p = 2`, `SuperEllipse` yields an inscribed ellipse whereas `CircularArc` yields the true rolling-ball circle.
4. **Strip winding (unified convex and concave):** for `k = 0..S-1`, emit `(P_k(a'), P_{k+1}(a'), P_{k+1}(b'))` and `(P_k(a'), P_{k+1}(b'), P_k(b'))`, where `a', b'` are the trimmed strip endpoints (`a' = a + t_a * e_hat`, `b' = b - t_b * e_hat`). Verify every triangle matches the outward strip normal via `ExactPredicates.Orient3d`.

### 3.4 Planar Faces vs. Smoothly Curved Adjacent Meshes

- **Planar faces:** triangles in a face sector around `v` are classified coplanar when `||n_1 - n_2|| < 1e-12` (never `1 - dot`). The offset rail lies in the shared plane and splits incident edges at their exact offset-plane intersections.
- **Curved adjacent meshes** (e.g., cylinder side meeting a flat cap): walk the incident sector triangles sequentially around `v`, starting from the face incident to `e`. Clip the rail ray against each triangle's opposite edge; when exiting into the next triangle, update the local plane and remaining in-plane distance. If the walk leaves the sector or crosses a crease without converging inside a triangle, clamp `d_e` downward (section 5) or refuse with `RefusedGeometryTooThin`. Verify `ExactPredicates.Orient3d` on every modified original triangle.

### 3.5 Open-Mesh Boundary Edge Termination

- Beveling stops at any boundary vertex `v` touched by two open boundary edges `b_L, b_R`.
- Rail endpoints `P_L(v)` and `P_R(v)` lie at `p_v + lambda * (p_other - p_v)` where `lambda = d_e / ((p_other - p_v) · t_L)` (analogously `t_R`).
- Reject with `RefusedGeometryTooThin` if `e'_hat · t_L <= 0` or `|sin(gamma)| < 1e-6` (`gamma` between `e` and `b_L`/`b_R`); enforce `0 < lambda < alpha` via section 5.
- No end cap is created on the open rim; the strip's open end edges join the existing boundary loop, preserving exact loop count and zero T-junctions.

---

## 4. Corner Topology Classification & Patch Construction

At every vertex `v` incident to `n >= 1` selected bevel edges `e_0, ..., e_{n-1}`, sort the full incident star CCW around the outward vertex normal (tie-break ascending `eid`). Selected edges partition the star into `n` face sectors `S_0, ..., S_{n-1}`.

### 4.1 Valence 1 (Bevel Chain Endpoint)

- **Primary construction — flush-end trimming (`t_v = 0`):** used whenever all unselected faces at `v` lie in a single plane (`||n_i - n_j|| < 1e-12`) containing `P_0(v)..P_S(v)` strictly inside the face boundary fan (exact on cube/prism single-edge bevels and straight slots).
  - Vertex `v` is removed; `P_0(v)` slides along the end-face edge on `T_L`, `P_S(v)` along the end-face edge on `T_R`, and `P_1(v)..P_{S-1}(v)` lie in the end-face plane.
  - Re-triangulate the clipped end face across the open arc `P_S(v) -> ... -> P_0(v)` (exact opposite half-edge direction to the strip's `P_0(v) -> P_S(v)`!), eliminating any coplanar double wall and keeping `t_v = 0` so section 7.2's single-edge volume oracles hold identically.
- **Non-planar fallback — tapered pinch cap (`t_v > 0`):** when unselected faces at `v` are non-coplanar or `P_k(v)` falls outside the end face, keep `v` fixed and pull the strip back by `t_v = d_e` along `e` to `v'` (`t_v` is enforced by section 5.1 item 2: `t_a + t_b <= alpha * L_e`).
  - At edge start `a` (`e = (a, b)`): emit outward cap fan `(a, P_{k+1}(a'), P_k(a'))` for `k = 0..S-1`.
  - At edge end `b`: emit outward cap fan `(b, P_k(b'), P_{k+1}(b'))` for `k = 0..S-1`.
  - Verify twin edge opposition against the strip and incident split faces, plus `ExactPredicates.Orient3d` on every cap triangle. Euler `Δχ = 0` holds in both constructions.
- **Open-mesh boundary vertex:** handled by section 3.5 (no end cap).

### 4.2 Valence 2 (Smooth or Creased Chain Bend)

- Two selected edges `e_0, e_1` separate sectors `S_L` and `S_R`.
- **Coplanar sector:** compute the 2D miter intersection `M_L` of the two offset rail lines via an exact `2x2` solve.
  - Near-parallel rails (`|sin(beta)| < 1e-9`): use midpoint of the two offset endpoints. For unequal widths `d_0 != d_1` on collinear edges, route to the bridge fan below instead of tilting a shared seam.
  - **`MiterLimit` perpendicular bisector cut:** when `||M_L - v|| > L_miter` (`L_miter = MiterLimit * max(d_0, d_1)`), place a cut line orthogonal to the outward sector bisector `b_hat = normalize(e_{0,out} + e_{1,out})` at distance `L_miter` from `v`, intersecting the two offset rail lines at `C_0, C_1` to emit a bevel-cut cap edge `[C_0, C_1]`. Verify `[C_0, C_1]` stays inside the sector without crossing unselected edges; otherwise clamp or refuse with `RefusedGeometryTooThin`.
- **Non-coplanar multi-face sector:** intersect the two offset planes along each unselected crease edge `f_1..f_m` inside `S_i`, yielding intermediate vertices `X_0, X_1, ...`. Retain every `[X_j, X_{j+1}]` segment as an explicit boundary edge in `Gamma` and route any corner with `> 3` rail-boundary vertices to section 4.4 (never drop intermediate crease intersections).
- **Profile join & consistent `pullback`:**
  - Matching width (`d_0 == d_1`), dihedral sign, and identical profile curve: weld profile ring `e_0` to `e_1` at miter vertices `M_k` (`k = 0..S`), computed by intersecting the two offset-profile lines `(P_{e_0,k} + λ e_{0,hat}) ∩ (P_{e_1,k} + μ e_{1,hat})` (or cut line if exceeding `MiterLimit`).
  - Mismatched widths, angles, profiles, or signs: emit an `S`-segment quad bridge fan between `P_{e_0,k}` and `P_{e_1,k}` (split into `Orient3d`-verified triangles).
  - Define endpoint pullback consistently for section 5.1 item 2 as `t_u = max_{k=0..S} ((M_k - v) · e_hat_out)` (or `max_k ((P_{e,k} - v) · e_hat_out)` for bridged/capped joins).

### 4.3 Valence 3 (Convex, Concave, and Saddle Corners)

Three selected edges `e_0, e_1, e_2` yield sectors `S_0, S_1, S_2`, rail corners `Q_0, Q_1, Q_2` (if any sector is split by unselected creases yielding `> 3` boundary points, route directly to section 4.4), and three profile boundary arcs `A_0, A_1, A_2` forming a closed `3S`-edge triangular boundary.

- **`S = 1` (flat chamfer):** emit `(Q_0, Q_1, Q_2)` oriented outward (`ExactPredicates.Orient3d`).
- **Uniform sign `(+1,+1,+1)` or `(-1,-1,-1)` (`S >= 2`):**
  - Build a symmetric barycentric grid of `(S + 1)(S + 2) / 2` vertices and `S^2` triangles reusing the exact `3S` boundary vertex IDs (zero T-junctions).
  - **Rolling-sphere elevation guard:** eligible **only** when `Profile == BevelProfile.CircularArc` (or `Profile == BevelProfile.SuperEllipse && SuperEllipseExponent == 2.0` on an orthogonal equal-radius corner) AND the three edge ball centerlines meet at a common `O` within `1e-9 * max(r_0, r_1, r_2)` with matching radii. For each interior grid point `p_bary`, verify `||p_bary - O|| > 1e-12 * r` and that `O + r * normalize(p_bary - O)` lies on the same side of plane `(Q_0, Q_1, Q_2)` as the outward corner orientation; else fall back to transfinite blend or refuse.
  - Otherwise, apply symmetric Nielson side-vertex / rational transfinite interpolation matching the 3 arcs and boundary tangent ribbons.
- **Saddle corners `(+1,+1,-1)` or `(+1,-1,-1)` (`S >= 2`):** build the symmetric triangular grid via transfinite side-vertex blending across the three arcs and outward strip normals.
- **Mandatory check on ALL valence-3 patches:** verify positive area, finite coordinates, zero foldover, and outward `ExactPredicates.Orient3d` on **every** triangle (uniform-sign equal-radius, unequal-radius, and saddle alike). Any failure routes to section 4.4, triggers clamping backoff, or refuses with `RefusedGeometryTooThin`.

### 4.4 Valence `n >= 4` (Arbitrary Multi-Edge Junction)

`n` selected edges (plus any intermediate crease vertices `X_j` from section 4.2) form one closed boundary loop `Gamma` of `N_b` distinct vertex IDs.

1. **Canonical tangent frame `(O_p, t_u, t_v, n_p)`:** compute `O_p = mean(Gamma)`. Accumulate area-weighted incident outward face normals using **one shared power-of-two exponent** `-pow2_exp(maxAreaComp)` across the vertex star (preserving relative face area weights) and normalize to `n_p`. If `n_p == 0`, try incident sector normals in canonical CCW star order (refuse if all are zero). Build right-handed `(t_u, t_v, n_p)` from the largest-magnitude cross product of `n_p` with `X, Y, Z` (`X, Y, Z` tie-break), setting `t_v = n_p × t_u`.
2. **2D projection & exact simplicity certificate:** project `Gamma` to `P_2D` in `(t_u, t_v)`. Using `ExactPredicates.Orient2d`, verify:
   - zero duplicate vertices and zero zero-length edges;
   - zero adjacent `180°` foldbacks (`Orient2d == 0` with opposing dot product);
   - zero crossing or closed-segment touching/overlap between any non-adjacent edges;
   - strictly positive CCW signed area.
   - If `P_2D` fails, test up to 8 alternate planes drawn from incident sector normals in canonical CCW star order (tie-break ascending `eid`). Charge every rejected plane to `GlobalWorkCount`. If none succeeds, return `RefusedGeometryTooThin`.
3. **Locked-boundary 2D fill:** build `ConstrainedMesh2Input` with `P_2D` as a single outer `Mesh2Ring { Locked = true }`.
   - `S = 1` (flat junction): `ConstrainedDelaunayMesh2.Compute(input)`.
   - `S >= 2`: `QualityMesh2.Compute(input)` with `MinAngle = 20`, `MaxArea` = squared median boundary edge length (bounded by `SteinerLimit` and remaining `MaxWorkUnits`).
   - Verify `Triangulation2Status.Success`, `!result.Mesh.SteinerLimitReached`, **injective `result.Mesh.InputToVertex` on `0..N_b-1`** (catches `2^-41` auto-tolerance merges!), and exact 1:1 preservation of all `N_b` locked boundary vertices with zero splits.
4. **3D elevation:**
   - **Sphere guard:** project interior Steiner vertices radially onto `(O, r)` **only** when `Profile == BevelProfile.CircularArc` (or orthogonal equal-radius `SuperEllipse` with `p == 2`), all edges share one sign, `max | ||p_i - O|| - r | <= 1e-6 * r`, and `||p_i - O|| > 1e-12 * r`.
   - **Otherwise:** lift via Floater (2003) mean-value coordinates from `Gamma`. Guard `||v_j - p|| == 0` (exact boundary vertex) and `1 + cos(alpha_j) == 0` (collinear on boundary segment -> linear edge interpolation). Note: MVC weights on non-convex polygons can be negative and overshoot the convex hull, so step 5 verification is mandatory.
5. **Triangle verification:** check every emitted triangle for finiteness, non-degenerate area, consistent CCW winding, and outward `ExactPredicates.Orient3d` relative to the local blend normal. Failure triggers width clamping backoff (when `ClampOverlap = true`) or `RefusedGeometryTooThin`.

---

## 5. Global Collision-Free Radius Clamping (`ClampOverlap = true`)

### 5.1 Exact Linear Inequality Constraints

Each selected edge `e` carries setback `d_e = c_e * w_e` (`c_e = 1` for `FaceSlideWidth`, `c_e = k_e` for `RollingBallRadius`). Let `alpha = ClampSafetyFactor` (default `0.95`). Build all constraints in canonical sorted order `(ConstraintKind, EntityA, EntityB)`:

1. **Shared unselected-edge budget (interior and open boundary edges):** for every unselected edge `e' = (u, v)` of length `L_{e'}` with unit direction `e'_hat` (`u -> v`), inspect every selected edge `e_i` sharing a face `F` with `e'` at `u` (interior angle `γ_i`).
   - If `e'_hat · t_i <= 0`, its slide contribution is `0`. Else guard `|sin(γ_i)| < 1e-6` (`RefusedGeometryTooThin`) and set `s_{u,i} = (c_{e_i} / sin(γ_i)) * w_{e_i}`. Compute `s_{v,j}` analogously at `v`, and emit one linear inequality per active `(i, j)` pair (or single-endpoint bound when only one side is active):
   $$s_{u,i} + s_{v,j} \le \alpha\, L_{e'}$$
2. **Selected-edge strip-length budget:** for every selected edge `e = (u, v)` of length `L_e`, express the endpoint pullback `t_u = max_k pullback_{e,k}` (with `t_u = 0` for flush-end valence-1, `t_u = d_e` for pinch-cap valence-1, and section 4.2/4.3 corner pullbacks for valence `>= 2`) as linear bounds `sum_j p_{u,j} w_{e_j}`, and enforce:
   $$t_u + t_v \le \alpha\, L_e$$
3. **Unified triangle face-inset bound:** for every original triangle `T` with edge lengths `l_1, l_2, l_3` and in-plane setbacks `d_1, d_2, d_3` (`d_i = c_i w_i` on beveled edges, `d_i = 0` on unselected edges), enforce the exact linear non-collapse bound:
   $$l_1 d_1 + l_2 d_2 + l_3 d_3 \le \alpha \cdot 2 \operatorname{Area}(T)$$
   (Reduces to `d_1 <= alpha * h_1` for one beveled edge, and bounds 2- and 3-beveled triangles tightly against the incircle/strip-area collapse limit.)
4. **Corner-loop cyclic ordering:** within each valence `n >= 2` sector `S_i` bounded by CCW rays `r_a, r_b` (angle `< pi`), enforce linear half-plane constraints `((M - v) × r_b) · n_S >= 0` and `(r_a × (M - v)) · n_S >= 0` keeping every miter vertex `M` inside its sector wedge, plus strict cyclic ordering `((Q_i - v) × (Q_{i+1} - v)) · n_S > 0`. Persistent ordering inversion refuses with `RefusedGeometryTooThin`.

### 5.2 Deterministic Iterative Min-Ratio Solver

1. Initialize `w_e` from `options.EdgeWidths[e]` if present, else `options.Width`.
2. **Check `ClampOverlap == false`:** evaluate all constraints once; if any fails (`lhs > rhs`), return `RefusedGeometryTooThin` naming the first violated constraint and edge ID.
3. **Iterate up to `MaxClampIterations` (default `32`):**
   - Scan all constraints in canonical order (zero hash iteration).
   - For each violated constraint `sum_i a_i w_i > rhs` (`lhs > 0`): compute `ratio = rhs / lhs` and apply **proportional scaling** `w_i = min(w_i, w_i * ratio)` to all participating edges. (Note: on mixed `EdgeWidths`, proportional scaling preserves width ratios while reducing even the smaller edge; water-filling is deferred to a future version.)
   - Record every reduced edge for `ClampedEdgeCount` and `Status = SuccessClamped`. Stop early once a full pass has zero violations.
   - If floating-point rounding leaves a residual violation after `MaxClampIterations`, apply global `0.5x` backoff steps up to `MaxGlobalBackoffSteps`.
4. **Refusal floor:** if ANY selected edge ends with `w_e < w_floor`, return `RefusedGeometryTooThin` naming the edge and limiting constraint:
   $$w_{\text{floor},e} = \max\bigl(\text{MinEffectiveWidthRatio} \cdot w_{\text{req},e},\; w_{\text{minWorld}},\; w_{\text{areaFloor},e}\bigr)$$
   where `w_minWorld = 1024 * ulp(maxCoord)` unconditionally for `maxCoord > 0 && IsFinite(maxCoord)`, and `w_areaFloor,e = (2 * S * 1e-12 * diag^2) / (c_e * L_e)` (ensuring every strip triangle stays above `NotCleanReason`'s `1e-12 * diag^2` area floor).
5. **Global non-adjacent collision backoff:** non-adjacent collisions (e.g., an opposing unconnected wall) are caught by section 6.3's self-intersection gate. With `ClampOverlap = true`, halve all widths up to `MaxGlobalBackoffSteps = 8` (at most `9` rebuilds total, minimum factor `0.5^8 = 1/256`) until clean or below `w_floor`, then return `RefusedGeometryTooThin`. Charge every retry to `GlobalWorkCount`.

---

## 6. Attribute Preservation & Verification Gate

### 6.1 `FaceGroup` Tags

- Call `output.EnableTriangleGroups()` unconditionally on every returned `DMesh3`.
- When `PreserveOriginalGroups == false`: write `0` (`Original`), `1` (`BevelStrip`), `2` (`CornerPatch`).
- When `PreserveOriginalGroups == true`: copy original triangle groups onto `Original` triangles. Initialize `maxG = -1` and scan all input triangle groups (so empty/negative input groups still keep `BevelStripGroupId >= 0`); reject with `NotClean` if `maxG >= int.MaxValue - 2`. Assign `BevelStripGroupId = maxG + 1`, `CornerPatchGroupId = maxG + 2`.

### 6.2 Vertex Normals, UVs & Colors

- **Single shared vertices (watertightness first):** `DMesh3` stores per-vertex attributes (`normals`, `uvs`, `colors`), not split face-corner wedges. Seam vertices shared between `Original` and `BevelStrip` are never duplicated, so `IsClosed()` is preserved.
- **Vertex normals:** whenever `options.ComputeVertexNormals == true` (regardless of `input.HasVertexNormals`), enable vertex normals on `output` and compute angle-weighted outward vertex normals in the normalized work frame using power-of-two scaled cross products so `2^-540` / `2^540` normals remain unit vectors. Smooth bevel-strip interior vertices receive exact analytic profile normals `N_k` on `CircularArc` and `SuperEllipse`. Skip only when `options.ComputeVertexNormals == false`.
- **UVs & Colors:** when present on input and enabled in options:
  - Rail vertices interpolate linearly via clamped barycentric coordinates inside their host original triangle.
  - Strip interior vertices interpolate linearly between left and right rails using parameter `t_k`.
  - Corner patch interior vertices interpolate using barycentric/mean-value weights from the boundary ring.
  - Guard all `Vector2f` / `Vector3f` writes against `NaN`/`Inf` overflow from extreme float64 values.
- **Known limitation (v1):** hard UV seam splits across beveled edges require a face-corner UV overlay and are out of scope.

### 6.3 `DMesh3` Construction Invariants & Mandatory Cleanliness Gate

- Check every `output.AppendTriangle(tv, gid)` return value: `tid < 0` (`InvalidID = -1`, `NonManifoldID = -2`, or hitting the 32,766 per-vertex valence limit) immediately aborts with `MeshEdgeBevelStatus.NotClean` and `Reason` explicitly naming `"AppendTriangle"` and the exact error code (`"InvalidID"` or `"NonManifoldID"`).
- Verify all output vertex coordinates are finite (`!NaN && !Infinity`).
- **Closed input meshes (`input.IsClosed() == true`):** MUST satisfy `gs.MeshRobustRepair.NotCleanReason(output, checkSelfIntersections: true) == ""` before returning `Success` or `SuccessClamped`. This checks empty, not closed, bowties, degenerate triangles (`area < 1e-12 * diag^2`), inconsistent orientation, inside-out components (`OrientationFlips`), and self-intersections.
- **Open manifold input meshes (`input.IsClosed() == false`):** `NotCleanReason` unconditionally returns `"not closed"` on open inputs, so Stage 1 executes the equivalent open-mesh gate (and still sets `result.NotCleanReason = ""` when all clauses pass):
  1. `output.TriangleCount > 0`;
  2. zero `output.IsBowtieVertex(vid)`;
  3. zero degenerate triangles (`gs.MeshRobustRepair.HasDegenerateTriangles(output) == false`);
  4. `gs.MeshRepairMetrics.InconsistentlyOrientedEdges(output) == 0`;
  5. `gs.MeshPostRepairCleanup.OrientationFlips(output, null).Count == 0` (catches inside-out closed components in mixed open + closed meshes);
  6. `gs.MeshRepairMetrics.HasSelfIntersections(output) == false`;
  7. `var loops = new MeshBoundaryLoops(output)` satisfies `loops.Count == inputBoundaryLoopCount && loops.SpanCount == 0 && !loops.SawOpenSpans && !loops.FellBackToSpansOnFailure && !loops.SawInconsistentOrientation`.
- Any failure returns `MeshEdgeBevelStatus.NotClean` with non-empty `NotCleanReason` and `Reason`.

---

## 7. Independent Geometric Oracle & Test Matrix

All test meshes are generated procedurally (zero committed mesh files). Cases pinning exact counts, hashes, or bit patterns use dyadic coordinates without trig (REVIEW_CHECKLIST §9 `#2178`). Every unit test targets `<= 5 s` on `linux net10.0`.

### 7.1 Procedural CAD & CSG Test Families

| Family | Geometry | Primary Coverage |
|---|---|---|
| Box | Axis-aligned cube (`a = 1`, `a = 2`), 1 edge / 4-edge loop / all 12 edges | Flush valence-1, valence-2/3 convex; exact closed-form volume oracle |
| Prisms | Regular 3-, 5-, 6-sided prisms (acute `60°`, obtuse `120°`), `179.9999°` blade | Non-90° `RollingBallRadius` vs `FaceSlideWidth`, `SuperEllipse` |
| L-bracket / Step | Concave step & pocket with mixed outer/inner edges | Concave valence-2/3 (`s_e = -1`), saddle `(+1,+1,-1)` & `(+1,-1,-1)` |
| Thin Notch / Slot | Narrow rib (`gap = 0.25 * w` or `2 * w`) & unconnected C-channel wall | `ClampOverlap` true/false, `RefusedGeometryTooThin`, backoff |
| Valence-N Apex | Octahedron tip (`n = 4`), hexagonal pyramid (`n = 6`), multi-crease star | Locked-boundary `ConstrainedDelaunayMesh2` / `QualityMesh2` fill |
| Boolean CSG Seams | `ExactMeshBoolean` (`TrackSources = true`): box+box, box−box, box−cyl, coplanar overlap | `SourceMap.FindTransitionEdges`, curved fan walk, coplanar fans |
| Open Manifold | Flat quad plate, folded L-sheet, mixed open+closed shell | Boundary termination (§3.5), 7-clause open-mesh gate |
| Invalid / Degenerate | Empty, bowtie (incl. distant), non-manifold, boundary/coplanar edge, `NaN`/`Inf`, outlier `1e100` | `InvalidSelection`, outlier-safe bounds |

### 7.2 Independent Geometric Oracle Assertions

The oracle shares zero helper code with `MeshEdgeBevel`:

1. **Cleanliness:** 100% of `Success`/`SuccessClamped` outputs have `result.NotCleanReason == ""` and pass `MeshRobustRepair.NotCleanReason(mesh, true) == ""` (closed) or the 7-clause open-mesh gate (open).
2. **Exact strip width, ratio & angle oracle:** fit planes directly to `Original` and `Flat` `BevelStrip` triangles; assert setback distances match `d = w` (`FaceSlideWidth`) or `d = r * cot(psi/2)` (`RollingBallRadius`) within `1e-9 * extent`, and assert dimensionless ratios (`k_e`, `alpha`, `r_e / w_e`) within `1e-9` **relative**. On `CircularArc`, verify every interior strip vertex lies at radius `r` from the analytic edge-ball centerline within `1e-9 * extent`.
3. **Euler characteristic:** `V - E + F` of output equals `V - E + F` of input exactly (both closed and open manifold meshes).
4. **Closed-form volume & monotonicity:**
   - Single-edge `90°` `Flat` chamfer (flush end `t_a = t_b = 0`), length `L`, setback `d`: `ΔV = -0.5 * L * d^2` (convex) or `+0.5 * L * d^2` (concave).
   - Single-edge general angle `alpha = pi - psi`, `CircularArc` with `S` segments, radius `r`, flush ends (`t_a = t_b = 0`):
     $$\Delta V_S = -s_e\, L\, r^2 \left(\tan(\alpha / 2) - \frac{S}{2}\sin(\alpha / S)\right)$$
     converging monotonically as `S = 1, 2, 4, 8, 16` toward `-s_e * L * r^2 * (tan(alpha / 2) - alpha / 2)`.
   - Single-edge pinch-cap fallback (`t_a, t_b > 0`): `ΔV_pinch = (1 - (2/3) * (t_a + t_b) / L) * ΔV_S`.
   - All-12-edges `Flat` chamfer of cube side `a`, setback `d` (`0 < d < a/2`):
     $$V_{\text{box}}(a, d) = a^3 - 6 a d^2 + \frac{16}{3} d^3$$
     (verified at limit `d = a/2`, the octahedron of volume `a^3 / 6`).
   - Strict monotonicity: `Vol(out) < Vol(in)` for pure convex bevels; `Vol(out) > Vol(in)` for pure concave fillets.
5. **`Similarity.All()` invariance:** `Pow2Small` (`2^-10`), `Identity`, `Pow2Large` (`2^10`) match **bit-for-bit** after exact power-of-two unscaling; `Utm`, `Millimetre`, `Kilometre`, `Rotated`, `RotatedZ`, and `RotatedUtmMillimetre` keep cleanliness, Euler, and strip width within tolerance.
6. **Extreme scales:** cube at `2^-540`, `2^540`, and UTM `1e8` (clean, exact width/volume, and sub-`w_minWorld` width at UTM refused!); `±1e308` rejected cleanly as `InvalidSelection` (zero `NaN`/`Inf`).
7. **Reuse & cancellation:** compute A then B on one `MeshEdgeBevel` instance and match fresh instance bit-for-bit (including after a failed/cancelled call). Cancel `CancellationToken` mid-loop (via internal test hook) and verify `Status == Cancelled`.
8. **Determinism & Class A/B work-budget series:** repeated runs match bit-for-bit (`UseParallel == true` matches `false` once enabled). Charge `GlobalWorkCount` with deterministic Class A/B units: input/output edges and triangles, corner vertices, clamp iterations, rejected alternate tangent planes (§4.4), backoff retries, and CDT/quality base cost + boundary vertices + inserted Steiner points. Pin `GlobalWorkCount` on a 3-size subdivided-box series (`N, 2N, 4N`) confirming linear growth and verifying `MaxWorkUnits` fails cleanly with `NotClean` (never silent truncation).

### 7.3 Planned Tier L Hand-Mutant Table

| # | Mutant Applied by Hand | Exact Procedural Input / Test That Kills It |
|---|---|---|
| M1 | Invert bevel-strip winding (`(a, b, c) -> (a, c, b)`) | Single-edge chamfered unit cube: fails `NotCleanReason` (`"inconsistent orientation"`) and strip outward-normal check |
| M2 | Drop safety factor `alpha` or disable shared-edge clamp | Cube with two opposite top edges, `w = 0.6 * L_e`, `ClampOverlap = true`: asserts `w_eff <= 0.475 * L_e` (vs `0.5 * L_e`) and `NotCleanReason == ""` |
| M3 | Wrong dihedral sign (`s_e = +1` always, ignoring `Orient3d > 0`) | L-bracket `90°` concave inner edge (`CircularArc`, `S = 4`): volume decreases instead of increasing and fails `NotCleanReason` |
| M4 | Flip valence-3 corner winding or omit `Orient3d` check | All-12-edges beveled cube (`S = 1` and `S = 4`): fails `NotCleanReason` (`"inconsistent orientation"`) and corner outward normal dot |
| M5 | Skip power-of-two `ScaleB` working-frame normalization | Unit cube scaled by `2^-540` and `2^540`: underflows to `"degenerate triangles"` or overflows to non-finite |
| M6 | Remove `NotCleanReason` (or open-mesh) verification gate | Thin C-channel (unconnected wall at `0.5 * w`) with backoff disabled in mutant hook: returns `Success` instead of `RefusedGeometryTooThin`/`NotClean` |
| M7 | `SourceMap.FindTransitionEdges` uses only `Primary(tid)` | Union of `[0,2]^3` (`MeshIndex=0`) and `[1,3]x[0,2]x[0,2]` (`MeshIndex=1`, `TrackSources=true`): `Primary` gives `0` on both `{0}` and `{0,1}`, missing the `x=1` boundary |
| M8 | Omit `Locked = true` on valence-`n >= 4` CDT boundary ring | Octahedron apex (`n = 4`, `S = 4`, small `MaxArea`): fails 1:1 `N_b` boundary vertex check and `NotCleanReason == "not closed"` |
| M9 | Ignore negative return value from `DMesh3.AppendTriangle` | Forced duplicate-face/non-manifold corner test: asserts `Status == NotClean` AND `Reason` names `"AppendTriangle"` and `"NonManifoldID"`/`"InvalidID"` |
| M10 | Replace `||n_L - n_R|| / ||n_L + n_R||` with `Acos(dot)` | `179.9999°` blade wedge (`acos` rel. err. `9.15e-6`) and `1e-4`-radian prism at `2^-10`/`2^10`: fails `1e-9` relative oracle on `k_e`, `r_e`, and `alpha` |

---

## 8. Stage 1 Implementation Breakdown & Risk Register

### 8.1 Planned File List (Stage 1 Code PR)

- `mesh_ops/SourceMap.TransitionEdges.cs` — additive `SourceMap.FindTransitionEdges(DMesh3, TransitionEdgeMode, double)`.
- `mesh_ops/MeshEdgeBevel.cs` — public API types, option validation, `FindSharpEdges`, working-frame normalization, orchestration, reuse/cancel hooks.
- `mesh_ops/MeshEdgeBevel.RailsAndClamp.cs` — dihedral classification, guarded algebraic `k_e`, profile sampling (`CoreMath` only, endpoint short-circuits), boundary termination, exact linear constraints, min-ratio clamping solver.
- `mesh_ops/MeshEdgeBevel.Corners.cs` — valence-1 flush-end & pinch-cap fallback, valence-2 miter/cut-line/multi-face sectors, valence-3 symmetric grid + guarded sphere/Coons blend, valence-`n >= 4` tangent projection + locked-boundary `ConstrainedDelaunayMesh2` / `QualityMesh2` fill + guarded Floater MVC.
- `mesh_ops/MeshEdgeBevel.BuildAndVerify.cs` — conformal `DMesh3` builder, `AppendTriangle` guards, `FaceGroup` / normal / UV / color transfer, closed `NotCleanReason` and 7-clause open-mesh verification gates, global backoff retry.
- `tests/geometry3Sharp.Tests/MeshEdgeBevelTests.cs` — full procedural test matrix, analytic oracles, invariance, extreme scales, reuse, cancellation, work-count series, and `SourceMap.FindTransitionEdges` coplanar tests.
- Docs updates in Stage 1: `docs/sources/meshing-and-repair.md` citations and user guide link in `docs/OPERATIONS.md`.

### 8.2 Risk Register

| Risk | Impact | Mitigation / Fallback |
|---|---|---|
| Curved-face boolean seams (e.g. box − cylinder) | Narrow vertical cylinder triangles cause valence-2 skew and tight clamps | Fan-constrained rail walk + local per-edge clamping; pre-registered Stage 1 stress test |
| Non-orthogonal unequal-width valence-3 saddle corners | No common rolling sphere; naive interpolation can fold | Transfinite side-vertex blend + `Orient3d` on ALL patches + fallback to §4.4 or refusal |
| Valence `n >= 4` 2D tangent projection self-overlaps | Passing non-simple polygon breaks CDT | Exact `Orient2d` simplicity proof; try up to 8 canonical sector planes; refuse if none passes |
| Non-convex Floater MVC overshoot | Interior Steiner vertex flips or pokes out of patch | Mandatory finiteness, area, and `Orient3d` checks; backoff or refusal on failure |
| Non-adjacent thin-wall collisions | Output self-intersects despite valid local constraints | Mandatory `NotCleanReason` SI check triggers `0.5x` global backoff (`<= 8` steps), else refuses |
| `SourceMap.Carried` single-source collapse | `SafeRounding` collapses `{0, 1}` coplanar provenance to one operand | Documented caveat in §2.3; zero edits to `ExactMeshBoolean*`; `Unknown`/`New` skipped |
| `DMesh3` lacks split face-corner normals/UVs | Seam vertices average normals/UVs instead of hard splits | Keep watertight single vertices; preserve `BevelFaceGroup` for crease shading |
| Open-mesh `NotCleanReason` returns `"not closed"` | False refusal on legitimate open sheets | Explicit 7-clause open-mesh gate (incl. `OrientationFlips` and `MeshBoundaryLoops` flags) |
| `CoreMath` lacks `Pow` and is `internal` | Risk of accidental `Math.Pow` libm drift | Keep bevel in `geometry3Sharp`; exact endpoint short-circuit + `Exp(m * Log(x))` |
| `DMesh3` 32,766 per-vertex triangle valence limit | `AppendTriangle` returns `InvalidID` on huge fan hubs | Check every `AppendTriangle` return code strictly; abort with `NotClean` naming code |
| Runaway work on dense CSG seams | Exceeds 20 s test/operation alarm | Global `MaxWorkUnits` cap (Class 14/16) covering CDT, rejected planes, and backoff retries |

### 8.3 Pre-Registered Stage 1 Exit Criteria

1. 100% of `Success`/`SuccessClamped` outputs across all procedural families have `NotCleanReason == ""` (closed gate or 7-clause open gate).
2. Analytic distance/radius oracles pass within `1e-9 * extent`; dimensionless ratio/angle oracles (`k_e`, `alpha`, `r_e / w_e`) pass within `1e-9` relative; Euler and volume oracles match exact formulas.
3. All 10 hand mutants in section 7.3 are verified killed by failing unit tests.
4. `Similarity.All()` (`2^k` bit-identical), `2^-540`/`2^540`/UTM `1e8`, reuse, mid-loop cancellation, and work-budget tests pass, each `<= 5 s` on `linux net10.0`.
5. Independent review passes matching `REVIEW_CHECKLIST.md` classes (0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 10a, 11, 12, 14, 16), plus `dotnet pack` API check against upstream `1.0.324`.
