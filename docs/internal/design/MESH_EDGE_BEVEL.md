# Mesh Edge Bevel (`MeshEdgeBevel`)

Status: **Stage 0 design and independent geometric oracle specification (Tier L, docs only, no library code yet)** — branch `feat/mesh-edge-bevel-design`, anchored on `origin/master` commit `bf7e8d92`.

License and provenance rule: clean-room computational geometry from published papers and standard textbooks only. Zero GPL/LGPL source code (including Blender BMesh, CGAL, or Triangle) may be read, opened, referenced, or ported. Sources will be added to `docs/sources/meshing-and-repair.md` in the Stage 1 code PR.

---

## 1. Problem Statement, Scope & Non-Goals

### 1.1 Problem Statement

Hard-surface CAD meshes and CSG boolean results need exact, watertight edge chamfers (`Segments = 1`) and smooth rolling-ball or superellipse fillets (`Segments >= 2`) along selected sharp edges or boolean operand-transition seams.

Existing repository offsets ([`MeshMiteredOffset`](../../../mesh_ops/MeshMiteredOffset.cs), `MeshOffset`) displace the entire solid surface rather than rounding a selected edge subset. `MeshEdgeBevel` fills this gap as a local, topology-aware bevel operator on manifold `DMesh3` meshes.

### 1.2 Scope & Conflict Isolation

- **New standalone library files:** `mesh_ops/MeshEdgeBevel*.cs` in namespace `g3` (reusing `DMesh3`, `ExactPredicates`, `ExactPoint3`, `ConstrainedDelaunayMesh2`, `QualityMesh2`, `SourceMap`, `MeshRobustRepair`, `MeshRepairMetrics`, and `MeshBoundaryLoops`).
- **Additive seam helper:** `mesh_ops/SourceMap.TransitionEdges.cs`, adding `SourceMap.FindTransitionEdges(DMesh3)` as a partial file on `public sealed partial class SourceMap`.
- **Zero edits to existing hot files:** no modifications to `ExactMeshBoolean*`, `MeshMiteredOffset*`, `MeshRobustRepair*`, `SourceMap.cs`, or any upstream 1.0.324 type behavior.
- **Zero `libm` calls:** all transcendental evaluations go through `g3.CoreMathPort.CoreMath` (`Sin`, `Cos`, `Tan`, `Acos`, `Atan2`, `Exp`, `Log`, `Ldexp`; note `CoreMath` has no `Pow`), plus IEEE-754 `Math.Sqrt` and pure algebraic forms.
- **Cross-target determinism:** must build and behave bit-identically across `net10.0`, `netstandard2.0`, and `net48` tests (no `double.IsFinite` in net48 test code; serial execution by default; canonical ascending ID ordering everywhere).

### 1.3 Non-Goals (v1)

- Beveling non-manifold edges, bowtie vertices, or boundary edges directly (rejected with `InvalidSelection`).
- Asymmetric two-distance bevels or custom user Bezier profile curves (deferred until a concrete caller exists).
- Global surface offsetting or full Minkowski rounding across disconnected shells (handled by `MeshMiteredOffset` and `ExactMeshMinkowskiSum`).
- Split-wedge UV seams or split-vertex hard-normal duplication (which would break `DMesh3` watertightness; see section 6).
- In-place mutation of the input `DMesh3` (every `Compute()` allocates a fresh output `DMesh3`).

### 1.4 Clean-Room Prior Art & Literature

- **Rossignac & Requicha (1986)** (*Offsetting operations in solid modelling*, CAGD 3(2)): constant-radius blending definitions on polyhedral edges.
- **Rockwood & Owen (1987)** (*Blending surfaces in solid modeling*, Geometric Modeling: Algorithms and New Trends, SIAM): rolling-ball edge blends and corner transition regions.
- **Chiyokura & Kimura (1983)** (*Design of solids with free-form surfaces*, SIGGRAPH 1983) and **Nielson (1979)** (*The side-vertex method for interpolation in triangles*, J. Approx. Theory 25(4)): transfinite triangular blending patches across three-sided corners.
- **Loop & DeRose (1989)** (*A multisided generalization of Bézier surfaces*, ACM TOG 8(3)) and **Zheng & Ball (1997)** (*Control point surfaces over non-four-sided areas*, CAGD 14(9)): symmetric multi-sided corner patch parameterization.
- **Shewchuk (1997, 2002)** (*Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates*, DCG 18(3); *Delaunay Refinement Algorithms for Triangular Mesh Generation*, CGTA 22(1–3)): exact orientation predicates and locked-boundary CDT/quality refinement.
- **Knuth (1969)** (`TwoDiff` exact error-free subtraction) and **Sterbenz (1974)** (exact floating-point subtraction lemma): exact per-axis centering in the working frame.

### 1.5 Existing Repository Building Blocks

| Building Block | File | Reuse Role |
|---|---|---|
| `SourceMap` | `mesh_ops/SourceMap.cs` | Partial class extended with `FindTransitionEdges(DMesh3)` |
| `MeshRobustRepair.NotCleanReason` | `mesh_ops/MeshRobustRepair.cs` | Mandatory closed-mesh cleanliness gate (`checkSelfIntersections: true`) |
| `MeshRepairMetrics` | `mesh_ops/MeshRepairMetrics.cs` | `HasSelfIntersections` and `InconsistentlyOrientedEdges` for open meshes |
| `MeshBoundaryLoops` | `mesh_selection/MeshBoundaryLoops.cs` | Boundary loop preservation check on open manifold meshes |
| `ConstrainedDelaunayMesh2` | `comp_geom/ConstrainedDelaunayMesh2.cs` | Locked-boundary fill for flat/small valence `n >= 4` corner patches |
| `QualityMesh2` | `comp_geom/QualityMesh2.cs` | Locked-boundary refined fill for smooth (`Segments >= 2`) valence `n >= 4` patches |
| `ExactPredicates` | `math/ExactPredicates.cs` | `Orient2d` and `Orient3d` for convexity, winding, and projection checks |
| `ExactPoint3` | `math/ExactPoint3.cs` | `ScaleB` power-of-two scaling for frame normalization and unscaling |
| `CoreMath` | `math/CoreMath/` | Internal portable `Sin`, `Cos`, `Atan2`, `Exp`, `Log`, `Ldexp` |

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
        FaceSlideWidth = 0,  // Constant setback distance d = w along each incident face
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
        public double Width = 0.0;
        public IReadOnlyDictionary<int, double> EdgeWidths = null; // optional per-edge override
        public BevelWidthMode WidthMode = BevelWidthMode.FaceSlideWidth;
        public BevelProfile Profile = BevelProfile.Flat;
        public int Segments = 1;                 // >= 1; Flat forces 1
        public double SuperEllipseExponent = 2.0; // finite, in [0.5, 16.0]
        public bool ClampOverlap = true;
        public double ClampSafetyFactor = 0.95;  // strictly in (0, 1)
        public double MinEffectiveWidthRatio = 1e-4;
        public double MiterLimit = 4.0;          // >= 1.0; caps valence-2 spikes
        public bool PreserveOriginalGroups = false;
        public bool InterpolateUVs = true;
        public bool InterpolateColors = true;
        public bool ComputeVertexNormals = true;
        public int MaxClampIterations = 32;
        public int MaxGlobalBackoffSteps = 8;
        public long MaxWorkUnits = 2_000_000;
        public bool UseParallel = false;         // reserved; serial commit guarantees parity
    }

    public sealed class MeshEdgeBevelResult
    {
        public MeshEdgeBevelStatus Status { get; }
        public DMesh3 Mesh { get; }              // null on every non-Success/SuccessClamped status
        public int[] SelectedEdgeIds { get; }    // canonical ascending input edge IDs
        public double[] EffectiveWidths { get; } // parallel to SelectedEdgeIds (world units)
        public int ClampedEdgeCount { get; }
        public double MinEffectiveWidth { get; }
        public double MaxEffectiveWidth { get; }
        public int OriginalGroupId { get; }      // 0, or -1 when PreserveOriginalGroups = true
        public int BevelStripGroupId { get; }    // 1, or maxInputGroup + 1
        public int CornerPatchGroupId { get; }   // 2, or maxInputGroup + 2
        public int CornerCount { get; }
        public int FallbackPatchCount { get; }   // valence n >= 4 CDT/QualityMesh2 fills
        public long GlobalWorkCount { get; }
        public string Reason { get; }            // human-readable refusal/failure detail
        public string NotCleanReason { get; }    // empty on Success/SuccessClamped for closed meshes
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

### 2.3 Selection Helpers & `SourceMap.FindTransitionEdges`

- **Explicit edge IDs:** sorted and deduplicated in ascending order. Every edge must exist in `mesh`, be non-boundary (manifold with 2 incident triangles), have non-zero length, and have non-coplanar incident triangles (`ExactPredicates.Orient3d != 0`). Non-existent, boundary, or degenerate edges return `InvalidSelection`.
- **Coplanar selected edges:** if all selected edges are coplanar (`Orient3d == 0`), return `InvalidSelection`. If a mix of sharp and coplanar edges is passed (e.g., from a flat boolean seam), coplanar edges are rejected or filtered by the helper: explicit `Compute()` returns `InvalidSelection` for coplanar edges unless skipped by `FindSharpEdges` / `FindTransitionEdges(..., minDihedralDeviationDeg)`.
- **`FindSharpEdges(mesh, minDihedralDeviationDeg)`:** inspects manifold interior edges in ascending `eid` order inside a per-edge power-of-two normalized frame. Computes bend angle `alpha = 2 * CoreMath.Atan2(||n_L - n_R||, ||n_L + n_R||)` (zero `Acos` cancellation near `0°` or `180°`) and keeps edges where `alpha >= minRad`.
- **`public int[] FindTransitionEdges(DMesh3 mesh, TransitionEdgeMode mode = AnyOperandSetChange, double minDihedralDeviationDeg = 0.0)`:**
  - Validates `mesh != null` and `mesh.MaxTriangleID <= MaxTriangleID` (else throws `ArgumentException`).
  - For each triangle `tid`, forms the canonical sorted unique set `O(tid)` of valid `Source(tid, i).MeshIndex` values (`SourceKind.On` and `SourceKind.Carried`; empty for `SourceKind.New` or `SourceKind.Unknown`).
  - **Coplanar-fan cleanup boundary rule:** after `ExactPlanarSimplify`, merged coplanar triangles cover multiple input triangles (`SourceCount(tid) >= 1`), sometimes spanning mixed operands (e.g., `O(t0) = {0}` adjacent to `O(t1) = {0, 1}`). Using full `O(tid)` (never only `Primary(tid)`) handles this accurately.
  - Under `AnyOperandSetChange`, an interior manifold edge `(t0, t1)` matches when both `O(t0)` and `O(t1)` are non-empty and `O(t0) != O(t1)`. Under `StrictOperandChange`, it additionally requires `O(t0) ∩ O(t1) == ∅`.
  - When `minDihedralDeviationDeg > 0`, applies the same cancellation-free `Atan2` dihedral filter so flat coplanar-overlap boundaries are excluded before passing to `MeshEdgeBevel`.
  - `SourceKind.Unknown` and `SourceKind.New` edges are never silently classified as transitions; they are skipped deterministically. Output IDs are returned in ascending `eid` order.
  - Note: after `SafeRounding`, a triangle moved beyond rounding slack becomes `SourceKind.Carried` with its nearest single source; callers receive the exact provenance recorded in `SourceMap` with no mutation to `ExactMeshBoolean*`.

### 2.4 Honest Status Contract

| Status | Preconditions / Trigger | `Mesh` | Contract |
|---|---|---|---|
| `Success` | Clean verified output; zero edges clamped (`ClampedEdgeCount == 0`) | Non-null | Closed: `NotCleanReason == ""`; open: open-mesh gate green |
| `SuccessClamped` | Clean verified output; `>= 1` edge clamped while `ClampOverlap == true` | Non-null | Same cleanliness gate; `EffectiveWidths` records exact reduced widths |
| `RefusedGeometryTooThin` | Width hits floor under clamping, or violates constraint with `ClampOverlap == false`, or corner fails cleanly | `null` | `Reason` names bottleneck edge ID and constraint; zero silent overlap |
| `InvalidSelection` | Null/empty mesh, bad options, non-manifold/bowtie input, missing/boundary/coplanar edge ID | `null` | Input rejected cleanly before geometry construction |
| `NotClean` | Output failed `NotCleanReason` (or open-mesh gate), `AppendTriangle < 0`, valence limit, or global work cap | `null` | Never emits broken, flipped, or self-intersecting geometry |
| `Cancelled` | `CancellationToken` observed before or during computation | `null` | Instance remains clean and reusable for subsequent `Compute()` calls |

---

## 3. Exact Geometry & Offset-Rail Mathematics

### 3.1 Local Power-of-Two Normalized Working Frame

Following the exact centering convention in `MeshMiteredOffset`:

1. **Referenced-vertex bounds only:** iterate triangles (`t.a, t.b, t.c`), verify finiteness (`!NaN && !Infinity`), skip coincident-vertex triangles before expanding the bounding box so unused far vertices cannot distort bounds.
2. **Overflow-safe extent (`±1e308` guard):** compute per-axis span without subtracting `max - min` directly at full magnitude: scale both endpoints by `ExactPoint3.ScaleB(..., -eMax)` first if needed, then reject non-finite extents or extents outside `[2^-900, 2^900]`.
3. **Per-axis exact origin shift (UTM `1e8` guard):** for axis `c`, compute `mid = 0.5 * (min[c] + max[c])` (computed overflow-safely as `0.5 * min[c] + 0.5 * max[c]`). Shift by `mid` iff `fl(v[c] - mid) == v[c] - mid` is IEEE-754 exact (zero rounding error via Knuth's `TwoDiff`) for every referenced vertex; otherwise shift by `0`. This always centers UTM coordinates (`632117.25, 5712043.5, 113.75`) so `|workVerts| < 4` with zero rounding drift.
4. **Power-of-two scaling (`2^-540` and `2^540` guards):** set `scaleExp = pow2_exp(extent)` and transform `vWork = ExactPoint3.ScaleB(v - origin, -scaleExp)` and `wWork = ExactPoint3.ScaleB(w, -scaleExp)`. Unscaling back uses `ExactPoint3.ScaleB(vWork, +scaleExp) + origin`.
   - Squaring coordinates at `2^-540` would underflow to `2^-1080` (zero); squaring at `2^540` would overflow to `2^1080` (`+Inf`). Normalizing places `extent` in `[1, 2)`.
   - Under uniform `2^k` scaling (`Similarity.Pow2Small`, `Pow2Large`), `scaleExp` shifts by `+k`, leaving every normalized coordinate, angle, clamping factor, and output topology **bit-for-bit identical**.
5. **World-resolution floor:** when `origin == 0`, reject any requested width below `1024 * ulp(maxCoord)` (`ExactPoint3.ScaleB(1.0, pow2_exp(maxCoord) - 42)`), preventing silent collapse to zero on unscaling.
6. **Per-vector scaled normalization:** every cross product and normal normalization scales its input edge vectors by `-pow2_exp(maxAbsComp)` first so tiny sliver edges at mixed exponents never underflow before `Normalize`.

### 3.2 Dihedral Sign & Cancellation-Free Setback Formula

Let interior manifold edge `e = (a, b)` have unit direction `e_hat = normalize(b - a)` and CCW outward incident triangles `T_L = (a, b, c_L)` and `T_R = (b, a, c_R)` with unit outward normals `n_L` and `n_R`.

- **Exact convexity sign:**
  `s_e = -ExactPredicates.Orient3d(a, b, c_L, c_R)`
  - `s_e = +1`: **convex** outer edge (`c_R` lies behind `T_L`'s outward plane).
  - `s_e = -1`: **concave** (reflex) inner corner (`c_R` lies in front of `T_L`'s outward plane).
  - `s_e = 0`: **coplanar** flat edge (invalid for beveling).
- **In-plane inward face tangents** (pointing from edge `e` into the interiors of `T_L` and `T_R`):
  `t_L = n_L × e_hat`, `t_R = e_hat × n_R`.
- **Dihedral angles:** let `psi ∈ (0, pi)` be the angle between the two face half-planes on the side of the rolling ball, and `alpha = pi - psi ∈ (0, pi)` be the angle between outward normals `n_L` and `n_R`.
- **Cancellation-free algebraic half-angle ratio:**
  $$k_e = \cot(\psi / 2) = \tan(\alpha / 2) = \frac{\|n_L - n_R\|}{\|n_L + n_R\|}$$
  Using vector norms avoids cancellation both near flat creases (`alpha -> 0`, where `1 - cos(alpha)` cancels) and near razor blades (`alpha -> pi`, where `1 + cos(alpha)` cancels), with zero `libm` calls.
- **Setback distance `d_e` from width `w_e`:**
  - `BevelWidthMode.FaceSlideWidth`: `d_e = w_e` (constant slide along both faces; rolling radius is `r_e = d_e / k_e`).
  - `BevelWidthMode.RollingBallRadius`: `r_e = w_e`, `d_e = r_e * k_e`.
- **Offset rail points** along edge `e` at any point `p_e` on `e`:
  $$P_L(p_e) = p_e + d_e\, t_L, \qquad P_R(p_e) = p_e + d_e\, t_R$$
- **Exact angle between normals** (used only for `FindSharpEdges` and arc sweep):
  $$\alpha = 2 \cdot \operatorname{CoreMath.Atan2}(\|n_L - n_R\|,\; \|n_L + n_R\|)$$

### 3.3 Profile Discretization & Normal Interpolation

Let `S = (Profile == Flat) ? 1 : Segments` (`S >= 1`). For parameter `t_k = k / S` (`k = 0..S`):

1. **`Flat` (`S = 1`):** `P_0 = P_L`, `P_1 = P_R`. Single flat chamfer quad split into two triangles. Strip normal is `normalize(P_R - P_L) × e_hat` oriented outward.
2. **`CircularArc` (`S >= 2`):** exact rolling-ball arc of radius `r_e` centered at:
   $$C = p_e + d_e\, t_L - s_e\, r_e\, n_L = p_e + d_e\, t_R - s_e\, r_e\, n_R$$
   Define unit radial endpoints `u_0 = s_e n_L`, `u_1 = s_e n_R`, and tangent direction `w_0 = normalize(u_1 - (u_0 · u_1) u_0)`. For `theta_k = t_k * alpha`:
   $$P_k = C + r_e \bigl(\operatorname{CoreMath.Cos}(\theta_k)\, u_0 + \operatorname{CoreMath.Sin}(\theta_k)\, w_0\bigr)$$
   Exact smooth profile normal: `N_k = s_e * (cos(theta_k) * u_0 + sin(theta_k) * w_0)`. At `k = 0`, `N_0 = n_L`; at `k = S`, `N_S = n_R`. Works identically for convex (`s_e = +1`, ball inside solid) and concave (`s_e = -1`, ball in empty notch).
3. **`SuperEllipse` (`S >= 2`, exponent `p ∈ [0.5, 16.0]`):** let `C_se = p_e + d_e (t_L + t_R)`, with oblique basis `u_a = P_L - C_se = -d_e t_R` and `u_b = P_R - C_se = -d_e t_L`. For `theta_k = t_k * (pi / 2)` and `m = 2 / p`:
   $$P_k = C_{\text{se}} + c_k^m\, u_a + s_k^m\, u_b, \quad c_k = \operatorname{CoreMath.Cos}(\theta_k),\; s_k = \operatorname{CoreMath.Sin}(\theta_k)$$
   Evaluate `x^m` using exact shortcuts for `x == 0` (`0`), `x == 1` (`1`), `p == 2` (`x`), `p == 1` (`x * x`), and otherwise `CoreMath.Exp(m * CoreMath.Log(x))` (zero `Math.Pow`).
   - Note: for `p > 1`, the curve is strictly $G^1$ tangent to `T_L` at `P_L` and `T_R` at `P_R` because `|dx/dy| ≈ θ^(2 - 2/p) -> 0` as `θ -> 0`. For `p = 1`, it reduces to `Flat`. For `p ∈ [0.5, 1)`, it produces a concave cove profile curving toward `C_se`.
   - Note: on non-90° edges at `p = 2`, `SuperEllipse` yields an inscribed tangent ellipse, whereas `CircularArc` yields the true constant-radius rolling-ball circle.
   - Smooth normals on `SuperEllipse` derive from the analytic tangent `dP/dθ` crossed with `e_hat` (oriented by `s_e`), clamped exactly to `n_L` at `k = 0` and `n_R` at `k = S`.
4. **Strip winding (unified convex and concave):** for `k = 0..S-1`, emit `(P_k(a), P_{k+1}(a), P_{k+1}(b))` and `(P_k(a), P_{k+1}(b), P_k(b))`. Verify every emitted triangle matches the outward strip normal via `ExactPredicates.Orient3d` before appending.

### 3.4 Planar Faces vs. Smoothly Curved Adjacent Meshes

- **Planar faces:** when triangles in a face sector around `v` are coplanar (`Orient3d == 0` or normal deviation `< 1e-12`), the offset rail lies cleanly in the shared plane and splits incident edges strictly along their exact intersections with the offset plane.
- **Curved adjacent meshes** (e.g., cylinder side meeting a flat cap): adjacent triangles along the side have distinct normals `n_i`. Each rail point is constrained to the actual incident triangle fan via ray-plane intersection in the fan's local tangent planes, checking `ExactPredicates.Orient3d` so the shrunken original triangle never flips. If a single-triangle curved band is narrower than `d_e`, section 5 clamps `d_e` downward automatically.

### 3.5 Open-Mesh Boundary Edge Termination

- Beveling stops cleanly at any boundary vertex `v` touched by two open boundary edges `b_L, b_R`.
- Rail endpoints `P_L(v)` and `P_R(v)` are placed by exact intersection of the offset rail plane `{x : (x - p_e) · t_L = d_e}` with edge `b_L` (and analogously for `b_R`), parameterized as `p_v + lambda * (p_other - p_v)` with `0 < lambda < alpha` enforced by section 5.
- No end cap is created on the open rim; the bevel strip's end edges become part of the existing open boundary loop, preserving exact boundary loop count and avoiding T-junctions.
- If `b_L` or `b_R` is nearly parallel to the beveled edge (`|sin(gamma)| < 1e-6`), exact rail intersection diverges; the vertex refuses cleanly with `RefusedGeometryTooThin`.

---

## 4. Corner Topology Classification & Patch Construction

At every mesh vertex `v` incident to `n >= 1` selected bevel edges `e_0, ..., e_{n-1}`, sort the full incident star CCW around the outward vertex normal (tie-break by ascending `eid`). Selected edges partition the star into `n` face sectors `S_0, ..., S_{n-1}`.

### 4.1 Valence 1 (Bevel Chain Endpoint)

- **Interior vertex:** vertex `v` remains in place. The single bevel strip meets `v` through a zero-T-junction terminal triangle fan connecting `(v, P_k(v), P_{k+1}(v))` for `k = 0..S-1`, while the two adjacent face sectors split along `(v, P_L)` and `(v, P_R)`. Every incident edge stays manifold with exact Euler preservation.
- **Open-mesh boundary vertex:** handled by section 3.5 (rail endpoints slide along boundary edges `b_L, b_R`, zero cap triangles needed).

### 4.2 Valence 2 (Smooth or Creased Chain Bend)

- Two selected edges `e_0, e_1` separate sectors `S_L` and `S_R`.
- **Coplanar sector:** compute the 2D miter intersection `M_L` of the two offset rail lines in the sector's plane via an exact `2x2` determinant solve.
  - When rails are collinear/nearly parallel (`|sin(beta)| < 1e-9`), use the midpoint of the two offset endpoints.
  - When miter setback `||M_L - v|| > MiterLimit * max(d_0, d_1)`, insert a beveled miter cap edge connecting the two offset rail endpoints instead of creating an unbounded spike.
- **Non-coplanar sector:** intersect the two offset planes along each unselected crease edge `f` in the sector, splitting `f` conformally so every triangle stays on its original mesh face plane without T-junctions.
- **Profile join across the corner:**
  - Matching width, dihedral sign, and identical profile curve (`CircularArc` with same radius): weld profile ring `e_0` directly to `e_1` at the miter cross-section `M_0..M_S`.
  - Mismatched widths, angles, or signs: emit an `S`-segment quad bridge fan between `P_{e_0, k}` and `P_{e_1, k}` (split into oriented triangles) to eliminate step cracks while keeping exact $C^0$ watertightness.

### 4.3 Valence 3 (Convex, Concave, and Saddle Corners)

Three selected edges `e_0, e_1, e_2` define three sectors `S_0, S_1, S_2`, three rail-intersection corner vertices `Q_0, Q_1, Q_2`, and three profile boundary arcs `A_0, A_1, A_2` (each with `S + 1` vertices sharing endpoints pairwise, forming a closed `3S`-edge triangular boundary).

- **`S = 1` (flat chamfer):** emit the single corner triangle `(Q_0, Q_1, Q_2)` oriented outward (verified by `ExactPredicates.Orient3d`).
- **Uniform sign `(+1,+1,+1)` convex or `(-1,-1,-1)` concave (`S >= 2`):**
  - Build a symmetric triangular barycentric grid of `(S + 1)(S + 2) / 2` vertices and `S^2` triangles matching all `3S` boundary vertices by exact ID (zero T-junctions).
  - Test whether the three edge rolling-ball center lines intersect at a common center `O` within `1e-9 * max(r_0, r_1, r_2)` with matching radii (exact for cubes and trihedral uniform-radius corners). If yes, elevate every interior grid point radially onto the exact sphere `(O, r)` along `O + r * normalize(p_bary - O)`, achieving exact $C^0$ and $G^1$ continuity along all three arcs.
  - Otherwise (non-orthogonal unequal-radius corners), apply symmetric Nielson side-vertex / rational transfinite interpolation blending the three boundary curves and their exact boundary tangent ribbons (`G^1` matching at arcs).
- **Saddle corners `(+1,+1,-1)` or `(+1,-1,-1)` (`S >= 2`):**
  - No single sphere contains all three arcs. Build the symmetric triangular grid using transfinite Coons/side-vertex blending across the three boundary arcs and outward strip normals.
  - Verify every corner triangle has positive area and consistent outward winding (`Orient3d` against the blended surface normal). If any triangle folds or self-intersects, route the corner to the valence-`n >= 4` projection-CDT fallback (section 4.4) or clamp/refuse cleanly.

### 4.4 Valence `n >= 4` (Arbitrary Multi-Edge Junction)

`n` selected edges yield `n` corner vertices `Q_0..Q_{n-1}` and `n` profile arcs `A_0..A_{n-1}`, forming one closed boundary loop `Gamma` of `N_b = n * S` distinct vertex IDs.

1. **Canonical tangent frame `(O_p, t_u, t_v, n_p)`:** compute `O_p = mean(Gamma)` and `n_p` as the area-weighted sum of incident outward face normals (each scaled by `-pow2_exp`), normalized deterministically. Build orthonormal `(t_u, t_v)` from the largest-magnitude cross product with the canonical coordinate axes (`X, Y, Z` tie-break).
2. **2D projection & simplicity certificate:** project `Gamma` to `P_2D` in `(t_u, t_v)`. Using `ExactPredicates.Orient2d`, verify zero duplicate vertices, zero collinear/crossing non-adjacent edges, and strictly positive CCW signed area.
   - If `P_2D` fails simplicity (e.g., extreme saddle fold), test a bounded deterministic set of alternate planes (normal of each incident sector, max 8 tries). If none yields a strictly simple polygon, refuse honestly (`RefusedGeometryTooThin`) — never pass a self-intersecting ring to the CDT.
3. **Locked-boundary 2D fill:** construct `ConstrainedMesh2Input` with `P_2D` as a single outer `Mesh2Ring { Locked = true }`.
   - For `S = 1` or when no interior refinement is needed: call `ConstrainedDelaunayMesh2.Compute(input)`.
   - For `S >= 2`: call `QualityMesh2.Compute(input)` with `MinAngle = 20`, `MaxArea` derived from the squared median boundary edge length (bounded by `SteinerLimit` and global work budget).
   - Verify `Triangulation2Status.Success`, exact 1:1 preservation of all `N_b` locked boundary vertex IDs (zero boundary splits), and valid outward orientation.
4. **3D elevation:**
   - If all incident edges share one convexity sign and fit a common rolling sphere `(O, r)` within `1e-6 * r`, project interior Steiner vertices radially onto `(O, r)`.
   - Otherwise, lift interior vertices via deterministic mean-value coordinates from `Gamma` (convex-hull bounded, smooth $C^0$ boundary match).
5. **Triangle verification:** check every emitted triangle for finiteness, non-degenerate area, consistent CCW winding, and positive orientation relative to the local blend normal. Failure triggers width clamping backoff (when `ClampOverlap = true`) or `RefusedGeometryTooThin`.

---

## 5. Global Collision-Free Radius Clamping (`ClampOverlap = true`)

### 5.1 Linear Inequality Constraints

Each selected edge `e` carries setback `d_e = c_e * w_e` (`c_e = 1` for `FaceSlideWidth`, `c_e = k_e` for `RollingBallRadius`). Let `alpha = ClampSafetyFactor` (default `0.95`). Build all constraints in canonical sorted order `(ConstraintKind, EntityA, EntityB)`:

1. **Shared unselected-edge budget:** for every unselected edge `e' = (u, v)` of length `L_{e'}`, let `s_u = rho_{u,e'} * w_u >= 0` and `s_v = rho_{v,e'} * w_v >= 0` be the exact slide distances along `e'` from beveled corners at `u` and `v`:
   $$s_u + s_v \le \alpha\, L_{e'}$$
2. **Selected-edge strip-length budget:** for every selected edge `e = (u, v)` of length `L_e`, let `t_u, t_v >= 0` be the corner pullback distances along `e` at endpoints `u` and `v`:
   $$t_u + t_v \le \alpha\, L_e$$
3. **Narrow non-beveled face altitude bound:** for every original triangle `T = (a, b, c)` incident to a beveled edge `e = (a, b)` of length `|e|`, the inward face setback must clear the opposite vertex altitude `h_c = 2 * Area(T) / |e|`:
   $$d_e \le \alpha\, h_c$$
   For triangles with 2 or 3 beveled edges, also require the shrunken triangle's in-plane signed area to stay strictly positive above the scaled area floor (via linear upper bounds derived from each corner's inward displacement vector).
4. **Corner-loop cyclic ordering:** at every valence `n >= 2` vertex, consecutive rail intersection vertices inside each face sector must remain inside the wedge spanned by the sector's bounding edges (preventing rail inversion past an adjacent crease).

### 5.2 Deterministic Iterative Min-Ratio Solver

1. Initialize `w_e` from `options.EdgeWidths[e]` if present, else `options.Width` (validating finite, `> 0`).
2. **Check `ClampOverlap == false`:** evaluate all constraints once. If any constraint fails (`lhs > rhs`), return `RefusedGeometryTooThin` immediately naming the first violated constraint and edge ID.
3. **Iterate up to `MaxClampIterations` (default `32`):**
   - Scan all constraints in canonical order (zero hash iteration).
   - For each violated constraint `sum_i a_i * w_i > rhs`: compute `ratio = rhs / lhs` (exact check `lhs > 0`). Update each participating edge `w_i = min(w_i, w_i * ratio)` (local per-edge clamping preserves full requested width on unconstrained regions of the mesh).
   - Track every reduced edge to populate `ClampedEdgeCount` and `Status = SuccessClamped`.
   - Stop early once a full pass finds zero violations.
   - If rounding leaves a residual violation after `MaxClampIterations`, perform deterministic global halving step(s) up to `MaxGlobalBackoffSteps`.
4. **Refusal floor:** if ANY selected edge ends with `w_e < w_floor`, where:
   $$w_{\text{floor}} = \max\bigl(\text{MinEffectiveWidthRatio} \cdot w_{\text{req},e},\; w_{\text{minWorld}},\; w_{\text{areaFloor}}\bigr)$$
   return `RefusedGeometryTooThin` with the exact edge ID and limiting constraint. (`w_minWorld = 1024 * ulp(maxCoord)` when `origin == 0`, `w_areaFloor` ensures strip width yields triangle area above `1e-12 * diag^2`.)
5. **Global non-adjacent collision backoff:** local linear constraints prevent adjacent strip/face/corner collisions; non-adjacent collisions (e.g., an opposing wall with no direct connecting edge) are caught by the section 6 self-intersection gate. When `ClampOverlap = true`, scale all participating widths down by `0.5` up to `MaxGlobalBackoffSteps` (default `8`) until clean or below `w_floor`, then return `RefusedGeometryTooThin`.

---

## 6. Attribute Preservation & Verification Gate

### 6.1 `FaceGroup` Tags

- Call `output.EnableTriangleGroups()` unconditionally on every returned `DMesh3`.
- When `PreserveOriginalGroups == false`: write `0` (`Original`), `1` (`BevelStrip`), `2` (`CornerPatch`).
- When `PreserveOriginalGroups == true`: copy original triangle groups onto `Original` triangles, compute `maxG` across input groups (reject with `NotClean` if `maxG >= int.MaxValue - 2`), and assign `BevelStripGroupId = maxG + 1`, `CornerPatchGroupId = maxG + 2`.

### 6.2 Vertex Normals, UVs & Colors

- **Single shared vertices (watertightness first):** `DMesh3` stores per-vertex attributes (`normals`, `uvs`, `colors`), not split face-corner wedges. Seam vertices shared between `Original` and `BevelStrip` are never duplicated, because duplicating them would break `IsClosed()`.
- **Vertex normals:** when `ComputeVertexNormals == true` and input has normals (or unconditionally requested), compute angle-weighted outward vertex normals in the normalized work frame using power-of-two scaled cross products so `2^-540` / `2^540` normals remain exact unit vectors. Smooth bevel-strip interior vertices receive exact analytic profile normals `N_k` on `CircularArc` and `SuperEllipse`.
- **UVs & Colors:** when present on input and enabled in options:
  - Rail vertices interpolate linearly via clamped barycentric coordinates inside their host original triangle.
  - Strip interior vertices interpolate linearly between left and right rails using normalized arc-length parameter `t_k`.
  - Corner patch interior vertices interpolate using barycentric/mean-value weights from the boundary ring.
  - Guard all `Vector2f` / `Vector3f` writes against `NaN`/`Inf` overflow from extreme float64 values.
- **Known limitation (v1):** hard UV seam splits across beveled original edges require a face-corner UV overlay and are explicitly out of scope.

### 6.3 `DMesh3` Construction Invariants & Mandatory Cleanliness Gate

- Every `output.AppendTriangle(tv, gid)` return value is checked strictly: `tid < 0` (`InvalidID = -1`, `NonManifoldID = -2`, or hitting the 32,766 per-vertex triangle valence limit) immediately aborts with `MeshEdgeBevelStatus.NotClean` and records the offending triangle and code.
- Verify all output vertex coordinates are finite (`!NaN && !Infinity`).
- **Closed input meshes (`input.IsClosed() == true`):** MUST satisfy `MeshRobustRepair.NotCleanReason(output, checkSelfIntersections: true) == ""` before returning `Success` or `SuccessClamped`. This checks: non-empty, closed, zero bowties, zero degenerate triangles (`area < 1e-12 * diag^2`), zero inconsistent orientation, zero inside-out components, and zero self-intersections.
- **Open manifold input meshes (`input.IsClosed() == false`):** `NotCleanReason` unconditionally returns `"not closed"` on open inputs, so Stage 1 executes the exact equivalent open-mesh gate:
  1. `output.TriangleCount > 0`
  2. zero `output.IsBowtieVertex(vid)`
  3. zero degenerate triangles (`MeshRobustRepair.HasDegenerateTriangles(output) == false`)
  4. `MeshRepairMetrics.InconsistentlyOrientedEdges(output) == 0`
  5. `MeshRepairMetrics.HasSelfIntersections(output) == false`
  6. `new MeshBoundaryLoops(output).Count == inputBoundaryLoopCount`
- Any failure returns `MeshEdgeBevelStatus.NotClean` (never `Success` or `SuccessClamped`).

---

## 7. Independent Geometric Oracle & Test Matrix

All test meshes are generated procedurally (zero committed mesh files). Cases pinning exact counts, hashes, or bit patterns use dyadic coordinates without trig (REVIEW_CHECKLIST §9 `#2178`). Every unit test targets `<= 5 s` on `linux net10.0`.

### 7.1 Procedural CAD & CSG Test Families

| Family | Geometry | Primary Coverage |
|---|---|---|
| Box | Axis-aligned cube (`a = 1`, `a = 2`), 1 edge / 4-edge loop / all 12 edges | Valence 1, 2, 3 convex; exact closed-form volume oracle |
| Prisms | Regular 3-, 5-, 6-sided prisms (acute `60°`, obtuse `120°`) | Non-90° `RollingBallRadius` vs `FaceSlideWidth`, `SuperEllipse` |
| L-bracket / Step | Concave step & pocket with mixed outer/inner edges | Concave valence-2/3 (`s_e = -1`), saddle `(+1,+1,-1)` & `(+1,-1,-1)` |
| Thin Notch / Slot | Narrow rib (`gap = 0.25 * w` or `2 * w`) | `ClampOverlap` true/false, `RefusedGeometryTooThin`, backoff |
| Valence-N Apex | Octahedron tip (`n = 4`), hexagonal pyramid (`n = 6`) | Locked-boundary `ConstrainedDelaunayMesh2` / `QualityMesh2` fill |
| Boolean CSG Seams | `ExactMeshBoolean` (`TrackSources = true`): box+box, box−box, box−cyl, coplanar overlap | `SourceMap.FindTransitionEdges`, curved-face bevel, coplanar fans |
| Open Manifold | Flat quad plate & folded L-sheet with open edges | Boundary termination (section 3.5), open-mesh verification gate |
| Invalid / Degenerate | Empty, bowtie, non-manifold, boundary edge selected, coplanar edge, `NaN`/`Inf`, far outlier `1e100` | `InvalidSelection`, outlier-safe bounds |

### 7.2 Independent Geometric Oracle Assertions

The oracle shares zero helper code with `MeshEdgeBevel`:

1. **Cleanliness:** 100% of closed `Success`/`SuccessClamped` outputs pass `MeshRobustRepair.NotCleanReason(mesh, true) == ""`; open outputs pass the 6-clause open-mesh gate.
2. **Exact strip width & angle oracle:** fit planes directly to `Original` and `Flat` `BevelStrip` triangles; assert setback distances match `d = w` (`FaceSlideWidth`) or `d = r * cot(psi/2)` (`RollingBallRadius`) within `1e-9 * extent`. On `CircularArc`, assert every interior strip vertex lies at radius `r` from the analytic edge-ball centerline within `1e-9 * extent`.
3. **Euler characteristic:** `V - E + F` of output equals `V - E + F` of input exactly (both closed and open manifold meshes).
4. **Closed-form volume & monotonicity:**
   - Single-edge `90°` `Flat` chamfer of length `L`, setback `d`: `ΔV = -0.5 * L * d^2` (convex) or `+0.5 * L * d^2` (concave).
   - Single-edge general angle `alpha = pi - psi`, `CircularArc` with `S` segments, radius `r`:
     $$\Delta V_S = -s_e\, L\, r^2 \left(\tan(\alpha / 2) - \frac{S}{2}\sin(\alpha / S)\right)$$
     converging monotonically as `S = 1, 2, 4, 8, 16` toward `-s_e * L * r^2 * (tan(alpha / 2) - alpha / 2)`.
   - All-12-edges `Flat` chamfer of cube side `a`, setback `d` (`0 < d < a/2`):
     $$V_{\text{box}}(a, d) = a^3 - 6 a d^2 + \frac{16}{3} d^3$$
     (verified at limit `d = a/2`, the octahedron of volume `a^3 / 6`).
   - Strict monotonicity: `Vol(out) < Vol(in)` for pure convex bevels; `Vol(out) > Vol(in)` for pure concave fillets.
5. **`Similarity.All()` invariance:** `Pow2Small` (`2^-10`), `Identity`, `Pow2Large` (`2^10`) match **bit-for-bit** after exact power-of-two unscaling; `Utm`, `Millimetre`, `Kilometre`, `Rotated`, `RotatedZ`, and `RotatedUtmMillimetre` keep cleanliness, Euler, and strip width within tolerance.
6. **Extreme scales:** cube at `2^-540`, `2^540`, and UTM `1e8` (clean, exact width/volume); `±1e308` rejected cleanly as `InvalidSelection` (zero `NaN`/`Inf`).
7. **Reuse & cancellation:** compute A then B on one `MeshEdgeBevel` instance and match fresh instance bit-for-bit (including after a failed/cancelled call). Cancel `CancellationToken` mid-loop (via internal test hook) and verify `Status == Cancelled`.
8. **Determinism & work-budget series:** repeated runs match bit-for-bit (`UseParallel == true` matches `false` once enabled). Pin `GlobalWorkCount` (Class A/B units: processed edges, triangles, corner vertices, clamp iterations, CDT Steiner points) on a 3-size subdivided-box series (`N, 2N, 4N`) confirming linear growth and verifying `MaxWorkUnits` fails cleanly with `NotClean` (never silent truncation).

### 7.3 Planned Tier L Hand-Mutant Table

| # | Mutant Applied by Hand | Exact Procedural Input / Test That Kills It |
|---|---|---|
| M1 | Invert bevel-strip winding (`(a, b, c) -> (a, c, b)`) | Single-edge chamfered unit cube: fails `NotCleanReason` (`"inconsistent orientation"`) and strip outward-normal check |
| M2 | Drop safety factor `alpha` or disable shared-edge clamp | Dual-edge thin box (`w = 0.6 * L_e`, `ClampOverlap = true`): fails `NotCleanReason` (`"self-intersections"`) and `w_eff` oracle |
| M3 | Wrong dihedral sign (`s_e = +1` always, ignoring `Orient3d > 0`) | L-bracket `90°` concave inner edge (`CircularArc`, `S = 4`): volume decreases instead of increasing and fails `NotCleanReason` |
| M4 | Omit corner-patch orientation check / flip valence-3 winding | All-12-edges beveled cube (`S = 1` and `S = 4`): fails `NotCleanReason` (`"inconsistent orientation"`) |
| M5 | Skip power-of-two `ScaleB` working-frame normalization | Unit cube scaled by `2^-540` and `2^540`: underflows to `"degenerate triangles"` or overflows to non-finite |
| M6 | Remove `NotCleanReason` (or open-mesh) verification gate | Forced non-adjacent thin-wall self-intersection fixture: returns `Success` instead of `RefusedGeometryTooThin`/`NotClean` |
| M7 | `SourceMap.FindTransitionEdges` uses only `Primary(tid)` | Coplanar-overlapping union of two aligned boxes (`TrackSources = true`): misses boundary between `{0}` and `{0, 1}` |
| M8 | Omit `Locked = true` on valence-`n >= 4` CDT boundary ring | Octahedron apex (`n = 4`, `S = 4`, small `MaxArea`): boundary splits break stitching, `NotCleanReason` returns `"not closed"` |
| M9 | Ignore negative return value from `DMesh3.AppendTriangle` | Forced duplicate-face/non-manifold corner insertion test: silently drops triangle instead of returning `NotClean` |
| M10 | Replace `||n_L - n_R|| / ||n_L + n_R||` with `Acos(dot)` | Shallow `1e-4`-radian crease prism and `179.9°` blade wedge at `2^-10`/`2^10`: loses accuracy past `1e-9` width oracle |

---

## 8. Stage 1 Implementation Breakdown & Risk Register

### 8.1 Planned File List (Stage 1 Code PR)

- `mesh_ops/SourceMap.TransitionEdges.cs` — additive `SourceMap.FindTransitionEdges(DMesh3, TransitionEdgeMode, double)`.
- `mesh_ops/MeshEdgeBevel.cs` — public API types, option validation, `FindSharpEdges`, working-frame normalization, orchestration, reuse/cancel hooks.
- `mesh_ops/MeshEdgeBevel.RailsAndClamp.cs` — dihedral classification, algebraic `k_e`, profile sampling (`CoreMath` only), boundary termination, constraint builder, min-ratio clamping solver.
- `mesh_ops/MeshEdgeBevel.Corners.cs` — valence-1 fan, valence-2 miter/bridge, valence-3 symmetric grid + sphere/Coons blend, valence-`n >= 4` tangent projection + locked-boundary `ConstrainedDelaunayMesh2` / `QualityMesh2` fill.
- `mesh_ops/MeshEdgeBevel.BuildAndVerify.cs` — conformal `DMesh3` builder, `AppendTriangle` guards, `FaceGroup` / normal / UV / color transfer, closed `NotCleanReason` and open-mesh verification gates, global backoff retry.
- `tests/geometry3Sharp.Tests/MeshEdgeBevelTests.cs` — full procedural test matrix, analytic oracles, invariance, extreme scales, reuse, cancellation, work-count series, and `SourceMap.FindTransitionEdges` coplanar tests.
- Docs updates in Stage 1: `docs/sources/meshing-and-repair.md` citations and user guide link in `docs/OPERATIONS.md`.

### 8.2 Risk Register

| Risk | Impact | Mitigation / Fallback |
|---|---|---|
| Curved-face boolean seams (e.g. box − cylinder) | Narrow vertical cylinder triangles cause valence-2 skew and tight clamps | Fan-constrained rail projection + local per-edge clamping; pre-registered Stage 1 stress test |
| Non-orthogonal unequal-width valence-3 saddle corners | No common rolling sphere; naive interpolation can fold | Transfinite side-vertex blend + `Orient3d` check + fallback to locked-boundary CDT or refusal |
| Valence `n >= 4` 2D tangent projection self-overlaps | Passing non-simple polygon breaks CDT | Exact `Orient2d` simplicity proof; try up to 8 sector-normal planes; refuse honestly if none passes |
| Non-adjacent thin-wall collisions invisible to local constraints | Output self-intersects despite valid edge/face bounds | Mandatory `NotCleanReason` SI check triggers deterministic `0.5x` global backoff, else refuses |
| `SourceMap` `Carried` / `Unknown` triangles post-`SafeRounding` | Incomplete seam chain on near-tangent booleans | Document explicit `On`/`Carried` behavior; never silently invent transitions on `Unknown`/`New` |
| `DMesh3` lacks split face-corner normals/UVs | Seam vertices average normals/UVs instead of hard crease splits | Keep watertight single vertices; preserve `BevelFaceGroup` so renderers apply crease shading |
| Open-mesh `NotCleanReason` always returns `"not closed"` | False refusal on legitimate open-sheet bevels | Explicit 6-clause open-mesh gate matching every other `NotCleanReason` check plus loop-count parity |
| `CoreMath` lacks `Pow` and is `internal` | Risk of accidental `Math.Pow` libm drift | Keep bevel inside `geometry3Sharp` assembly; use `Exp(m * Log(x))` with exact shortcuts for `p ∈ {1, 2}` |
| `DMesh3` 32,766 per-vertex triangle valence limit | `AppendTriangle` returns `InvalidID` on huge fan hubs | Check every `AppendTriangle` return code strictly; abort with `NotClean` and clear reason |
| Runaway work on dense CSG seams | Exceeds 20 s test/operation alarm | Global `MaxWorkUnits` cap (Class 14/16), linear constraint solve, `SteinerLimit` on `QualityMesh2` |

### 8.3 Pre-Registered Stage 1 Exit Criteria

1. 100% of closed `Success`/`SuccessClamped` outputs across all procedural families pass `MeshRobustRepair.NotCleanReason == ""`.
2. Analytic width, radius, Euler, and closed-form volume oracles pass within `1e-9` relative tolerance.
3. All 10 hand mutants in section 7.3 are verified killed by failing unit tests.
4. `Similarity.All()` (`2^k` bit-identical), `2^-540`/`2^540`/UTM `1e8`, reuse, mid-loop cancellation, and work-budget tests pass, each `<= 5 s` on `linux net10.0`.
5. Independent review passes matching `REVIEW_CHECKLIST.md` classes (0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 10a, 11, 14, 16), plus `dotnet pack` API check against upstream `1.0.324`.
