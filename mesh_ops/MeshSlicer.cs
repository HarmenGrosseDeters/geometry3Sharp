#nullable enable
using System;
using System.Collections.Generic;
using System.Threading.Tasks;

namespace g3
{
    /// <summary>Outcome status of <see cref="MeshSlicer.Compute"/>.</summary>
    public enum MeshSlicerStatus
    {
        /// <summary><see cref="MeshSlicer.Compute"/> has not been called yet.</summary>
        NotComputed = 0,
        /// <summary>All requested slice planes were extracted into closed, manifold 2D rings without warnings.</summary>
        Success = 1,
        /// <summary>One or more slice planes produced open chains or hit non-manifold edges (see <see cref="SliceLayer2d.OpenChains"/> and <see cref="MeshSlicer.OpenSliceCount"/>).</summary>
        OpenOrNonManifoldSlice = 2,
        /// <summary>Input mesh, direction, heights, step, count, or safety cap is invalid or non-finite.</summary>
        InvalidInput = 3,
        /// <summary>Execution was cancelled via <see cref="MeshSlicer.Cancel"/>.</summary>
        Cancelled = 4,
        /// <summary>All requested slice planes closed without open chains, but one or more warnings occurred (for example an unclearly oriented closed part, a dropped negative-winding region, or a post-rounding ring crossing; see <see cref="MeshSlicer.Error"/>).</summary>
        CompletedWithWarnings = 5
    }

    /// <summary>2D cross-section extracted on a single slice plane by <see cref="MeshSlicer"/>.</summary>
    public sealed class SliceLayer2d
    {
        /// <summary>Plane height coordinate (<c>p · n</c>) along the normalized <see cref="MeshSlicer.SliceDirection"/>.</summary>
        public double Height { get; }

        /// <summary>
        /// Closed, nested 2D cross-section polygons in the slice plane frame (counter-clockwise outer rings,
        /// clockwise hole rings; islands inside holes are emitted as separate entries), sorted deterministically.
        /// </summary>
        public List<GeneralPolygon2d> Polygons { get; }

        /// <summary>
        /// Net area of the emitted <see cref="Polygons"/> (even-depth outer areas minus odd-depth hole areas),
        /// computed in the normalized frame and scaled back.
        /// Can be <see cref="double.PositiveInfinity"/> when world coordinates exceed ~1e154.
        /// </summary>
        public double Area { get; }

        /// <summary>Open polylines emitted when the plane crosses open boundaries or non-manifold junctions.</summary>
        public List<PolyLine2d> OpenChains { get; }

        /// <summary>Total directed triangle-plane intersection segments emitted on this plane after symbolic perturbation.</summary>
        public int SegmentCount { get; }

        internal SliceLayer2d(
            double height,
            List<GeneralPolygon2d> polygons,
            double area,
            List<PolyLine2d> openChains,
            int segmentCount)
        {
            Height = height;
            Polygons = polygons;
            Area = area;
            OpenChains = openChains;
            SegmentCount = segmentCount;
        }
    }

    /// <summary>
    /// Deterministic, parallelizable multi-plane mesh slicer producing closed nested 2D polygons
    /// (<see cref="GeneralPolygon2d"/>) along an arbitrary <see cref="SliceDirection"/>.
    /// <para>
    /// Uses an exact power-of-two normalized frame and consistent symbolic perturbation
    /// (vertices with <c>h &gt;= h_k</c> classified above, <c>h &lt; h_k</c> classified below), so horizontal faces
    /// and vertices lying exactly on a slice plane never produce double edges or open loops.
    /// Clean single bodies, clean hollow bodies, and bodies whose walls only touch (within the ring coincidence
    /// tolerance) follow the direct stitching and <see cref="ExactPredicates.Orient2d"/> nesting path unchanged bit for bit.
    /// </para>
    /// <para>
    /// Three exact stages handle multi-body and seam-split models:
    /// (1) Boundary edges that meet at bit-equal 3D positions (<c>-0.0 == +0.0</c>, zero tolerance) are paired
    /// when the pairing is unambiguous (such as glTF/OBJ UV and normal seams); ambiguous junctions keep open chains.
    /// (2) Closed negative-volume components that clearly lie outside other solids (&gt;= 93.75% of surface area outside)
    /// are oriented outward (counted in <see cref="TurnedPartCount"/>), real cavities (&lt;= 6.25% outside) stay inward,
    /// and unclear cases (between 6.25% and 93.75% outside) remain unchanged with
    /// <see cref="MeshSlicerStatus.CompletedWithWarnings"/>. Positive closed parts overlapping a flipped inside-out host
    /// use the same three symmetric answers (clearly inside -&gt; cavity, clearly outside -&gt; keep, unclear -&gt; leave
    /// unchanged and warn).
    /// (3) Slices with crossing, overlapping, same-sign nested, top-level negative, or cavity-flush island rings are
    /// resolved by an exact 2D positive-winding (<c>w &gt; 0</c>) planar arrangement carrying per-direction merged-ring
    /// multiplicities (so shared bores stay open), rounded once to <c>double</c> at output, and checked for
    /// post-rounding crossings (with walls agreeing within the ring tolerance counted as touching). Any slice plane
    /// containing a dropped negative-winding region (<c>w &lt; 0</c>) or a post-rounding crossing warns via
    /// <see cref="MeshSlicerStatus.CompletedWithWarnings"/>.
    /// </para>
    /// <para>
    /// Parallel execution over plane chunks produces output bit-identical to serial.
    /// </para>
    /// <para>
    /// Limits: a turned part lying fully inside another solid is geometrically indistinguishable from a real cavity
    /// and is read as a cavity; genuinely open meshes keep their open chains and report
    /// <see cref="MeshSlicerStatus.OpenOrNonManifoldSlice"/> (closed components on the same layers still resolve).
    /// Exceeding <see cref="MaxSlices"/> or <see cref="MaxSegmentsPerSlice"/> (including resolved arrangement segments)
    /// fails explicitly with <see cref="MeshSlicerStatus.InvalidInput"/>.
    /// </para>
    /// </summary>
    public sealed partial class MeshSlicer
    {
        /// <summary>Input mesh to slice (not modified).</summary>
        public DMesh3? Mesh;

        /// <summary>Normal vector defining the slicing axis (default <see cref="Vector3d.AxisZ"/>; normalized automatically).</summary>
        public Vector3d SliceDirection = Vector3d.AxisZ;

        /// <summary>
        /// Explicit slice plane heights (<c>p · n</c>) along unit <see cref="SliceDirection"/>.
        /// When non-null, takes precedence over <see cref="SliceCount"/> and <see cref="SliceStep"/>.
        /// A copy is sorted ascending without mutating the caller's array.
        /// </summary>
        public double[]? SliceHeights;

        /// <summary>
        /// Uniform spacing between midpoint slice planes when <see cref="SliceHeights"/> is null and <see cref="SliceCount"/> &lt;= 0.
        /// Planes are placed at <c>hMin + (k + 0.5) * SliceStep</c> strictly below <c>hMax</c>.
        /// </summary>
        public double SliceStep;

        /// <summary>
        /// Number of uniform midpoint slice planes spanning <c>(hMin, hMax)</c> when <see cref="SliceHeights"/> is null and &gt; 0.
        /// </summary>
        public int SliceCount;

        /// <summary>When true (default), slices plane chunks in parallel with output bit-identical to serial.</summary>
        public bool Parallel = true;

        /// <summary>Maximum allowed number of slice planes (default 100,000).</summary>
        public int MaxSlices = 100000;

        /// <summary>Maximum allowed intersection segments on any single slice plane (default 2,000,000).</summary>
        public int MaxSegmentsPerSlice = 2000000;

        /// <summary>Optional cooperative cancellation source checked between setup steps and layers.</summary>
        public ProgressCancel? Cancel;

        /// <summary>Outcome status of the last <see cref="Compute"/> call.</summary>
        public MeshSlicerStatus Status { get; private set; } = MeshSlicerStatus.NotComputed;

        /// <summary>Human-readable diagnostic message on non-success, or empty string on success.</summary>
        public string Error { get; private set; } = "";

        /// <summary>Orthonormal right-handed frame (<c>X = u</c>, <c>Y = v</c>, <c>Z = n</c>) used to project slices.</summary>
        public Frame3d PlaneFrame { get; private set; } = Frame3d.Identity;

        /// <summary>Extracted slice layers ordered by ascending <see cref="SliceLayer2d.Height"/>.</summary>
        public List<SliceLayer2d> Layers { get; private set; } = new List<SliceLayer2d>();

        /// <summary>Number of layers that reported open chains or non-manifold stitch junctions.</summary>
        public int OpenSliceCount { get; private set; }

        /// <summary>Total number of triangle-plane intersection segments emitted across all layers.</summary>
        public long TotalSegmentCount { get; private set; }

        /// <summary>
        /// Number of closed components whose orientation was reversed during the last <see cref="Compute"/> call
        /// (closed negative-volume parts clearly outside other solids, plus any enclosed cavities of those parts).
        /// </summary>
        public int TurnedPartCount { get; private set; }

        /// <summary>Create a slicer instance with default settings.</summary>
        public MeshSlicer() { }

        /// <summary>Create a slicer instance targeting <paramref name="mesh"/>.</summary>
        public MeshSlicer(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        private struct TriEntry
        {
            public double HMin;
            public double HMax;
            public int Tid;
            public int V0;
            public int V1;
            public int V2;
            public int E0;
            public int E1;
            public int E2;
            public int L0;
            public int L1;
        }

        private struct SliceSeg
        {
            public int SrcEid;
            public int DstEid;
            public int TriId;
            public int VLo;
            public int VHi;
            public int DstVLo;
            public int DstVHi;
        }

        private struct RingInfo
        {
            public Polygon2d WorldPoly;
            public Polygon2d ScaledPoly;
            public AxisAlignedBox2d BoundsS;
            public double SignedAreaS;
            public double AbsAreaS;
            public Vector2d LexMinS;
            public int MinEid;
            public int Parent;
            public int Depth;
            public int ExtWinding;
            /// <summary> among this ring and those coinciding with it are counterclockwise (1) and clockwise (2) ones </summary>
            public int Directions;
            public int PosCount;
            public int NegCount;
        }

        private sealed class WorkerScratch
        {
            public readonly List<int> Active = new List<int>();
            public readonly List<SliceSeg> Segs = new List<SliceSeg>();
            public readonly Dictionary<int, int> OutStart = new Dictionary<int, int>();
            public readonly Dictionary<int, int> OutCount = new Dictionary<int, int>();
            public readonly Dictionary<int, int> InDeg = new Dictionary<int, int>();
            public readonly List<bool> Used = new List<bool>();
            public readonly List<int> ChainEids = new List<int>();
            public readonly List<int> ChainVLo = new List<int>();
            public readonly List<int> ChainVHi = new List<int>();
            public readonly List<Vector2d> RingWorld = new List<Vector2d>();
            public readonly List<Vector2d> RingScaled = new List<Vector2d>();
            public readonly List<RingInfo> Rings = new List<RingInfo>();
            public readonly List<PolyLine2d> OpenChains = new List<PolyLine2d>();
        }

        /// <summary>Compute cross-section layers across all configured slice planes and return <see cref="Status"/>.</summary>
        public MeshSlicerStatus Compute()
        {
            Status = MeshSlicerStatus.NotComputed;
            Error = "";
            PlaneFrame = Frame3d.Identity;
            Layers = new List<SliceLayer2d>();
            OpenSliceCount = 0;
            TotalSegmentCount = 0;
            TurnedPartCount = 0;

            if (Mesh == null)
                return Fail(MeshSlicerStatus.InvalidInput, "Mesh must not be null.");
            if (!SliceDirection.IsFinite || !TryBuildOrthonormalBasis(SliceDirection, out Vector3d uAxis, out Vector3d vAxis, out Vector3d nAxis, out int exactAxisKind))
                return Fail(MeshSlicerStatus.InvalidInput, "SliceDirection must be finite and non-zero.");
            if (MaxSlices < 0 || MaxSlices >= int.MaxValue)
                return Fail(MeshSlicerStatus.InvalidInput, "MaxSlices must be in [0, int.MaxValue - 1].");
            if (MaxSegmentsPerSlice < 0)
                return Fail(MeshSlicerStatus.InvalidInput, "MaxSegmentsPerSlice must not be negative.");

            PlaneFrame = new Frame3d(Vector3d.Zero, uAxis, vAxis, nAxis);

            if (SliceHeights != null) {
                if (SliceHeights.Length > MaxSlices)
                    return Fail(MeshSlicerStatus.InvalidInput, "SliceHeights length exceeds MaxSlices (" + MaxSlices + ").");
                for (int i = 0; i < SliceHeights.Length; ++i) {
                    if (!MathUtil.IsFinite(SliceHeights[i]))
                        return Fail(MeshSlicerStatus.InvalidInput, "SliceHeights contains a non-finite value at index " + i + ".");
                }
            } else if (SliceCount > 0) {
                if (SliceCount > MaxSlices)
                    return Fail(MeshSlicerStatus.InvalidInput, "SliceCount exceeds MaxSlices (" + MaxSlices + ").");
            } else if (!(SliceStep > 0.0) || !MathUtil.IsFinite(SliceStep)) {
                return Fail(MeshSlicerStatus.InvalidInput, "Specify SliceHeights, SliceCount > 0, or finite SliceStep > 0.");
            }

            if (IsCancelled(null))
                return Fail(MeshSlicerStatus.Cancelled, "Cancelled before slicing.");

            bool useConcurrentPrep = Parallel && !gParallel.SerialOnThisThread && Mesh.TriangleCount >= 8192;
            volatileBool? step0Abort = null;
            int[]? step0Uf = null;
            int step0Comps = 0;
            bool step0HasBnd = false;
            Task<bool>? step0Task = null;
            if (useConcurrentPrep) {
                step0Abort = new volatileBool();
                DMesh3 meshRef = Mesh;
                volatileBool abortRef = step0Abort;
                step0Task = Task.Run(() => ScanClosedTopologyStep0(meshRef, abortRef, out step0Uf, out step0Comps, out step0HasBnd));
            }

            int maxVid = Mesh.MaxVertexID;
            int[] vidToLocal = new int[maxVid];
            for (int i = 0; i < maxVid; ++i)
                vidToLocal[i] = -1;

            int localCount = 0;
            double maxAbs = 0.0;
            bool hasTris = false;
            int exp = 0;
            Vector3d[] scaledPts;
            Vector3d minS = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d maxS = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);

            bool step0PassDone = false;
            try {
                // Gather used vertices only (unused far vertices must not inflate bounds or scale exponent).
                foreach (int tid in Mesh.TriangleIndices()) {
                    hasTris = true;
                    Index3i tri = Mesh.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        int vid = tri[k];
                        if (vidToLocal[vid] >= 0)
                            continue;
                        Vector3d p = Mesh.GetVertex(vid);
                        if (!p.IsFinite)
                            return Fail(MeshSlicerStatus.InvalidInput, "Mesh contains a non-finite vertex at ID " + vid + ".");
                        vidToLocal[vid] = localCount++;
                        double m = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                        if (m > maxAbs)
                            maxAbs = m;
                    }
                }

                if (!hasTris) {
                    if (SliceHeights != null && SliceHeights.Length > 0) {
                        double[] emptyHeights = (double[])SliceHeights.Clone();
                        Array.Sort(emptyHeights);
                        var emptyLayers = new List<SliceLayer2d>(emptyHeights.Length);
                        for (int i = 0; i < emptyHeights.Length; ++i)
                            emptyLayers.Add(new SliceLayer2d(emptyHeights[i], new List<GeneralPolygon2d>(), 0.0, new List<PolyLine2d>(), 0));
                        Layers = emptyLayers;
                    }
                    Status = MeshSlicerStatus.Success;
                    return Status;
                }

                exp = maxAbs == 0.0 ? 0 : MathUtil.FloorLog2(maxAbs);

                // Scale used vertices into [-2, 2]^3 by an exact power of two (bit-identical under 2^k scaling).
                scaledPts = new Vector3d[localCount];
                foreach (int vid in Mesh.VertexIndices()) {
                    int lv = vidToLocal[vid];
                    if (lv < 0)
                        continue;
                    Vector3d p = Mesh.GetVertex(vid);
                    Vector3d ps = new Vector3d(ScaleByPow2(p.x, -exp), ScaleByPow2(p.y, -exp), ScaleByPow2(p.z, -exp));
                    scaledPts[lv] = ps;
                    if (ps.x < minS.x) minS.x = ps.x;
                    if (ps.y < minS.y) minS.y = ps.y;
                    if (ps.z < minS.z) minS.z = ps.z;
                    if (ps.x > maxS.x) maxS.x = ps.x;
                    if (ps.y > maxS.y) maxS.y = ps.y;
                    if (ps.z > maxS.z) maxS.z = ps.z;
                }
                step0PassDone = true;
            } finally {
                if (!step0PassDone && step0Task != null) {
                    step0Abort!.Value = true;
                    step0Task.GetAwaiter().GetResult();
                    step0Task = null;
                }
            }

            bool step0Ok = step0Task != null
                ? step0Task.GetAwaiter().GetResult()
                : ScanClosedTopologyStep0(Mesh, null, out step0Uf, out step0Comps, out step0HasBnd);
            if (!step0Ok)
                return Fail(MeshSlicerStatus.Cancelled, "Cancelled during seam and orientation analysis.");

            var prep = new SeamAndOrientationResult();
            if (step0HasBnd) {
                // Open or seam-split mesh: Stage 1 seam pairing (producing edgeRemap) must run before triangle collection.
                if (!AnalyzeOpenOrSeamMesh(Mesh, vidToLocal, scaledPts, prep))
                    return Fail(MeshSlicerStatus.Cancelled, "Cancelled during seam and orientation analysis.");
            }

            // For exact coordinate-axis slices, projection is exact with zero subtraction or dot-product rounding.
            // For arbitrary tilted directions, center around the scaled bounding box midpoint to avoid UTM cancellation.
            bool useCenter = exactAxisKind == 0;
            Vector3d centerS = useCenter
                ? new Vector3d(0.5 * minS.x + 0.5 * maxS.x, 0.5 * minS.y + 0.5 * maxS.y, 0.5 * minS.z + 0.5 * maxS.z)
                : Vector3d.Zero;
            double originU = useCenter ? centerS.Dot(uAxis) : 0.0;
            double originV = useCenter ? centerS.Dot(vAxis) : 0.0;
            double originH = useCenter ? centerS.Dot(nAxis) : 0.0;

            double[] vu = new double[localCount];
            double[] vv = new double[localCount];
            double[] vh = new double[localCount];
            double hMinRel = double.PositiveInfinity;
            double hMaxRel = double.NegativeInfinity;

            for (int lv = 0; lv < localCount; ++lv) {
                Vector3d ps = scaledPts[lv];
                double uVal, vVal, hVal;
                if (exactAxisKind != 0) {
                    ProjectExactAxis(ps, exactAxisKind, out uVal, out vVal, out hVal);
                } else {
                    Vector3d d = ps - centerS;
                    uVal = d.Dot(uAxis);
                    vVal = d.Dot(vAxis);
                    hVal = d.Dot(nAxis);
                }
                vu[lv] = uVal;
                vv[lv] = vVal;
                vh[lv] = hVal;
                if (hVal < hMinRel) hMinRel = hVal;
                if (hVal > hMaxRel) hMaxRel = hVal;
            }

            // Build sorted slice heights in both world space (for SliceLayer2d.Height) and shifted scaled space.
            double[] worldHeights;
            double[] sliceHRel;
            if (!BuildSliceHeights(exp, originH, hMinRel, hMaxRel, out worldHeights, out sliceHRel))
                return Status;

            int numSlices = sliceHRel.Length;
            if (numSlices == 0) {
                if (!step0HasBnd && !AnalyzeClosedMeshOrientation(Mesh, vidToLocal, scaledPts, step0Uf!, step0Comps, Mesh.MaxTriangleID, Mesh.TriangleCount, null, prep))
                    return Fail(MeshSlicerStatus.Cancelled, "Cancelled during seam and orientation analysis.");
                TurnedPartCount = prep.TurnedPartCount;
                if (prep.UnclearOrientationCount > 0) {
                    Status = MeshSlicerStatus.CompletedWithWarnings;
                    Error = FormatOrientationWarning(prep.UnclearOrientationCount);
                } else {
                    Status = MeshSlicerStatus.Success;
                }
                return Status;
            }

            if (IsCancelled(null))
                return Fail(MeshSlicerStatus.Cancelled, "Cancelled before triangle sorting.");

            // Closed mesh: Stage 2 orientation only produces prep.TriFlipped (needed at slice emission, not during
            // triangle collection or sorting), so overlap it with triList collection, sort, and CSR construction.
            volatileBool? orientAbort = null;
            Task<bool>? closedOrientTask = null;
            if (!step0HasBnd) {
                if (useConcurrentPrep) {
                    orientAbort = new volatileBool();
                    DMesh3 meshRef = Mesh;
                    int[] ufRef = step0Uf!;
                    int compsRef = step0Comps;
                    int maxTidRef = Mesh.MaxTriangleID;
                    int triCountRef = Mesh.TriangleCount;
                    volatileBool abortRef = orientAbort;
                    closedOrientTask = Task.Run(() => AnalyzeClosedMeshOrientation(
                        meshRef, vidToLocal, scaledPts, ufRef, compsRef, maxTidRef, triCountRef, abortRef, prep));
                } else {
                    if (!AnalyzeClosedMeshOrientation(Mesh, vidToLocal, scaledPts, step0Uf!, step0Comps, Mesh.MaxTriangleID, Mesh.TriangleCount, null, prep))
                        return Fail(MeshSlicerStatus.Cancelled, "Cancelled during seam and orientation analysis.");
                }
            }

            int[]? edgeRemap = prep.EdgeRemap;
            TriEntry[] tris;
            int[] startOffset;
            int[] startTris;
            int chunkCount;
            int[] chunkStart;
            List<int>[]? carryOver = null;

            bool orientPassDone = false;
            try {
                // Collect non-horizontal triangles and map each to its crossed slice interval [L0, L1] (hMin < h_k <= hMax).
                var triList = new List<TriEntry>(Mesh.TriangleCount);
                foreach (int tid in Mesh.TriangleIndices()) {
                    Index3i tv = Mesh.GetTriangle(tid);
                    int lv0 = vidToLocal[tv.a];
                    int lv1 = vidToLocal[tv.b];
                    int lv2 = vidToLocal[tv.c];
                    double h0 = vh[lv0], h1 = vh[lv1], h2 = vh[lv2];
                    double tMin = h0 < h1 ? (h0 < h2 ? h0 : h2) : (h1 < h2 ? h1 : h2);
                    double tMax = h0 > h1 ? (h0 > h2 ? h0 : h2) : (h1 > h2 ? h1 : h2);
                    if (tMin == tMax)
                        continue; // All 3 vertices share the same height; symbolic perturbation classifies all identically.

                    int l0 = UpperBound(sliceHRel, tMin);
                    int l1 = UpperBound(sliceHRel, tMax) - 1;
                    if (l0 > l1)
                        continue;

                    Index3i te = Mesh.GetTriEdges(tid);
                    triList.Add(new TriEntry {
                        HMin = tMin,
                        HMax = tMax,
                        Tid = tid,
                        V0 = lv0,
                        V1 = lv1,
                        V2 = lv2,
                        E0 = edgeRemap != null ? edgeRemap[te.a] : te.a,
                        E1 = edgeRemap != null ? edgeRemap[te.b] : te.b,
                        E2 = edgeRemap != null ? edgeRemap[te.c] : te.c,
                        L0 = l0,
                        L1 = l1
                    });
                }

                // Sort triangles by (HMin, Tid) for deterministic sweep ordering.
                tris = triList.ToArray();
                Array.Sort(tris, CompareTriEntry);

                // Check MaxSegmentsPerSlice upfront using an O(N + L) difference array before any slice allocation.
                long[] diff = new long[numSlices + 1];
                for (int i = 0; i < tris.Length; ++i) {
                    diff[tris[i].L0]++;
                    diff[tris[i].L1 + 1]--;
                }
                long running = 0;
                for (int l = 0; l < numSlices; ++l) {
                    running += diff[l];
                    if (running > MaxSegmentsPerSlice)
                        return Fail(MeshSlicerStatus.InvalidInput,
                            "Slice " + l + " (height " + worldHeights[l] + ") exceeds MaxSegmentsPerSlice (" + MaxSegmentsPerSlice + ").");
                }

                // Build CSR buckets of triangles starting at each layer L0.
                int[] startCount = new int[numSlices];
                for (int i = 0; i < tris.Length; ++i)
                    startCount[tris[i].L0]++;
                startOffset = new int[numSlices + 1];
                for (int l = 0; l < numSlices; ++l)
                    startOffset[l + 1] = startOffset[l] + startCount[l];
                int[] startWrite = new int[numSlices];
                Array.Copy(startOffset, startWrite, numSlices);
                startTris = new int[tris.Length];
                for (int i = 0; i < tris.Length; ++i)
                    startTris[startWrite[tris[i].L0]++] = i;

                // Partition planes into deterministic contiguous chunks; each chunk carries in triangles spanning its start boundary.
                chunkCount = (Parallel && numSlices > 1 && tris.Length > 0)
                    ? Math.Min(numSlices, Math.Max(1, Environment.ProcessorCount * 2))
                    : 1;
                chunkStart = new int[chunkCount + 1];
                for (int c = 0; c <= chunkCount; ++c)
                    chunkStart[c] = (int)((long)c * numSlices / chunkCount);

                if (chunkCount > 1) {
                    carryOver = new List<int>[chunkCount];
                    for (int c = 1; c < chunkCount; ++c)
                        carryOver[c] = new List<int>();
                    for (int i = 0; i < tris.Length; ++i) {
                        int l0 = tris[i].L0;
                        int l1 = tris[i].L1;
                        int c0 = ChunkOf(l0, chunkStart, chunkCount);
                        int c1 = ChunkOf(l1, chunkStart, chunkCount);
                        for (int c = c0 + 1; c <= c1; ++c)
                            carryOver[c].Add(i);
                    }
                }
                orientPassDone = true;
            } finally {
                if (!orientPassDone && closedOrientTask != null) {
                    orientAbort!.Value = true;
                    closedOrientTask.GetAwaiter().GetResult();
                    closedOrientTask = null;
                }
            }

            if (closedOrientTask != null && !closedOrientTask.GetAwaiter().GetResult())
                return Fail(MeshSlicerStatus.Cancelled, "Cancelled during seam and orientation analysis.");

            bool[]? triFlipped = prep.TriFlipped;

            SliceLayer2d[] results = new SliceLayer2d[numSlices];
            bool[] layerOpen = new bool[numSlices];
            bool[] layerRoundingCrossing = new bool[numSlices];
            bool[] layerNegativeWinding = new bool[numSlices];
            int[] layerSegs = new int[numSlices];
            object cancelLock = new object();
            volatileBool cancelledFlag = new volatileBool();
            volatileBool maxSegExceededFlag = new volatileBool();
            int maxSegExceededSlice = int.MaxValue;

            void ProcessChunk(int ci, WorkerScratch scratch)
            {
                int first = chunkStart[ci];
                int end = chunkStart[ci + 1];
                List<int> active = scratch.Active;
                active.Clear();
                if (carryOver != null && ci > 0)
                    active.AddRange(carryOver[ci]);

                for (int l = first; l < end; ++l) {
                    if (cancelledFlag.Value || maxSegExceededFlag.Value || IsCancelled(cancelLock)) {
                        if (!maxSegExceededFlag.Value)
                            cancelledFlag.Value = true;
                        return;
                    }

                    int b0 = startOffset[l];
                    int b1 = startOffset[l + 1];
                    for (int k = b0; k < b1; ++k)
                        active.Add(startTris[k]);

                    double hRel = sliceHRel[l];
                    double worldH = worldHeights[l];

                    // Compact active list while emitting directed intersection segments for layer l.
                    List<SliceSeg> segs = scratch.Segs;
                    segs.Clear();
                    int write = 0;
                    for (int ai = 0; ai < active.Count; ++ai) {
                        int triIdx = active[ai];
                        TriEntry tr = tris[triIdx];
                        if (tr.L1 < l)
                            continue;
                        active[write++] = triIdx;
                        EmitSegment(tr, vh, hRel, triFlipped, segs);
                    }
                    if (write < active.Count)
                        active.RemoveRange(write, active.Count - write);

                    if (segs.Count == 0) {
                        results[l] = new SliceLayer2d(worldH, new List<GeneralPolygon2d>(), 0.0, new List<PolyLine2d>(), 0);
                        layerOpen[l] = false;
                        layerRoundingCrossing[l] = false;
                        layerNegativeWinding[l] = false;
                        layerSegs[l] = 0;
                        continue;
                    }

                    ResolveOutcome outcome = StitchAndNestLayer(
                        worldH, hRel, exp, originU, originV, vu, vv, vh, segs, scratch,
                        cancelLock, cancelledFlag,
                        out SliceLayer2d layer, out bool isOpen, out bool hasRoundingCrossing, out bool hasNegativeWinding);
                    if (outcome == ResolveOutcome.Cancelled) {
                        cancelledFlag.Value = true;
                        return;
                    }
                    if (outcome == ResolveOutcome.ExceededMaxSegments) {
                        lock (cancelLock) {
                            if (l < maxSegExceededSlice)
                                maxSegExceededSlice = l;
                        }
                        maxSegExceededFlag.Value = true;
                        return;
                    }
                    results[l] = layer;
                    layerOpen[l] = isOpen;
                    layerRoundingCrossing[l] = hasRoundingCrossing;
                    layerNegativeWinding[l] = hasNegativeWinding;
                    layerSegs[l] = segs.Count;
                }
            }

            if (chunkCount == 1) {
                ProcessChunk(0, new WorkerScratch());
            } else {
                gParallel.ForRange(chunkCount, () => new WorkerScratch(), ProcessChunk);
            }

            if (maxSegExceededFlag.Value) {
                int badSlice = maxSegExceededSlice < numSlices ? maxSegExceededSlice : 0;
                return Fail(MeshSlicerStatus.InvalidInput,
                    "Slice " + badSlice + " (height " + worldHeights[badSlice] + ") resolved arrangement exceeds MaxSegmentsPerSlice (" + MaxSegmentsPerSlice + ").");
            }
            if (cancelledFlag.Value || IsCancelled(cancelLock))
                return Fail(MeshSlicerStatus.Cancelled, "Cancelled during slicing.");

            int openCount = 0;
            int roundingCrossingCount = 0;
            int negativeWindingCount = 0;
            long totalSegs = 0;
            var outLayers = new List<SliceLayer2d>(numSlices);
            for (int l = 0; l < numSlices; ++l) {
                outLayers.Add(results[l]);
                if (layerOpen[l])
                    openCount++;
                if (layerRoundingCrossing[l])
                    roundingCrossingCount++;
                if (layerNegativeWinding[l])
                    negativeWindingCount++;
                totalSegs += layerSegs[l];
            }

            Layers = outLayers;
            OpenSliceCount = openCount;
            TotalSegmentCount = totalSegs;
            TurnedPartCount = prep.TurnedPartCount;

            if (openCount > 0 || prep.UnclearOrientationCount > 0 || roundingCrossingCount > 0 || negativeWindingCount > 0) {
                var msgs = new List<string>(4);
                if (openCount > 0)
                    msgs.Add(openCount + " slice plane(s) produced open chains or non-manifold junctions.");
                if (prep.UnclearOrientationCount > 0)
                    msgs.Add(FormatOrientationWarning(prep.UnclearOrientationCount));
                if (negativeWindingCount > 0)
                    msgs.Add(negativeWindingCount + " slice plane(s) had a negative-winding region that was dropped.");
                if (roundingCrossingCount > 0)
                    msgs.Add(roundingCrossingCount + " slice plane(s) had a ring crossing after rounding.");
                Status = openCount > 0 ? MeshSlicerStatus.OpenOrNonManifoldSlice : MeshSlicerStatus.CompletedWithWarnings;
                Error = string.Join(" ", msgs);
            } else {
                Status = MeshSlicerStatus.Success;
                Error = "";
            }
            return Status;
        }

        private static string FormatOrientationWarning(int unclearCount)
        {
            return unclearCount == 1
                ? "1 closed part has unclear orientation (partly inside, partly outside other solids) and was left unchanged."
                : unclearCount + " closed parts have unclear orientation (partly inside, partly outside other solids) and were left unchanged.";
        }

        private sealed class volatileBool
        {
            public volatile bool Value;
        }

        private bool IsCancelled(object? cancelLock)
        {
            ProgressCancel? c = Cancel;
            if (c == null)
                return false;
            if (cancelLock == null)
                return c.Cancelled();
            lock (cancelLock)
                return c.Cancelled();
        }

        private MeshSlicerStatus Fail(MeshSlicerStatus status, string message)
        {
            Status = status;
            Error = message;
            PlaneFrame = Frame3d.Identity;
            Layers = new List<SliceLayer2d>();
            OpenSliceCount = 0;
            TotalSegmentCount = 0;
            TurnedPartCount = 0;
            return status;
        }

        private bool BuildSliceHeights(
            int exp,
            double originH,
            double hMinRel,
            double hMaxRel,
            out double[] worldHeights,
            out double[] sliceHRel)
        {
            if (SliceHeights != null) {
                int n = SliceHeights.Length;
                worldHeights = (double[])SliceHeights.Clone();
                Array.Sort(worldHeights);
                sliceHRel = new double[n];
                for (int i = 0; i < n; ++i) {
                    double hs = ScaleByPow2(worldHeights[i], -exp);
                    sliceHRel[i] = originH == 0.0 ? hs : hs - originH;
                }
                return true;
            }

            if (SliceCount > 0) {
                double span = hMaxRel - hMinRel;
                worldHeights = new double[SliceCount];
                sliceHRel = new double[SliceCount];
                for (int k = 0; k < SliceCount; ++k) {
                    double hr = hMinRel + span * ((k + 0.5) / SliceCount);
                    sliceHRel[k] = hr;
                    worldHeights[k] = ScaleByPow2(originH == 0.0 ? hr : hr + originH, exp);
                }
                return true;
            }

            double stepS = ScaleByPow2(SliceStep, -exp);
            if (!(stepS > 0.0) || !MathUtil.IsFinite(stepS)) {
                Fail(MeshSlicerStatus.InvalidInput, "SliceStep is too small or overflows relative to the mesh scale.");
                worldHeights = Array.Empty<double>();
                sliceHRel = Array.Empty<double>();
                return false;
            }

            double totalSpan = hMaxRel - hMinRel;
            if (!(totalSpan > 0.0)) {
                worldHeights = Array.Empty<double>();
                sliceHRel = Array.Empty<double>();
                return true;
            }

            double estCount = totalSpan / stepS;
            if (!MathUtil.IsFinite(estCount) || estCount > MaxSlices + 1.0) {
                Fail(MeshSlicerStatus.InvalidInput, "Uniform SliceStep generates more planes than MaxSlices (" + MaxSlices + ").");
                worldHeights = Array.Empty<double>();
                sliceHRel = Array.Empty<double>();
                return false;
            }

            var wList = new List<double>();
            var rList = new List<double>();
            for (int k = 0; ; ++k) {
                double hr = hMinRel + (k + 0.5) * stepS;
                if (hr >= hMaxRel)
                    break;
                if (rList.Count >= MaxSlices) {
                    Fail(MeshSlicerStatus.InvalidInput, "Uniform SliceStep exceeds MaxSlices (" + MaxSlices + ").");
                    worldHeights = Array.Empty<double>();
                    sliceHRel = Array.Empty<double>();
                    return false;
                }
                rList.Add(hr);
                wList.Add(ScaleByPow2(originH == 0.0 ? hr : hr + originH, exp));
            }

            worldHeights = wList.ToArray();
            sliceHRel = rList.ToArray();
            return true;
        }

        private static void EmitSegment(
            TriEntry tr,
            double[] vh,
            double hRel,
            bool[]? triFlipped,
            List<SliceSeg> segs)
        {
            // Exact symbolic perturbation: vertex is above (+) iff vh >= hRel, below (-) iff vh < hRel.
            bool a0 = vh[tr.V0] >= hRel;
            bool a1 = vh[tr.V1] >= hRel;
            bool a2 = vh[tr.V2] >= hRel;

            int loneV, vB, vC;
            int eLoneB, eLoneC;
            bool loneAbove;

            if (a0 != a1 && a0 != a2) {
                loneV = tr.V0; vB = tr.V1; vC = tr.V2;
                eLoneB = tr.E0; eLoneC = tr.E2;
                loneAbove = a0;
            } else if (a1 != a0 && a1 != a2) {
                loneV = tr.V1; vB = tr.V2; vC = tr.V0;
                eLoneB = tr.E1; eLoneC = tr.E0;
                loneAbove = a1;
            } else if (a2 != a0 && a2 != a1) {
                loneV = tr.V2; vB = tr.V0; vC = tr.V1;
                eLoneB = tr.E2; eLoneC = tr.E1;
                loneAbove = a2;
            } else {
                return;
            }

            // Canonical vertex order (VLo < VHi) ensures adjacent triangles compute bit-identical edge intersections.
            int lbLo = loneV < vB ? loneV : vB;
            int lbHi = loneV < vB ? vB : loneV;
            int lcLo = loneV < vC ? loneV : vC;
            int lcHi = loneV < vC ? vC : loneV;

            // Right-hand rule with outward-oriented triangle (loneV, vB, vC):
            // interior lies on the LEFT of the directed segment (outer rings CCW, hole rings CW).
            // Reversing a triangle's winding swaps eLoneB and eLoneC, equivalent to toggling loneAbove.
            if (triFlipped != null && triFlipped[tr.Tid])
                loneAbove = !loneAbove;

            if (loneAbove) {
                segs.Add(new SliceSeg {
                    SrcEid = eLoneB, DstEid = eLoneC, TriId = tr.Tid,
                    VLo = lbLo, VHi = lbHi, DstVLo = lcLo, DstVHi = lcHi
                });
            } else {
                segs.Add(new SliceSeg {
                    SrcEid = eLoneC, DstEid = eLoneB, TriId = tr.Tid,
                    VLo = lcLo, VHi = lcHi, DstVLo = lbLo, DstVHi = lbHi
                });
            }
        }

        private ResolveOutcome StitchAndNestLayer(
            double worldH,
            double hRel,
            int exp,
            double originU,
            double originV,
            double[] vu,
            double[] vv,
            double[] vh,
            List<SliceSeg> segs,
            WorkerScratch scratch,
            object? cancelLock,
            volatileBool cancelledFlag,
            out SliceLayer2d layer,
            out bool isOpenOrNonManifold,
            out bool hasRoundingCrossing,
            out bool hasNegativeWinding)
        {
            isOpenOrNonManifold = false;
            hasRoundingCrossing = false;
            hasNegativeWinding = false;
            segs.Sort(CompareSliceSeg);

            Dictionary<int, int> outStart = scratch.OutStart;
            Dictionary<int, int> outCount = scratch.OutCount;
            Dictionary<int, int> inDeg = scratch.InDeg;
            outStart.Clear();
            outCount.Clear();
            inDeg.Clear();

            int n = segs.Count;
            for (int i = 0; i < n; ++i) {
                int src = segs[i].SrcEid;
                int dst = segs[i].DstEid;
                if (!outCount.TryGetValue(src, out int oc)) {
                    outStart[src] = i;
                    outCount[src] = 1;
                } else {
                    outCount[src] = oc + 1;
                    isOpenOrNonManifold = true; // Multiple outgoing segments on one mesh edge.
                }
                inDeg.TryGetValue(dst, out int ic);
                inDeg[dst] = ic + 1;
            }

            if (!isOpenOrNonManifold) {
                foreach (var kv in outCount) {
                    if (!inDeg.TryGetValue(kv.Key, out int ic) || ic != kv.Value) {
                        isOpenOrNonManifold = true;
                        break;
                    }
                }
                if (!isOpenOrNonManifold && inDeg.Count != outCount.Count)
                    isOpenOrNonManifold = true;
            }

            List<bool> used = scratch.Used;
            used.Clear();
            for (int i = 0; i < n; ++i)
                used.Add(false);

            List<PolyLine2d> openChains = scratch.OpenChains;
            openChains.Clear();
            List<RingInfo> rings = scratch.Rings;
            rings.Clear();

            // 1. Trace open chains first (starting from vertices with outDeg > inDeg in canonical segment order).
            for (int i = 0; i < n; ++i) {
                if (used[i])
                    continue;
                int src = segs[i].SrcEid;
                inDeg.TryGetValue(src, out int ic);
                if (outCount[src] <= ic)
                    continue;
                TraceChain(i, segs, used, outStart, outCount, scratch, hRel, exp, originU, originV, vu, vv, vh, rings, openChains, ref isOpenOrNonManifold);
            }

            // 2. Trace remaining closed loops (and any residual open chains on non-manifold junctions).
            for (int i = 0; i < n; ++i) {
                if (used[i])
                    continue;
                TraceChain(i, segs, used, outStart, outCount, scratch, hRel, exp, originU, originV, vu, vv, vh, rings, openChains, ref isOpenOrNonManifold);
            }

            var outPolys = new List<GeneralPolygon2d>();
            double netAreaS = 0.0;
            if (rings.Count > 0) {
                rings.Sort(CompareRingInfo);
                MergeCoincidentRings(rings);

                // Nest every ring into the smallest strictly enclosing ring before it and accumulate exact external winding.
                for (int i = 0; i < rings.Count; ++i) {
                    RingInfo ri = rings[i];
                    ri.Parent = -1;
                    ri.Depth = 0;
                    int extW = 0;
                    for (int j = i - 1; j >= 0; --j) {
                        RingInfo rj = rings[j];
                        if (!ContainsBox(rj.BoundsS, ri.BoundsS))
                            continue;
                        if (IsRingInsideRing(rj.ScaledPoly, ri.ScaledPoly)) {
                            if (ri.Parent < 0) {
                                ri.Parent = j;
                                ri.Depth = rj.Depth + 1;
                            }
                            if (rj.Directions == 3)
                                extW += (rj.Depth & 1) == 0 ? 1 : -1;
                            else
                                extW += rj.SignedAreaS > 0.0 ? rj.PosCount : -rj.NegCount;
                        }
                    }
                    ri.ExtWinding = extW;
                    // One ring in both directions, within a ring of one direction (an outer shell on a cavity wall):
                    // opposite directions cancel pair-by-pair; if net == 0 drop it, otherwise keep the excess multiplicity.
                    // Without such a ring around them (a surface stored with both sides) they count once.
                    if (ri.Directions == 3 && ri.Parent >= 0 && rings[ri.Parent].Directions != 3) {
                        int net = ri.PosCount - ri.NegCount;
                        if (net == 0) {
                            rings.RemoveAt(i--);
                            continue;
                        }
                        if (net > 0) {
                            if (ri.SignedAreaS < 0.0) {
                                ri.ScaledPoly.Reverse();
                                ri.WorldPoly.Reverse();
                                ri.SignedAreaS = -ri.SignedAreaS;
                            }
                            ri.Directions = 1;
                            ri.PosCount = net;
                            ri.NegCount = 0;
                        } else {
                            if (ri.SignedAreaS > 0.0) {
                                ri.ScaledPoly.Reverse();
                                ri.WorldPoly.Reverse();
                                ri.SignedAreaS = -ri.SignedAreaS;
                            }
                            ri.Directions = 2;
                            ri.PosCount = 0;
                            ri.NegCount = -net;
                        }
                    }
                    rings[i] = ri;
                }

                if (rings.Count > 0 && NeedsExact2dResolve(rings)) {
                    ResolveOutcome outcome = ResolveRingsExact2d(
                        rings, exp, originU, originV, MaxSegmentsPerSlice, cancelLock, cancelledFlag,
                        out outPolys, out netAreaS, out hasRoundingCrossing, out hasNegativeWinding);
                    if (outcome != ResolveOutcome.Ok) {
                        layer = new SliceLayer2d(worldH, new List<GeneralPolygon2d>(), 0.0, new List<PolyLine2d>(), 0);
                        return outcome;
                    }
                } else {
                    // Direct bit-identical fast path for clean single bodies, clean hollow bodies, and bodies that only touch.
                    if (rings.Count > 1 && (originU != 0.0 || originV != 0.0) && HasWorldProperInterRingCrossing(rings, exp))
                        hasRoundingCrossing = true;
                    for (int i = 0; i < rings.Count; ++i)
                        netAreaS += (rings[i].Depth & 1) == 0 ? rings[i].AbsAreaS : -rings[i].AbsAreaS;

                    // Emit even-depth rings as outer GeneralPolygon2d entries and odd-depth rings as their holes.
                    var polyByRingIdx = new Dictionary<int, GeneralPolygon2d>(rings.Count);
                    for (int i = 0; i < rings.Count; ++i) {
                        if ((rings[i].Depth & 1) != 0)
                            continue;
                        Polygon2d outer = rings[i].WorldPoly;
                        if (rings[i].SignedAreaS < 0.0)
                            outer.Reverse();
                        var gp = new GeneralPolygon2d(outer);
                        polyByRingIdx[i] = gp;
                        outPolys.Add(gp);
                    }
                    for (int i = 0; i < rings.Count; ++i) {
                        if ((rings[i].Depth & 1) == 0)
                            continue;
                        int pIdx = rings[i].Parent;
                        if (pIdx >= 0 && polyByRingIdx.TryGetValue(pIdx, out GeneralPolygon2d? parentPoly)) {
                            Polygon2d hole = rings[i].WorldPoly;
                            if (rings[i].SignedAreaS > 0.0)
                                hole.Reverse();
                            parentPoly.AddHole(hole, bCheckContainment: false, bCheckOrientation: false);
                        } else {
                            Polygon2d fallbackOuter = rings[i].WorldPoly;
                            if (rings[i].SignedAreaS < 0.0)
                                fallbackOuter.Reverse();
                            outPolys.Add(new GeneralPolygon2d(fallbackOuter));
                        }
                    }
                }
            }

            double worldArea = ScaleAreaByPow2(netAreaS, exp);
            var outOpen = openChains.Count > 0 ? new List<PolyLine2d>(openChains) : new List<PolyLine2d>();
            layer = new SliceLayer2d(worldH, outPolys, worldArea, outOpen, n);
            return ResolveOutcome.Ok;
        }

        private static void TraceChain(
            int startSegIdx,
            List<SliceSeg> segs,
            List<bool> used,
            Dictionary<int, int> outStart,
            Dictionary<int, int> outCount,
            WorkerScratch scratch,
            double hRel,
            int exp,
            double originU,
            double originV,
            double[] vu,
            double[] vv,
            double[] vh,
            List<RingInfo> rings,
            List<PolyLine2d> openChains,
            ref bool isOpenOrNonManifold)
        {
            List<int> eids = scratch.ChainEids;
            List<int> vLo = scratch.ChainVLo;
            List<int> vHi = scratch.ChainVHi;
            eids.Clear();
            vLo.Clear();
            vHi.Clear();

            int startEid = segs[startSegIdx].SrcEid;
            int minEid = startEid;
            int curSegIdx = startSegIdx;
            bool closed = false;

            while (true) {
                used[curSegIdx] = true;
                SliceSeg seg = segs[curSegIdx];
                if (seg.SrcEid < minEid)
                    minEid = seg.SrcEid;
                eids.Add(seg.SrcEid);
                vLo.Add(seg.VLo);
                vHi.Add(seg.VHi);

                int nextEid = seg.DstEid;
                if (nextEid == startEid) {
                    closed = true;
                    break;
                }

                if (!outStart.TryGetValue(nextEid, out int nextStart)) {
                    // Open end.
                    eids.Add(nextEid);
                    vLo.Add(seg.DstVLo);
                    vHi.Add(seg.DstVHi);
                    isOpenOrNonManifold = true;
                    break;
                }

                int nextCount = outCount[nextEid];
                int chosen = -1;
                for (int k = 0; k < nextCount; ++k) {
                    int cand = nextStart + k;
                    if (!used[cand]) {
                        chosen = cand;
                        break;
                    }
                }
                if (chosen < 0) {
                    // Reached an already-exhausted junction without returning to startEid.
                    eids.Add(nextEid);
                    vLo.Add(seg.DstVLo);
                    vHi.Add(seg.DstVHi);
                    isOpenOrNonManifold = true;
                    break;
                }
                curSegIdx = chosen;
            }

            List<Vector2d> ringS = scratch.RingScaled;
            List<Vector2d> ringW = scratch.RingWorld;
            ringS.Clear();
            ringW.Clear();

            for (int i = 0; i < eids.Count; ++i) {
                Vector2d ps = InterpolateEdge2d(vLo[i], vHi[i], hRel, vu, vv, vh);
                if (ringS.Count == 0 || ringS[ringS.Count - 1] != ps) {
                    ringS.Add(ps);
                    ringW.Add(ToWorld2d(ps, exp, originU, originV));
                }
            }

            if (!closed) {
                if (ringW.Count >= 2)
                    openChains.Add(new PolyLine2d(ringW));
                return;
            }

            while (ringS.Count > 1 && ringS[ringS.Count - 1] == ringS[0]) {
                ringS.RemoveAt(ringS.Count - 1);
                ringW.RemoveAt(ringW.Count - 1);
            }

            if (ringS.Count < 3)
                return; // Zero-area single-vertex or collinear grazing contact on a manifold mesh.

            double signedAreaS = ShiftedSignedArea(ringS);
            if (signedAreaS == 0.0 || !MathUtil.IsFinite(signedAreaS))
                return;

            AxisAlignedBox2d boundsS = AxisAlignedBox2d.Empty;
            Vector2d lexMin = ringS[0];
            for (int i = 0; i < ringS.Count; ++i) {
                Vector2d p = ringS[i];
                boundsS.Contain(p);
                if (p.x < lexMin.x || (p.x == lexMin.x && p.y < lexMin.y))
                    lexMin = p;
            }

            rings.Add(new RingInfo {
                WorldPoly = new Polygon2d(ringW),
                ScaledPoly = new Polygon2d(ringS),
                BoundsS = boundsS,
                SignedAreaS = signedAreaS,
                AbsAreaS = Math.Abs(signedAreaS),
                LexMinS = lexMin,
                MinEid = minEid,
                Parent = -1,
                Depth = 0
            });
        }

        private static Vector2d InterpolateEdge2d(int lo, int hi, double hRel, double[] vu, double[] vv, double[] vh)
        {
            double h0 = vh[lo];
            double h1 = vh[hi];
            if (h0 == hRel)
                return new Vector2d(vu[lo], vv[lo]);
            if (h1 == hRel)
                return new Vector2d(vu[hi], vv[hi]);
            double t = MathUtil.Clamp((hRel - h0) / (h1 - h0), 0.0, 1.0);
            double u = vu[lo] + t * (vu[hi] - vu[lo]);
            double v = vv[lo] + t * (vv[hi] - vv[lo]);
            return new Vector2d(u, v);
        }

        private static Vector2d ToWorld2d(Vector2d ps, int exp, double originU, double originV)
        {
            double u = originU == 0.0 ? ps.x : originU + ps.x;
            double v = originV == 0.0 ? ps.y : originV + ps.y;
            return new Vector2d(ScaleByPow2(u, exp), ScaleByPow2(v, exp));
        }

        private static double ShiftedSignedArea(List<Vector2d> pts)
        {
            Vector2d p0 = pts[0];
            double sum = 0.0;
            int n = pts.Count;
            for (int i = 1; i < n - 1; ++i) {
                double ax = pts[i].x - p0.x;
                double ay = pts[i].y - p0.y;
                double bx = pts[i + 1].x - p0.x;
                double by = pts[i + 1].y - p0.y;
                sum += ax * by - ay * bx;
            }
            return 0.5 * sum;
        }

        private static bool ContainsBox(AxisAlignedBox2d outer, AxisAlignedBox2d inner)
        {
            return inner.Min.x >= outer.Min.x && inner.Max.x <= outer.Max.x &&
                   inner.Min.y >= outer.Min.y && inner.Max.y <= outer.Max.y;
        }

        // a point this near a ring (relative to the ring's size, and to the rounding of its coordinates) is on it: the points of coincident
        // walls differ by the rounding of the cuts
        private const double RingTolerance = 1e-12;

        // one of each set of rings that run along the same curve (coincident shells), in either direction; Directions tells which were there
        // and PosCount / NegCount carry how many rings were merged in each direction.
        private static void MergeCoincidentRings(List<RingInfo> rings)
        {
            for (int i = 0; i < rings.Count; ++i) {
                RingInfo ri = rings[i];
                bool pos = ri.SignedAreaS > 0.0;
                ri.Directions = pos ? 1 : 2;
                ri.PosCount = pos ? 1 : 0;
                ri.NegCount = pos ? 0 : 1;
                rings[i] = ri;
                for (int j = 0; j < i; ++j) {
                    RingInfo rj = rings[j];
                    if (!RingsCoincide(rj, ri))
                        continue;
                    rj.Directions |= ri.Directions;
                    rj.PosCount += ri.PosCount;
                    rj.NegCount += ri.NegCount;
                    rings[j] = rj;
                    rings.RemoveAt(i--);
                    break;
                }
            }
        }

        // (the vertices are scaled into [-2, 2] before anything else, so this bounds their rounding; the ring coordinates of a tilted
        // direction are centred and no longer show how large the input coordinates were)
        private static double ToleranceOf(AxisAlignedBox2d box) =>
            RingTolerance * Math.Max(box.Width, box.Height) + 16 * MathUtil.Epsilon;

        private static bool RingsCoincide(in RingInfo a, in RingInfo b)
        {
            double tol = ToleranceOf(a.BoundsS);
            return Math.Abs(a.BoundsS.Min.x - b.BoundsS.Min.x) <= tol && Math.Abs(a.BoundsS.Min.y - b.BoundsS.Min.y) <= tol &&
                   Math.Abs(a.BoundsS.Max.x - b.BoundsS.Max.x) <= tol && Math.Abs(a.BoundsS.Max.y - b.BoundsS.Max.y) <= tol &&
                   RunsAlong(a.ScaledPoly, b.ScaledPoly, tol) && RunsAlong(b.ScaledPoly, a.ScaledPoly, tol);
        }

        // every vertex and edge midpoint of ring is on other. Each point is searched from where the last one was found, so rings that
        // coincide cost linear time, in either direction
        private static bool RunsAlong(Polygon2d ring, Polygon2d other, double tol)
        {
            int n = ring.VertexCount, hint = 0;
            for (int i = 0; i < n; ++i)
                if (!IsOnRing(other, ring[i], tol, ref hint) || !IsOnRing(other, 0.5 * (ring[i] + ring[(i + 1) % n]), tol, ref hint))
                    return false;
            return true;
        }

        // is p on an edge of ring; the edges are searched outwards from hint, which gets the edge found
        private static bool IsOnRing(Polygon2d ring, Vector2d p, double tol, ref int hint)
        {
            int n = ring.VertexCount;
            for (int k = 0; k < n; ++k) {
                int step = (k + 1) / 2;
                int i = ((k & 1) != 0 ? hint + step : hint - step + n) % n;
                Vector2d a = ring[i], b = ring[(i + 1) % n];
                if (p.x < Math.Min(a.x, b.x) - tol || p.x > Math.Max(a.x, b.x) + tol || p.y < Math.Min(a.y, b.y) - tol || p.y > Math.Max(a.y, b.y) + tol)
                    continue;
                if (new Segment2d(a, b).DistanceSquared(p) <= tol * tol) {
                    hint = i;
                    return true;
                }
            }
            return false;
        }

        private static bool IsRingInsideRing(Polygon2d outer, Polygon2d inner)
        {
            int n = inner.VertexCount;
            for (int i = 0; i < n; ++i) {
                int cls = PointInPolygonExact(outer, inner[i]);
                if (cls > 0)
                    return true;
                if (cls < 0)
                    return false;
            }
            // all vertices are on the outer ring: the first edge that leaves it decides (a rounded midpoint of a shared edge falls beside it)
            double tol = ToleranceOf(outer.GetBounds());
            int hint = 0;
            for (int i = 0; i < n; ++i) {
                Vector2d mid = 0.5 * (inner[i] + inner[(i + 1) % n]);
                if (IsOnRing(outer, mid, tol, ref hint))
                    continue;
                int cls = PointInPolygonExact(outer, mid);
                if (cls > 0)
                    return true;
                if (cls < 0)
                    return false;
            }
            return false;
        }

        private static int PointInPolygonExact(Polygon2d poly, Vector2d p)
        {
            int winding = 0;
            int n = poly.VertexCount;
            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[i];
                Vector2d b = poly[(i + 1) % n];
                int orient = ExactPredicates.Orient2d(a, b, p);
                if (orient == 0 && OnSegmentBox(a, b, p))
                    return 0;
                if (a.y <= p.y) {
                    if (b.y > p.y && orient > 0)
                        winding++;
                } else {
                    if (b.y <= p.y && orient < 0)
                        winding--;
                }
            }
            return winding != 0 ? 1 : -1;
        }

        private static bool OnSegmentBox(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        private static int UpperBound(double[] sorted, double value)
        {
            int lo = 0;
            int hi = sorted.Length;
            while (lo < hi) {
                int mid = lo + ((hi - lo) >> 1);
                if (sorted[mid] <= value)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            return lo;
        }

        private static int ChunkOf(int layerIdx, int[] chunkStart, int chunkCount)
        {
            int lo = 0;
            int hi = chunkCount - 1;
            while (lo < hi) {
                int mid = (lo + hi + 1) >> 1;
                if (chunkStart[mid] <= layerIdx)
                    lo = mid;
                else
                    hi = mid - 1;
            }
            return lo;
        }

        private static int CompareTriEntry(TriEntry a, TriEntry b)
        {
            int c = a.HMin.CompareTo(b.HMin);
            return c != 0 ? c : a.Tid.CompareTo(b.Tid);
        }

        private static int CompareSliceSeg(SliceSeg a, SliceSeg b)
        {
            int c = a.SrcEid.CompareTo(b.SrcEid);
            if (c != 0) return c;
            c = a.DstEid.CompareTo(b.DstEid);
            return c != 0 ? c : a.TriId.CompareTo(b.TriId);
        }

        private static int CompareRingInfo(RingInfo a, RingInfo b)
        {
            int c = b.AbsAreaS.CompareTo(a.AbsAreaS);
            if (c != 0) return c;
            c = a.LexMinS.x.CompareTo(b.LexMinS.x);
            if (c != 0) return c;
            c = a.LexMinS.y.CompareTo(b.LexMinS.y);
            if (c != 0) return c;
            return a.MinEid.CompareTo(b.MinEid);
        }

        private static bool TryBuildOrthonormalBasis(
            Vector3d rawDir,
            out Vector3d uAxis,
            out Vector3d vAxis,
            out Vector3d nAxis,
            out int exactAxisKind)
        {
            exactAxisKind = 0;
            if (rawDir.x == 0.0 && rawDir.y == 0.0 && rawDir.z != 0.0) {
                if (rawDir.z > 0.0) {
                    exactAxisKind = 3;
                    uAxis = Vector3d.AxisX; vAxis = Vector3d.AxisY; nAxis = Vector3d.AxisZ;
                } else {
                    exactAxisKind = -3;
                    uAxis = Vector3d.AxisY; vAxis = Vector3d.AxisX; nAxis = -Vector3d.AxisZ;
                }
                return true;
            }
            if (rawDir.y == 0.0 && rawDir.z == 0.0 && rawDir.x != 0.0) {
                if (rawDir.x > 0.0) {
                    exactAxisKind = 1;
                    uAxis = Vector3d.AxisY; vAxis = Vector3d.AxisZ; nAxis = Vector3d.AxisX;
                } else {
                    exactAxisKind = -1;
                    uAxis = Vector3d.AxisZ; vAxis = Vector3d.AxisY; nAxis = -Vector3d.AxisX;
                }
                return true;
            }
            if (rawDir.x == 0.0 && rawDir.z == 0.0 && rawDir.y != 0.0) {
                if (rawDir.y > 0.0) {
                    exactAxisKind = 2;
                    uAxis = Vector3d.AxisZ; vAxis = Vector3d.AxisX; nAxis = Vector3d.AxisY;
                } else {
                    exactAxisKind = -2;
                    uAxis = Vector3d.AxisX; vAxis = Vector3d.AxisZ; nAxis = -Vector3d.AxisY;
                }
                return true;
            }

            if (!TrySafeNormalize(rawDir, out nAxis)) {
                uAxis = Vector3d.Zero;
                vAxis = Vector3d.Zero;
                return false;
            }

            Vector3d pick = Math.Abs(nAxis.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d ortho = pick - pick.Dot(nAxis) * nAxis;
            TrySafeNormalize(ortho, out uAxis);
            TrySafeNormalize(nAxis.Cross(uAxis), out vAxis);
            return true;
        }

        private static void ProjectExactAxis(Vector3d p, int axisKind, out double u, out double v, out double h)
        {
            switch (axisKind) {
                case 3:  u = p.x; v = p.y; h = p.z; return;
                case -3: u = p.y; v = p.x; h = -p.z; return;
                case 1:  u = p.y; v = p.z; h = p.x; return;
                case -1: u = p.z; v = p.y; h = -p.x; return;
                case 2:  u = p.z; v = p.x; h = p.y; return;
                default: u = p.x; v = p.z; h = -p.y; return;
            }
        }

        internal static bool TrySafeNormalize(Vector3d vec, out Vector3d unit)
        {
            double maxC = Math.Max(Math.Abs(vec.x), Math.Max(Math.Abs(vec.y), Math.Abs(vec.z)));
            if (maxC == 0.0 || !MathUtil.IsFinite(maxC)) {
                unit = Vector3d.Zero;
                return false;
            }
            if (vec.LengthSquared == 1.0) {
                unit = vec;
                return true;
            }
            int exp = MathUtil.FloorLog2(maxC);
            Vector3d scaled = new Vector3d(
                ScaleByPow2(vec.x, -exp),
                ScaleByPow2(vec.y, -exp),
                ScaleByPow2(vec.z, -exp));
            unit = scaled / scaled.Length;
            return true;
        }

        internal static double ScaleByPow2(double v, int exp)
        {
            if (v == 0.0 || exp == 0)
                return v;
            while (exp > 1023) {
                v *= BitConverter.Int64BitsToDouble((long)(1023 + 1023) << 52);
                exp -= 1023;
            }
            while (exp < -1022) {
                v *= BitConverter.Int64BitsToDouble((long)(-1022 + 1023) << 52);
                exp += 1022;
            }
            return v * BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }

        internal static double ScaleAreaByPow2(double areaS, int exp)
        {
            if (areaS == 0.0 || exp == 0)
                return areaS;
            double v = areaS;
            int e = exp;
            while (e > 511) {
                v *= BitConverter.Int64BitsToDouble((long)(1022 + 1023) << 52);
                e -= 511;
            }
            while (e < -511) {
                v *= BitConverter.Int64BitsToDouble((long)(-1022 + 1023) << 52);
                e += 511;
            }
            return v * BitConverter.Int64BitsToDouble((long)(2 * e + 1023) << 52);
        }
    }
}
