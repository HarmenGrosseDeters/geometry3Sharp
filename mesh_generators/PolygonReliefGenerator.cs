// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    /// <summary> Elevation curve profile for <see cref="PolygonReliefGenerator"/>. </summary>
    public enum ReliefBevelProfile
    {
        /// <summary> Straight chamfer: <c>h(u) = u</c>. </summary>
        Linear = 0,
        /// <summary> Rounded quarter-circle dome bevel: <c>h(u) = sqrt(u * (2 - u))</c>. </summary>
        QuarterCircle = 1,
        /// <summary> Smooth S-curve bevel: <c>h(u) = u^2 * (3 - 2u)</c>. </summary>
        SmoothStep = 2,
        /// <summary> Steep carved-rock ledge profile: <c>h(u) = 1 - (1 - u)^3</c>. </summary>
        SteepRock = 3
    }

    /// <summary> Outcome status of <see cref="PolygonReliefGenerator"/>. </summary>
    public enum PolygonReliefStatus
    {
        /// <summary> <see cref="PolygonReliefGenerator.Compute"/> has not been called yet. </summary>
        NotComputed = 0,
        /// <summary> Valid relief mesh built and verified. </summary>
        Success = 1,
        /// <summary> Input polygon or parameter is null, non-finite, or out of valid range. </summary>
        InvalidInput = 2,
        /// <summary> Underlying <see cref="StraightSkeleton2d"/> computation failed or refused. </summary>
        SkeletonFailed = 3,
        /// <summary> A sliced skeleton face, flat top loop, or back cap could not be triangulated cleanly. </summary>
        TriangulationFailed = 4,
        /// <summary> Assembled mesh failed the strict cleanliness verification gate. </summary>
        MeshNotClean = 5,
        /// <summary> Computation was cancelled via <see cref="PolygonReliefGenerator.Cancellation"/>. </summary>
        Cancelled = 6
    }

    /// <summary>
    /// Builds curved multi-step 2.5D relief bevel meshes (<see cref="DMesh3"/>) over a <see cref="GeneralPolygon2d"/>
    /// (with arbitrary holes) by slicing its exact <see cref="StraightSkeleton2d"/> faces along constant-time isolines.
    /// <para>
    /// Triangle groups: <c>0</c> = flat top cap (when present), <c>1</c> = curved bevel rim, <c>2</c> = back cap
    /// (when <see cref="IncludeBackCap"/> is <c>true</c>). Includes smooth outward normals, planar UVs, and
    /// crease-depth ambient-occlusion vertex colors. When <see cref="IncludeBackCap"/> is <c>true</c>, <see cref="PolygonReliefStatus.Success"/>
    /// requires <see cref="MeshRobustRepair.NotCleanReason(DMesh3, bool)"/> == <c>""</c>.
    /// </para>
    /// <para>
    /// Guarantees: deterministic and <c>2^k</c> scale-invariant (scaling polygon, <see cref="BevelWidth"/>, and
    /// <see cref="Height"/> identically); zero platform transcendental functions. Instances may be reused across
    /// calls to <see cref="Compute"/>; instances are not thread safe.
    /// </para>
    /// </summary>
    public sealed class PolygonReliefGenerator
    {
        /// <summary> Triangle group ID for the flat top cap at <c>z = Height</c>. </summary>
        public const int FlatTopGroupId = 0;

        /// <summary> Triangle group ID for the curved bevel rim faces. </summary>
        public const int BevelRimGroupId = 1;

        /// <summary> Triangle group ID for the optional back cap at <c>z = 0</c>. </summary>
        public const int BackCapGroupId = 2;

        /// <summary> Maximum allowed value of <see cref="ProfileSteps"/>. </summary>
        public const int MaxProfileSteps = 1024;

        /// <summary> Input polygon with optional holes (takes precedence over <see cref="Polygon"/> when both are set). </summary>
        public GeneralPolygon2d? GeneralPolygon { get; set; }

        /// <summary> Input simple polygon (used when <see cref="GeneralPolygon"/> is null). </summary>
        public Polygon2d? Polygon { get; set; }

        /// <summary> Horizontal bevel inset width (skeleton truncation distance; must be finite and <c>&gt; 0</c>). </summary>
        public double BevelWidth { get; set; } = 1.0;

        /// <summary> Vertical relief elevation at <c>u = 1</c> (must be finite and <c>&gt; 0</c>). </summary>
        public double Height { get; set; } = 1.0;

        /// <summary> Number of bevel elevation bands (in <c>[1, MaxProfileSteps]</c>). </summary>
        public int ProfileSteps { get; set; } = 4;

        /// <summary> Built-in bevel elevation profile used when <see cref="CustomProfileF"/> is null. </summary>
        public ReliefBevelProfile Profile { get; set; } = ReliefBevelProfile.QuarterCircle;

        /// <summary>
        /// Optional custom elevation profile mapping normalized depth <c>u ∈ [0, 1]</c> to a finite, non-negative
        /// normalized height. Base vertices (<c>t &lt;= 0</c>) are always clamped to <c>z = 0</c> so watertight
        /// closure with the optional back cap is preserved.
        /// </summary>
        public Func<double, double>? CustomProfileF { get; set; }

        /// <summary> When <c>true</c>, closes the underside at <c>z = 0</c> (group <see cref="BackCapGroupId"/>) and enforces full watertight cleanliness. </summary>
        public bool IncludeBackCap { get; set; } = false;

        /// <summary> Uniform planar UV scale multiplier applied as <c>(x * UvScale, y * UvScale)</c>. </summary>
        public double UvScale { get; set; } = 1.0;

        /// <summary> Optional cancellation token checked during computation. </summary>
        public CancellationToken Cancellation { get; set; } = default;

        /// <summary> Status of the most recent <see cref="Compute"/> call. </summary>
        public PolygonReliefStatus Status { get; private set; } = PolygonReliefStatus.NotComputed;

        /// <summary> Concrete error or refusal message when <see cref="Status"/> is not <see cref="PolygonReliefStatus.Success"/>. </summary>
        public string Error { get; private set; } = "";

        /// <summary> Generated relief <see cref="DMesh3"/> on success; null otherwise. </summary>
        public DMesh3? Result { get; private set; }

        /// <summary> Maximum Z height actually achieved on <see cref="Result"/>. </summary>
        public double MaxHeight { get; private set; }

        /// <summary> <c>true</c> iff truncation at <see cref="BevelWidth"/> left a non-empty flat top cap. </summary>
        public bool HasFlatTop { get; private set; }

        /// <summary>
        /// Computes (or recomputes) the relief mesh. Resets all output properties on each call so an instance can be
        /// reused safely.
        /// </summary>
        /// <returns> <c>true</c> iff <see cref="Status"/> is <see cref="PolygonReliefStatus.Success"/>. </returns>
        public bool Compute()
        {
            ResetOutputs();

            if (Cancellation.IsCancellationRequested)
                return Fail(PolygonReliefStatus.Cancelled, "Computation was cancelled.");

            GeneralPolygon2d? poly = GeneralPolygon;
            if (poly == null) {
                if (Polygon == null)
                    return Fail(PolygonReliefStatus.InvalidInput, "Either GeneralPolygon or Polygon must be provided.");
                poly = new GeneralPolygon2d(Polygon);
            }
            if (poly.Outer == null || poly.Outer.VertexCount < 3)
                return Fail(PolygonReliefStatus.InvalidInput, "Polygon outer ring must have at least 3 vertices.");

            if (!MathUtil.IsFinite(BevelWidth) || BevelWidth <= 0.0)
                return Fail(PolygonReliefStatus.InvalidInput, "BevelWidth must be finite and strictly positive.");
            if (!MathUtil.IsFinite(Height) || Height <= 0.0)
                return Fail(PolygonReliefStatus.InvalidInput, "Height must be finite and strictly positive.");
            if (ProfileSteps < 1 || ProfileSteps > MaxProfileSteps)
                return Fail(PolygonReliefStatus.InvalidInput, $"ProfileSteps must be in [1, {MaxProfileSteps}].");
            if (!MathUtil.IsFinite(UvScale))
                return Fail(PolygonReliefStatus.InvalidInput, "UvScale must be finite.");
            if (CustomProfileF == null && !Enum.IsDefined(typeof(ReliefBevelProfile), Profile))
                return Fail(PolygonReliefStatus.InvalidInput, $"Unknown ReliefBevelProfile value: {Profile}.");

            var skelOpts = new StraightSkeleton2dOptions { MaxTime = BevelWidth };
            StraightSkeleton2dResult skel = StraightSkeleton2d.Compute(poly, skelOpts);
            if (!skel.Ok)
                return Fail(PolygonReliefStatus.SkeletonFailed, $"StraightSkeleton2d failed ({skel.Status}): {skel.FailureReason}");

            if (Cancellation.IsCancellationRequested)
                return Fail(PolygonReliefStatus.Cancelled, "Computation was cancelled.");

            // Build vertex table starting from all skeleton nodes
            int skelNodeCount = skel.Nodes.Count;
            var pts2d = new List<Vector2d>(skelNodeCount * 2);
            var times = new List<double>(skelNodeCount * 2);
            var levels = new List<int>(skelNodeCount * 2); // 0=base, 1..ProfileSteps-1=slice level, ProfileSteps=trunc, -1=interior free
            var isTruncNode = new bool[skelNodeCount];

            if (skel.TruncationLoops != null) {
                for (int li = 0; li < skel.TruncationLoops.Count; ++li) {
                    int[] lp = skel.TruncationLoops[li];
                    for (int k = 0; k < lp.Length; ++k) isTruncNode[lp[k]] = true;
                }
            }

            var sliceLevels = new double[ProfileSteps + 1];
            sliceLevels[0] = 0.0;
            for (int j = 1; j < ProfileSteps; ++j)
                sliceLevels[j] = BevelWidth * ((double)j / ProfileSteps);
            sliceLevels[ProfileSteps] = BevelWidth;
            double levelSnapTol = 1e-12 * BevelWidth;

            for (int i = 0; i < skelNodeCount; ++i) {
                StraightSkeleton2dNode nd = skel.Nodes[i];
                if (!MathUtil.IsFinite(nd.Position.x) || !MathUtil.IsFinite(nd.Position.y) || !MathUtil.IsFinite(nd.Time))
                    return Fail(PolygonReliefStatus.MeshNotClean, $"Non-finite coordinate or time at skeleton node {i}.");

                pts2d.Add(nd.Position);
                double t = nd.IsInputVertex ? 0.0 : nd.Time;
                int lvl = -1;
                if (nd.IsInputVertex) {
                    lvl = 0;
                } else if (isTruncNode[i]) {
                    lvl = ProfileSteps;
                    t = BevelWidth;
                } else {
                    for (int j = 1; j < ProfileSteps; ++j) {
                        if (Math.Abs(t - sliceLevels[j]) <= levelSnapTol) {
                            lvl = j;
                            t = sliceLevels[j];
                            break;
                        }
                    }
                }
                times.Add(t);
                levels.Add(lvl);
            }

            // Canonical shared edge-split cache so adjacent skeleton faces produce bit-identical split vertices
            var edgeSplitCache = new Dictionary<long, List<(int Level, int Vid)>>(EdgeKeyComparer.Instance);
            var bevelTris = new List<Index3i>();

            for (int fi = 0; fi < skel.Faces.Count; ++fi) {
                if (Cancellation.IsCancellationRequested)
                    return Fail(PolygonReliefStatus.Cancelled, "Computation was cancelled.");

                int[] rawCycle = skel.Faces[fi].BoundaryNodes;
                if (rawCycle == null || rawCycle.Length < 3)
                    return Fail(PolygonReliefStatus.TriangulationFailed, $"Skeleton face {fi} has fewer than 3 boundary nodes.");

                // 1. Subdivide boundary edges at every interior isoline level crossed strictly between endpoints
                var subCycle = new List<int>(rawCycle.Length * 2);
                int rn = rawCycle.Length;
                for (int k = 0; k < rn; ++k) {
                    int u = rawCycle[k];
                    int v = rawCycle[(k + 1) % rn];
                    if (subCycle.Count == 0 || subCycle[subCycle.Count - 1] != u)
                        subCycle.Add(u);

                    if (ProfileSteps > 1) {
                        List<int> mids = GetCanonicalEdgeSplits(u, v, pts2d, times, levels, sliceLevels, edgeSplitCache);
                        for (int m = 0; m < mids.Count; ++m) {
                            int mid = mids[m];
                            if (subCycle[subCycle.Count - 1] != mid && mid != v)
                                subCycle.Add(mid);
                        }
                    }
                }
                while (subCycle.Count > 1 && subCycle[subCycle.Count - 1] == subCycle[0])
                    subCycle.RemoveAt(subCycle.Count - 1);

                if (subCycle.Count < 3)
                    return Fail(PolygonReliefStatus.TriangulationFailed, $"Skeleton face {fi} collapsed during slicing.");

                // 2. Slice face along horizontal isoline chords for levels 1..ProfileSteps-1
                var pieces = new List<List<int>> { subCycle };
                if (ProfileSteps > 1) {
                    Vector2d e0 = pts2d[rawCycle[0]];
                    Vector2d e1 = pts2d[rawCycle[1]];
                    Vector2d eDir = NormalizeScaled(e1 - e0);
                    if (eDir != Vector2d.Zero) {
                        for (int j = 1; j < ProfileSteps; ++j) {
                            var onLevel = new List<int>();
                            for (int k = 0; k < subCycle.Count; ++k) {
                                int vid = subCycle[k];
                                if (levels[vid] == j) onLevel.Add(vid);
                            }
                            if (onLevel.Count < 2) continue;

                            onLevel.Sort((a, b) => {
                                double sa = (pts2d[a] - e0).Dot(eDir);
                                double sb = (pts2d[b] - e0).Dot(eDir);
                                int c = sa.CompareTo(sb);
                                return c != 0 ? c : a.CompareTo(b);
                            });

                            for (int ci = 0; ci + 1 < onLevel.Count; ++ci) {
                                int va = onLevel[ci];
                                int vb = onLevel[ci + 1];
                                if (va == vb) continue;
                                TrySplitPiecesByChord(pieces, va, vb, pts2d);
                            }
                        }
                    }
                }

                // 3. Triangulate every sliced sub-piece cleanly (exact Orient2d ear-clipping + Lawson flip inside piece)
                for (int pi = 0; pi < pieces.Count; ++pi) {
                    List<int> piece = pieces[pi];
                    if (!TryTriangulateSimpleCycleExact(pts2d, piece, out List<Index3i>? pieceTris, out string triErr))
                        return Fail(PolygonReliefStatus.TriangulationFailed, $"Face {skel.Faces[fi].InputEdgeId} piece {pi}: {triErr}");
                    ImproveInternalDelaunayExact(pts2d, pieceTris!);
                    bevelTris.AddRange(pieceTris!);
                }
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(PolygonReliefStatus.Cancelled, "Computation was cancelled.");

            // Lift every vertex to z(t) = Height * h(t / BevelWidth)
            int totalVerts = pts2d.Count;
            var zVals = new double[totalVerts];
            double actualMaxZ = 0.0;
            for (int i = 0; i < totalVerts; ++i) {
                double t = times[i];
                double z;
                if (t <= 0.0) {
                    z = 0.0;
                } else {
                    double u = t >= BevelWidth ? 1.0 : t / BevelWidth;
                    double h = EvaluateProfile(u);
                    if (!MathUtil.IsFinite(h) || h < 0.0)
                        return Fail(PolygonReliefStatus.InvalidInput, $"Profile function returned invalid value ({h}) at u={u}; expected finite and non-negative.");
                    z = Height * h;
                    if (!MathUtil.IsFinite(z))
                        return Fail(PolygonReliefStatus.MeshNotClean, $"Non-finite elevation at vertex {i}.");
                }
                zVals[i] = z;
                if (z > actualMaxZ) actualMaxZ = z;
            }

            Vector2d[] ptsArr = pts2d.ToArray();

            // Flat top cap (group 0) from truncation loops
            bool hasFlatTop = skel.TruncationLoops != null && skel.TruncationLoops.Count > 0;
            List<Index3i>? topTris = null;
            if (hasFlatTop) {
                if (!TryTriangulateMultiLoopExact(ptsArr, skel.TruncationLoops!, out topTris, out string topErr))
                    return Fail(PolygonReliefStatus.TriangulationFailed, $"Flat top cap failed: {topErr}");
            }

            // Optional back cap (group 2) from skeleton base rings
            List<Index3i>? baseTris = null;
            if (IncludeBackCap) {
                List<int[]>? baseLoops = ExtractBaseLoopsFromSkeleton(skel);
                if (baseLoops == null || baseLoops.Count == 0)
                    return Fail(PolygonReliefStatus.TriangulationFailed, "Could not extract closed base rings from skeleton.");
                if (!TryTriangulateMultiLoopExact(ptsArr, baseLoops, out baseTris, out string baseErr))
                    return Fail(PolygonReliefStatus.TriangulationFailed, $"Back cap failed: {baseErr}");
            }

            // Track used vertices in ascending order (no unreferenced vertices)
            var used = new bool[totalVerts];
            for (int i = 0; i < bevelTris.Count; ++i) {
                Index3i t = bevelTris[i];
                used[t.a] = true; used[t.b] = true; used[t.c] = true;
            }
            if (topTris != null) {
                for (int i = 0; i < topTris.Count; ++i) {
                    Index3i t = topTris[i];
                    used[t.a] = true; used[t.b] = true; used[t.c] = true;
                }
            }
            if (baseTris != null) {
                for (int i = 0; i < baseTris.Count; ++i) {
                    Index3i t = baseTris[i];
                    used[t.a] = true; used[t.b] = true; used[t.c] = true;
                }
            }

            var mesh = new DMesh3();
            mesh.EnableTriangleGroups(0);
            var vidMap = new int[totalVerts];
            for (int i = 0; i < totalVerts; ++i) {
                if (!used[i]) {
                    vidMap[i] = -1;
                    continue;
                }
                vidMap[i] = mesh.AppendVertex(new Vector3d(ptsArr[i].x, ptsArr[i].y, zVals[i]));
            }

            if (topTris != null) {
                for (int i = 0; i < topTris.Count; ++i) {
                    Index3i t = topTris[i];
                    int tid = mesh.AppendTriangle(vidMap[t.a], vidMap[t.b], vidMap[t.c], FlatTopGroupId);
                    if (tid < 0)
                        return Fail(PolygonReliefStatus.MeshNotClean, $"Failed to append flat-top triangle: code {tid}.");
                }
            }

            for (int i = 0; i < bevelTris.Count; ++i) {
                Index3i t = bevelTris[i];
                int tid = mesh.AppendTriangle(vidMap[t.a], vidMap[t.b], vidMap[t.c], BevelRimGroupId);
                if (tid < 0)
                    return Fail(PolygonReliefStatus.MeshNotClean, $"Failed to append bevel-rim triangle: code {tid}.");
            }

            if (baseTris != null) {
                for (int i = 0; i < baseTris.Count; ++i) {
                    Index3i t = baseTris[i];
                    // Reversed winding so back cap normal points downward (-Z)
                    int tid = mesh.AppendTriangle(vidMap[t.a], vidMap[t.c], vidMap[t.b], BackCapGroupId);
                    if (tid < 0)
                        return Fail(PolygonReliefStatus.MeshNotClean, $"Failed to append back-cap triangle: code {tid}.");
                }
            }

            // Verify cleanliness honestly before populating attributes or returning Success
            if (IncludeBackCap) {
                string notClean = MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true);
                if (!string.IsNullOrEmpty(notClean))
                    return Fail(PolygonReliefStatus.MeshNotClean, notClean);
            } else {
                MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(mesh, checkSelfIntersections: true)
                    & ~MeshRobustRepair.Defects.NotClosed;
                if (defects != MeshRobustRepair.Defects.None)
                    return Fail(PolygonReliefStatus.MeshNotClean, MeshRobustRepair.DescribeDefects(defects));
            }

            // Populate smooth normals, planar UVs, and crease-depth AO vertex colors
            AssignAttributes(mesh, actualMaxZ);

            Result = mesh;
            MaxHeight = actualMaxZ;
            HasFlatTop = hasFlatTop;
            Status = PolygonReliefStatus.Success;
            Error = "";
            return true;
        }

        double EvaluateProfile(double u)
        {
            if (u <= 0.0) return 0.0;
            if (u > 1.0) u = 1.0;
            if (CustomProfileF != null) return CustomProfileF(u);

            switch (Profile) {
                case ReliefBevelProfile.Linear:
                    return u;
                case ReliefBevelProfile.QuarterCircle:
                    return Math.Sqrt(u * (2.0 - u));
                case ReliefBevelProfile.SmoothStep:
                    return u * u * (3.0 - 2.0 * u);
                case ReliefBevelProfile.SteepRock: {
                    double m = 1.0 - u;
                    return 1.0 - m * m * m;
                }
                default:
                    return u;
            }
        }

        void AssignAttributes(DMesh3 mesh, double maxZ)
        {
            mesh.EnableVertexNormals(new Vector3f(0f, 0f, 1f));
            mesh.EnableVertexUVs(Vector2f.Zero);
            mesh.EnableVertexColors(new Vector3f(1f, 1f, 1f));

            int maxVid = mesh.MaxVertexID;
            var upperNormals = new Vector3d[maxVid];
            var allNormals = new Vector3d[maxVid];
            var hasUpper = new bool[maxVid];

            // Compute a global power-of-two edge scale so Cross() neither overflows at 2^550 nor underflows at 2^-550
            // while keeping exact relative area weights between all triangles.
            double maxEdgeCoord = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tri.a);
                Vector3d b = mesh.GetVertex(tri.b);
                Vector3d c = mesh.GetVertex(tri.c);
                double m = Math.Max(
                    Math.Max(Math.Max(Math.Abs(b.x - a.x), Math.Abs(b.y - a.y)), Math.Abs(b.z - a.z)),
                    Math.Max(Math.Max(Math.Abs(c.x - a.x), Math.Abs(c.y - a.y)), Math.Abs(c.z - a.z)));
                if (m > maxEdgeCoord) maxEdgeCoord = m;
            }
            int edgeExp = maxEdgeCoord > 0.0 ? BinaryExp(maxEdgeCoord) : 0;

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tri.a);
                Vector3d b = mesh.GetVertex(tri.b);
                Vector3d c = mesh.GetVertex(tri.c);
                Vector3d ab = new Vector3d(
                    ExactPoint3.ScaleB(b.x - a.x, -edgeExp),
                    ExactPoint3.ScaleB(b.y - a.y, -edgeExp),
                    ExactPoint3.ScaleB(b.z - a.z, -edgeExp));
                Vector3d ac = new Vector3d(
                    ExactPoint3.ScaleB(c.x - a.x, -edgeExp),
                    ExactPoint3.ScaleB(c.y - a.y, -edgeExp),
                    ExactPoint3.ScaleB(c.z - a.z, -edgeExp));
                // Area-weighted face normal (2x scaled area vector)
                Vector3d fn = ab.Cross(ac);
                int g = mesh.GetTriangleGroup(tid);

                allNormals[tri.a] += fn;
                allNormals[tri.b] += fn;
                allNormals[tri.c] += fn;

                if (g != BackCapGroupId) {
                    upperNormals[tri.a] += fn;
                    upperNormals[tri.b] += fn;
                    upperNormals[tri.c] += fn;
                    hasUpper[tri.a] = true;
                    hasUpper[tri.b] = true;
                    hasUpper[tri.c] = true;
                }
            }

            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                Vector3d nSum = hasUpper[vid] ? upperNormals[vid] : allNormals[vid];
                Vector3d n = NormalizeScaled3(nSum);
                if (n == Vector3d.Zero) n = new Vector3d(0.0, 0.0, 1.0);
                mesh.SetVertexNormal(vid, new Vector3f((float)n.x, (float)n.y, (float)n.z));
                double ux = p.x * UvScale;
                double uy = p.y * UvScale;
                float fux = MathUtil.IsFinite(ux) && Math.Abs(ux) <= float.MaxValue ? (float)ux : 0f;
                float fuy = MathUtil.IsFinite(uy) && Math.Abs(uy) <= float.MaxValue ? (float)uy : 0f;
                mesh.SetVertexUV(vid, new Vector2f(fux, fuy));

                double hNorm = maxZ > 0.0 ? p.z / maxZ : 0.0;
                if (hNorm < 0.0) hNorm = 0.0;
                else if (hNorm > 1.0) hNorm = 1.0;
                float ao = (float)(0.35 + 0.65 * hNorm);
                mesh.SetVertexColor(vid, new Vector3f(ao, ao, ao));
            }
        }

        void ResetOutputs()
        {
            Status = PolygonReliefStatus.NotComputed;
            Error = "";
            Result = null;
            MaxHeight = 0.0;
            HasFlatTop = false;
        }

        bool Fail(PolygonReliefStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }

        static List<int> GetCanonicalEdgeSplits(
            int u, int v,
            List<Vector2d> pts2d, List<double> times, List<int> levels,
            double[] sliceLevels,
            Dictionary<long, List<(int Level, int Vid)>> cache)
        {
            double tu = times[u];
            double tv = times[v];
            bool forward = tu < tv || (tu == tv && u < v);
            int lo = forward ? u : v;
            int hi = forward ? v : u;
            double tLo = times[lo];
            double tHi = times[hi];
            double dt = tHi - tLo;
            if (!(dt > 0.0)) return new List<int>(0);

            long key = EdgeKey(lo, hi);
            if (!cache.TryGetValue(key, out List<(int Level, int Vid)>? entries)) {
                entries = new List<(int Level, int Vid)>();
                Vector2d pLo = pts2d[lo];
                Vector2d pHi = pts2d[hi];
                int lvlLo = levels[lo];
                int lvlHi = levels[hi];

                for (int j = 1; j < sliceLevels.Length - 1; ++j) {
                    if (j == lvlLo || j == lvlHi) continue;
                    double tj = sliceLevels[j];
                    if (!(tj > tLo && tj < tHi)) continue;

                    double alpha = (tj - tLo) / dt;
                    Vector2d pMid = new Vector2d(pLo.x + alpha * (pHi.x - pLo.x), pLo.y + alpha * (pHi.y - pLo.y));
                    if (pMid == pLo || pMid == pHi) continue;

                    int vid = pts2d.Count;
                    pts2d.Add(pMid);
                    times.Add(tj);
                    levels.Add(j);
                    entries.Add((j, vid));
                }
                cache[key] = entries;
            }

            var result = new List<int>(entries.Count);
            if (forward) {
                for (int i = 0; i < entries.Count; ++i) result.Add(entries[i].Vid);
            } else {
                for (int i = entries.Count - 1; i >= 0; --i) result.Add(entries[i].Vid);
            }
            return result;
        }

        static void TrySplitPiecesByChord(List<List<int>> pieces, int va, int vb, List<Vector2d> pts)
        {
            Vector2d pa = pts[va];
            Vector2d pb = pts[vb];

            for (int pi = 0; pi < pieces.Count; ++pi) {
                List<int> loop = pieces[pi];
                int n = loop.Count;
                if (n < 4) continue;

                int ia = loop.IndexOf(va);
                if (ia < 0) continue;
                int ib = loop.IndexOf(vb);
                if (ib < 0) continue;

                if ((ia + 1) % n == ib || (ib + 1) % n == ia) return; // already a boundary edge

                int aPrev = loop[(ia - 1 + n) % n];
                int aNext = loop[(ia + 1) % n];
                int bPrev = loop[(ib - 1 + n) % n];
                int bNext = loop[(ib + 1) % n];

                if (!PointInInteriorSector(pts[aPrev], pa, pts[aNext], pb)) continue;
                if (!PointInInteriorSector(pts[bPrev], pb, pts[bNext], pa)) continue;
                if (SegmentCrossesLoopInterior(pts, va, vb, loop)) continue;

                var p1 = new List<int>();
                for (int k = ia; ; k = (k + 1) % n) {
                    p1.Add(loop[k]);
                    if (k == ib) break;
                }
                var p2 = new List<int>();
                for (int k = ib; ; k = (k + 1) % n) {
                    p2.Add(loop[k]);
                    if (k == ia) break;
                }

                if (p1.Count >= 3 && p2.Count >= 3) {
                    pieces[pi] = p1;
                    pieces.Add(p2);
                }
                return;
            }
        }

        static bool SegmentCrossesLoopInterior(List<Vector2d> pts, int va, int vb, List<int> loop)
        {
            Vector2d a = pts[va];
            Vector2d b = pts[vb];
            int n = loop.Count;
            for (int k = 0; k < n; ++k) {
                int vc = loop[k];
                int vd = loop[(k + 1) % n];
                if (vc == va || vc == vb || vd == va || vd == vb) continue;

                Vector2d c = pts[vc];
                Vector2d d = pts[vd];
                int o1 = ExactPredicates.Orient2d(a, b, c);
                int o2 = ExactPredicates.Orient2d(a, b, d);
                int o3 = ExactPredicates.Orient2d(c, d, a);
                int o4 = ExactPredicates.Orient2d(c, d, b);

                if (o1 * o2 < 0 && o3 * o4 < 0) return true;
                if (o1 == 0 && OnClosedSegment(a, b, c)) return true;
                if (o2 == 0 && OnClosedSegment(a, b, d)) return true;
            }
            return false;
        }

        static bool OnClosedSegment(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static bool PointInInteriorSector(Vector2d prev, Vector2d curr, Vector2d next, Vector2d target)
        {
            int turn = ExactPredicates.Orient2d(prev, curr, next);
            int oIn = ExactPredicates.Orient2d(prev, curr, target);
            int oOut = ExactPredicates.Orient2d(curr, next, target);
            if (turn >= 0)
                return oIn > 0 && oOut > 0;
            return oIn > 0 || oOut > 0;
        }

        static List<int[]>? ExtractBaseLoopsFromSkeleton(StraightSkeleton2dResult skel)
        {
            var nextMap = new Dictionary<int, int>(skel.Faces.Count);
            var startOrder = new List<int>(skel.Faces.Count);
            for (int f = 0; f < skel.Faces.Count; ++f) {
                int[] b = skel.Faces[f].BoundaryNodes;
                if (b == null || b.Length < 3) return null;
                int u = b[0], v = b[1];
                if (nextMap.ContainsKey(u)) return null;
                nextMap[u] = v;
                startOrder.Add(u);
            }

            var visited = new HashSet<int>();
            var loops = new List<int[]>();
            for (int i = 0; i < startOrder.Count; ++i) {
                int s = startOrder[i];
                if (visited.Contains(s)) continue;
                var ring = new List<int>();
                int cur = s;
                while (visited.Add(cur)) {
                    ring.Add(cur);
                    if (!nextMap.TryGetValue(cur, out cur)) return null;
                }
                if (cur != s || ring.Count < 3) return null;
                loops.Add(ring.ToArray());
            }
            return loops;
        }

        static bool TryTriangulateMultiLoopExact(
            Vector2d[] pts, IReadOnlyList<int[]> loops, out List<Index3i>? tris, out string error)
        {
            tris = null;
            error = "";
            if (loops.Count == 0) {
                error = "No boundary loops.";
                return false;
            }
            if (loops.Count == 1) {
                if (ExactTwiceArea(pts, loops[0]).Sign <= 0) {
                    error = "Single loop has non-positive area.";
                    return false;
                }
                if (!TryTriangulateSimpleCycleExact(pts, loops[0], out tris, out error))
                    return false;
                ImproveInternalDelaunayExact(pts, tris!);
                return true;
            }

            // Try vertex-preserving ConstrainedDelaunayMesh2 first
            if (TryTriangulateViaCdtExact(pts, loops, out tris)) {
                ImproveInternalDelaunayExact(pts, tris!);
                return true;
            }

            // Exact zero-snap hole bridging + ear clipping fallback
            if (!TryTriangulateLoopsWithExactBridging(pts, loops, out tris, out error))
                return false;
            ImproveInternalDelaunayExact(pts, tris!);
            return true;
        }

        static bool TryTriangulateViaCdtExact(Vector2d[] pts, IReadOnlyList<int[]> loops, out List<Index3i>? tris)
        {
            tris = null;
            int normExp = ComputePow2Exp(pts);
            var input = new ConstrainedMesh2Input();
            var globalToLocal = new Dictionary<int, int>();
            var localToGlobal = new List<int>();
            var expectedBoundary = new HashSet<long>(EdgeKeyComparer.Instance);
            int totalDirectedEdges = 0;

            for (int li = 0; li < loops.Count; ++li) {
                int[] loop = loops[li];
                if (loop == null || loop.Length < 3) return false;
                int areaSign = ExactTwiceArea(pts, loop).Sign;
                if (areaSign == 0) return false;
                bool isHole = areaSign < 0;

                var localIds = new int[loop.Length];
                for (int k = 0; k < loop.Length; ++k) {
                    int gid = loop[k];
                    if (!globalToLocal.TryGetValue(gid, out int lid)) {
                        lid = localToGlobal.Count;
                        globalToLocal[gid] = lid;
                        localToGlobal.Add(gid);
                        input.Points.Add(ScalePow2(pts[gid], -normExp));
                    }
                    localIds[k] = lid;
                }
                input.Rings.Add(new Mesh2Ring(localIds, isHole));

                for (int k = 0; k < loop.Length; ++k) {
                    long key = DirectedEdgeKey(loop[k], loop[(k + 1) % loop.Length]);
                    if (!expectedBoundary.Add(key)) return false;
                    totalDirectedEdges++;
                }
            }

            ConstrainedTriangulation2Result res = new ConstrainedDelaunayMesh2().Compute(input);
            if (res.Status != Triangulation2Status.Success || res.Mesh == null)
                return false;

            ConstrainedMesh2 cm = res.Mesh;
            if (cm.Vertices.Count != localToGlobal.Count || cm.InputToVertex.Count != localToGlobal.Count)
                return false;
            for (int i = 0; i < localToGlobal.Count; ++i) {
                if (cm.InputToVertex[i] != i) return false;
                Vector2d mv = cm.Vertices[i];
                Vector2d gv = ScalePow2(pts[localToGlobal[i]], -normExp);
                if (mv.x != gv.x || mv.y != gv.y) return false;
            }
            if (cm.TriangleCount == 0) return false;

            var outTris = new List<Index3i>(cm.TriangleCount);
            var halfEdgeCount = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int ti = 0; ti < cm.TriangleCount; ++ti) {
                Index3i lt = cm.Triangles[ti];
                int ga = localToGlobal[lt.a], gb = localToGlobal[lt.b], gc = localToGlobal[lt.c];
                if (ExactPredicates.Orient2d(pts[ga], pts[gb], pts[gc]) <= 0)
                    return false;
                outTris.Add(new Index3i(ga, gb, gc));
                AddHalfEdge(halfEdgeCount, ga, gb);
                AddHalfEdge(halfEdgeCount, gb, gc);
                AddHalfEdge(halfEdgeCount, gc, ga);
            }

            int unmatched = 0;
            var heKeys = new List<long>(halfEdgeCount.Keys);
            heKeys.Sort();
            for (int i = 0; i < heKeys.Count; ++i) {
                long k = heKeys[i];
                int cnt = halfEdgeCount[k];
                halfEdgeCount.TryGetValue(ReverseEdgeKey(k), out int revCnt);
                int net = cnt - revCnt;
                if (net < 0) continue;
                if (net == 1) {
                    if (!expectedBoundary.Contains(k)) return false;
                    unmatched++;
                } else if (net > 1) {
                    return false;
                }
            }
            if (unmatched != totalDirectedEdges) return false;

            tris = outTris;
            return true;
        }

        static bool TryTriangulateLoopsWithExactBridging(
            Vector2d[] pts, IReadOnlyList<int[]> loops, out List<Index3i>? tris, out string error)
        {
            tris = null;
            error = "";
            var outers = new List<(int[] Loop, BigInteger Area)>();
            var holes = new List<int[]>();

            for (int i = 0; i < loops.Count; ++i) {
                BigInteger a2 = ExactTwiceArea(pts, loops[i]);
                if (a2.Sign == 0) {
                    error = $"Loop {i} has zero area.";
                    return false;
                }
                if (a2.Sign > 0) outers.Add((loops[i], a2));
                else holes.Add(loops[i]);
            }
            if (outers.Count == 0) {
                error = "No counter-clockwise outer loop found.";
                return false;
            }

            var holesPerOuter = new List<int[]>[outers.Count];
            for (int oi = 0; oi < outers.Count; ++oi) holesPerOuter[oi] = new List<int[]>();

            for (int hi = 0; hi < holes.Count; ++hi) {
                int[] hole = holes[hi];
                Vector2d probe = pts[hole[0]];
                int bestOuter = -1;
                for (int oi = 0; oi < outers.Count; ++oi) {
                    if (ExactPointInLoop(pts, outers[oi].Loop, probe)) {
                        if (bestOuter < 0 || outers[oi].Area < outers[bestOuter].Area)
                            bestOuter = oi;
                    }
                }
                if (bestOuter < 0) {
                    error = $"Hole loop {hi} is not enclosed by any outer loop.";
                    return false;
                }
                holesPerOuter[bestOuter].Add(hole);
            }

            var allTris = new List<Index3i>();
            for (int oi = 0; oi < outers.Count; ++oi) {
                var merged = new List<int>(outers[oi].Loop);
                List<int[]> compHoles = holesPerOuter[oi];
                compHoles.Sort((h1, h2) => {
                    Vector2d m1 = pts[RightmostVertexOfLoop(pts, h1)];
                    Vector2d m2 = pts[RightmostVertexOfLoop(pts, h2)];
                    int cx = m2.x.CompareTo(m1.x);
                    if (cx != 0) return cx;
                    int cy = m2.y.CompareTo(m1.y);
                    return cy != 0 ? cy : h1[0].CompareTo(h2[0]);
                });

                for (int hi = 0; hi < compHoles.Count; ++hi) {
                    if (!TrySpliceHoleIntoOuter(pts, merged, compHoles[hi], compHoles, hi + 1)) {
                        error = $"Could not bridge hole {hi} into outer loop {oi}.";
                        return false;
                    }
                }

                if (!TryTriangulateSimpleCycleExact(pts, merged, out List<Index3i>? compTris, out string cErr)) {
                    error = cErr;
                    return false;
                }
                allTris.AddRange(compTris!);
            }

            tris = allTris;
            return true;
        }

        static int RightmostVertexOfLoop(Vector2d[] pts, int[] loop)
        {
            int best = 0;
            for (int i = 1; i < loop.Length; ++i) {
                Vector2d p = pts[loop[i]], b = pts[loop[best]];
                if (p.x > b.x || (p.x == b.x && p.y > b.y)) best = i;
            }
            return loop[best];
        }

        static bool TrySpliceHoleIntoOuter(
            Vector2d[] pts, List<int> outer, int[] hole, List<int[]> remainingHoles, int nextHoleIdx)
        {
            int hRightIdx = 0;
            for (int i = 1; i < hole.Length; ++i) {
                Vector2d p = pts[hole[i]], b = pts[hole[hRightIdx]];
                if (p.x > b.x || (p.x == b.x && p.y > b.y)) hRightIdx = i;
            }
            int hVid = hole[hRightIdx];
            Vector2d hp = pts[hVid];
            int hPrev = hole[(hRightIdx - 1 + hole.Length) % hole.Length];
            int hNext = hole[(hRightIdx + 1) % hole.Length];

            int normExp = ComputePow2Exp(pts);
            Vector2d hpN = ScalePow2(hp, -normExp);

            int bestOuterIdx = -1;
            double bestDist2 = double.PositiveInfinity;
            int om = outer.Count;
            for (int i = 0; i < om; ++i) {
                int oVid = outer[i];
                if (oVid == hVid) continue;
                Vector2d op = pts[oVid];

                if (!PointInInteriorSector(pts[hPrev], hp, pts[hNext], op)) continue;
                int oPrev = outer[(i - 1 + om) % om];
                int oNext = outer[(i + 1) % om];
                if (!PointInInteriorSector(pts[oPrev], op, pts[oNext], hp)) continue;
                if (BridgeCrossesAny(pts, hVid, oVid, outer, hole, remainingHoles, nextHoleIdx)) continue;

                Vector2d opN = ScalePow2(op, -normExp);
                double d2 = (opN - hpN).LengthSquared;
                if (bestOuterIdx < 0 || d2 < bestDist2) {
                    bestOuterIdx = i;
                    bestDist2 = d2;
                }
            }
            if (bestOuterIdx < 0) return false;

            var spliced = new List<int>(outer.Count + hole.Length + 2);
            for (int i = 0; i <= bestOuterIdx; ++i) spliced.Add(outer[i]);
            for (int k = 0; k < hole.Length; ++k) spliced.Add(hole[(hRightIdx + k) % hole.Length]);
            spliced.Add(hVid);
            for (int i = bestOuterIdx; i < outer.Count; ++i) spliced.Add(outer[i]);
            outer.Clear();
            outer.AddRange(spliced);
            return true;
        }

        static bool BridgeCrossesAny(
            Vector2d[] pts, int va, int vb, List<int> outer, int[] hole, List<int[]> remainingHoles, int nextHoleIdx)
        {
            if (SegmentCrossesArrayLoop(pts, va, vb, outer)) return true;
            if (SegmentCrossesArrayLoop(pts, va, vb, hole)) return true;
            for (int r = nextHoleIdx; r < remainingHoles.Count; ++r) {
                if (SegmentCrossesArrayLoop(pts, va, vb, remainingHoles[r])) return true;
            }
            return false;
        }

        static bool SegmentCrossesArrayLoop(Vector2d[] pts, int va, int vb, IReadOnlyList<int> loop)
        {
            Vector2d a = pts[va];
            Vector2d b = pts[vb];
            int n = loop.Count;
            for (int k = 0; k < n; ++k) {
                int vc = loop[k];
                int vd = loop[(k + 1) % n];
                if (vc == va || vc == vb || vd == va || vd == vb) continue;

                Vector2d c = pts[vc];
                Vector2d d = pts[vd];
                int o1 = ExactPredicates.Orient2d(a, b, c);
                int o2 = ExactPredicates.Orient2d(a, b, d);
                int o3 = ExactPredicates.Orient2d(c, d, a);
                int o4 = ExactPredicates.Orient2d(c, d, b);
                if (o1 * o2 < 0 && o3 * o4 < 0) return true;
                if (o1 == 0 && OnClosedSegment(a, b, c)) return true;
                if (o2 == 0 && OnClosedSegment(a, b, d)) return true;
            }
            return false;
        }

        static bool TryTriangulateSimpleCycleExact(
            IReadOnlyList<Vector2d> pts, IReadOnlyList<int> cycle, out List<Index3i>? tris, out string error)
        {
            tris = null;
            error = "";
            int n = cycle.Count;
            if (n < 3) {
                error = "Cycle has fewer than 3 vertices.";
                return false;
            }

            if (n == 3) {
                if (ExactPredicates.Orient2d(pts[cycle[0]], pts[cycle[1]], pts[cycle[2]]) <= 0) {
                    error = "Triangular piece is degenerate or inverted.";
                    return false;
                }
                tris = new List<Index3i>(1) { new Index3i(cycle[0], cycle[1], cycle[2]) };
                return true;
            }

            double maxAbs = 0.0;
            for (int i = 0; i < n; ++i) {
                Vector2d p = pts[cycle[i]];
                double ax = Math.Abs(p.x), ay = Math.Abs(p.y);
                if (ax > maxAbs) maxAbs = ax;
                if (ay > maxAbs) maxAbs = ay;
            }
            int normExp = maxAbs > 0.0 ? BinaryExp(maxAbs) : 0;

            var poly = new List<int>(cycle);
            var outTris = new List<Index3i>(n - 2);

            while (poly.Count > 3) {
                int m = poly.Count;
                int bestEar = -1;
                double bestScore = -1.0;

                for (int i = 0; i < m; ++i) {
                    int prev = poly[(i - 1 + m) % m];
                    int curr = poly[i];
                    int next = poly[(i + 1) % m];
                    if (prev == curr || curr == next || prev == next) continue;

                    Vector2d a = pts[prev], b = pts[curr], c = pts[next];
                    if (ExactPredicates.Orient2d(a, b, c) <= 0) continue;

                    bool containsOther = false;
                    for (int j = 0; j < m; ++j) {
                        int vid = poly[j];
                        if (vid == prev || vid == curr || vid == next) continue;
                        Vector2d p = pts[vid];
                        if (ExactPredicates.Orient2d(a, b, p) >= 0 &&
                            ExactPredicates.Orient2d(b, c, p) >= 0 &&
                            ExactPredicates.Orient2d(c, a, p) >= 0) {
                            containsOther = true;
                            break;
                        }
                    }
                    if (containsOther) continue;

                    double q = NormalizedTriQuality(a, b, c, normExp);
                    if (bestEar < 0 || q > bestScore) {
                        bestEar = i;
                        bestScore = q;
                    }
                }

                if (bestEar < 0) {
                    error = $"No strictly convex empty ear found with {poly.Count} vertices remaining.";
                    return false;
                }

                outTris.Add(new Index3i(poly[(bestEar - 1 + m) % m], poly[bestEar], poly[(bestEar + 1) % m]));
                poly.RemoveAt(bestEar);
            }

            if (poly.Count == 3) {
                int a = poly[0], b = poly[1], c = poly[2];
                if (ExactPredicates.Orient2d(pts[a], pts[b], pts[c]) <= 0) {
                    error = "Final ear-clipping triangle is degenerate or inverted.";
                    return false;
                }
                outTris.Add(new Index3i(a, b, c));
            }

            tris = outTris;
            return true;
        }

        static void ImproveInternalDelaunayExact(IReadOnlyList<Vector2d> pts, List<Index3i> tris)
        {
            int tc = tris.Count;
            if (tc < 2) return;

            var halfEdgeToTri = new Dictionary<long, int>(tc * 3, EdgeKeyComparer.Instance);
            for (int ti = 0; ti < tc; ++ti) {
                Index3i t = tris[ti];
                halfEdgeToTri[DirectedEdgeKey(t.a, t.b)] = ti;
                halfEdgeToTri[DirectedEdgeKey(t.b, t.c)] = ti;
                halfEdgeToTri[DirectedEdgeKey(t.c, t.a)] = ti;
            }

            int maxFlips = Math.Min(50_000, Math.Max(64, 16 * tc));
            int flips = 0;
            bool changed = true;
            while (changed && flips < maxFlips) {
                changed = false;
                for (int ti = 0; ti < tc && flips < maxFlips; ++ti) {
                    Index3i t1 = tris[ti];
                    for (int ei = 0; ei < 3; ++ei) {
                        int a = ei == 0 ? t1.a : (ei == 1 ? t1.b : t1.c);
                        int b = ei == 0 ? t1.b : (ei == 1 ? t1.c : t1.a);
                        int c = ei == 0 ? t1.c : (ei == 1 ? t1.a : t1.b);

                        if (!halfEdgeToTri.TryGetValue(DirectedEdgeKey(a, c), out int tj) || tj <= ti)
                            continue;

                        Index3i t2 = tris[tj];
                        int d;
                        if (t2.a == a && t2.b == c) d = t2.c;
                        else if (t2.b == a && t2.c == c) d = t2.a;
                        else if (t2.c == a && t2.a == c) d = t2.b;
                        else continue;

                        if (d == b || d == a || d == c) continue;
                        if (halfEdgeToTri.ContainsKey(DirectedEdgeKey(b, d)) ||
                            halfEdgeToTri.ContainsKey(DirectedEdgeKey(d, b)))
                            continue;

                        if (ExactPredicates.Orient2d(pts[a], pts[b], pts[d]) <= 0 ||
                            ExactPredicates.Orient2d(pts[b], pts[c], pts[d]) <= 0)
                            continue;
                        if (ExactPredicates.InCircle(pts[a], pts[b], pts[c], pts[d]) <= 0)
                            continue;

                        halfEdgeToTri.Remove(DirectedEdgeKey(t1.a, t1.b));
                        halfEdgeToTri.Remove(DirectedEdgeKey(t1.b, t1.c));
                        halfEdgeToTri.Remove(DirectedEdgeKey(t1.c, t1.a));
                        halfEdgeToTri.Remove(DirectedEdgeKey(t2.a, t2.b));
                        halfEdgeToTri.Remove(DirectedEdgeKey(t2.b, t2.c));
                        halfEdgeToTri.Remove(DirectedEdgeKey(t2.c, t2.a));

                        var nt1 = new Index3i(a, b, d);
                        var nt2 = new Index3i(b, c, d);
                        tris[ti] = nt1;
                        tris[tj] = nt2;

                        halfEdgeToTri[DirectedEdgeKey(nt1.a, nt1.b)] = ti;
                        halfEdgeToTri[DirectedEdgeKey(nt1.b, nt1.c)] = ti;
                        halfEdgeToTri[DirectedEdgeKey(nt1.c, nt1.a)] = ti;
                        halfEdgeToTri[DirectedEdgeKey(nt2.a, nt2.b)] = tj;
                        halfEdgeToTri[DirectedEdgeKey(nt2.b, nt2.c)] = tj;
                        halfEdgeToTri[DirectedEdgeKey(nt2.c, nt2.a)] = tj;

                        t1 = nt1;
                        flips++;
                        changed = true;
                        break;
                    }
                }
            }
        }

        static double NormalizedTriQuality(Vector2d a, Vector2d b, Vector2d c, int normExp)
        {
            double ax = ExactPoint3.ScaleB(a.x, -normExp), ay = ExactPoint3.ScaleB(a.y, -normExp);
            double bx = ExactPoint3.ScaleB(b.x, -normExp), by = ExactPoint3.ScaleB(b.y, -normExp);
            double cx = ExactPoint3.ScaleB(c.x, -normExp), cy = ExactPoint3.ScaleB(c.y, -normExp);
            double abx = bx - ax, aby = by - ay;
            double bcx = cx - bx, bcy = cy - by;
            double cax = ax - cx, cay = ay - cy;
            double maxSide2 = Math.Max(abx * abx + aby * aby, Math.Max(bcx * bcx + bcy * bcy, cax * cax + cay * cay));
            double area2 = Math.Abs(abx * (cy - ay) - aby * (cx - ax));
            return maxSide2 > 0.0 ? area2 / maxSide2 : 0.0;
        }

        static BigInteger ExactTwiceArea(Vector2d[] pts, int[] loop)
        {
            int n = loop.Length;
            var xm = new BigInteger[n];
            var xe = new int[n];
            var ym = new BigInteger[n];
            var ye = new int[n];
            int minE = int.MaxValue;
            for (int i = 0; i < n; ++i) {
                Vector2d p = pts[loop[i]];
                ExactPoint3.Decompose(p.x, out xm[i], out xe[i]);
                ExactPoint3.Decompose(p.y, out ym[i], out ye[i]);
                if (!xm[i].IsZero && xe[i] < minE) minE = xe[i];
                if (!ym[i].IsZero && ye[i] < minE) minE = ye[i];
            }
            if (minE == int.MaxValue) return BigInteger.Zero;

            BigInteger ox = xm[0].IsZero ? BigInteger.Zero : xm[0] << (xe[0] - minE);
            BigInteger oy = ym[0].IsZero ? BigInteger.Zero : ym[0] << (ye[0] - minE);
            BigInteger sum = BigInteger.Zero;
            for (int i = 1; i + 1 < n; ++i) {
                BigInteger ax = (xm[i].IsZero ? BigInteger.Zero : xm[i] << (xe[i] - minE)) - ox;
                BigInteger ay = (ym[i].IsZero ? BigInteger.Zero : ym[i] << (ye[i] - minE)) - oy;
                BigInteger bx = (xm[i + 1].IsZero ? BigInteger.Zero : xm[i + 1] << (xe[i + 1] - minE)) - ox;
                BigInteger by = (ym[i + 1].IsZero ? BigInteger.Zero : ym[i + 1] << (ye[i + 1] - minE)) - oy;
                sum += ax * by - ay * bx;
            }
            return sum;
        }

        static bool ExactPointInLoop(Vector2d[] pts, int[] loop, Vector2d p)
        {
            bool inside = false;
            int n = loop.Length;
            for (int i = 0, j = n - 1; i < n; j = i++) {
                Vector2d a = pts[loop[j]], b = pts[loop[i]];
                if ((a.y > p.y) != (b.y > p.y)) {
                    int orient = a.y < b.y ? ExactPredicates.Orient2d(a, b, p) : ExactPredicates.Orient2d(b, a, p);
                    if (orient > 0) inside = !inside;
                }
            }
            return inside;
        }

        static void AddHalfEdge(Dictionary<long, int> map, int a, int b)
        {
            long k = DirectedEdgeKey(a, b);
            map.TryGetValue(k, out int c);
            map[k] = c + 1;
        }

        static long EdgeKey(int a, int b) => a < b ? ((long)(uint)a << 32) | (uint)b : ((long)(uint)b << 32) | (uint)a;
        static long DirectedEdgeKey(int a, int b) => ((long)(uint)a << 32) | (uint)b;
        static long ReverseEdgeKey(long k) => ((k & 0xFFFFFFFFL) << 32) | (long)((ulong)k >> 32);

        static int ComputePow2Exp(Vector2d[] pts)
        {
            double maxAbs = 0.0;
            for (int i = 0; i < pts.Length; ++i) {
                double ax = Math.Abs(pts[i].x), ay = Math.Abs(pts[i].y);
                if (ax > maxAbs) maxAbs = ax;
                if (ay > maxAbs) maxAbs = ay;
            }
            return maxAbs > 0.0 ? BinaryExp(maxAbs) : 0;
        }

        static Vector2d ScalePow2(Vector2d v, int shift)
            => shift == 0 ? v : new Vector2d(ExactPoint3.ScaleB(v.x, shift), ExactPoint3.ScaleB(v.y, shift));

        static Vector2d NormalizeScaled(Vector2d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
            if (maxAbs == 0.0) return Vector2d.Zero;
            int exp = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(v.x, -exp);
            double sy = ExactPoint3.ScaleB(v.y, -exp);
            double len = Math.Sqrt(sx * sx + sy * sy);
            return len > 0.0 ? new Vector2d(sx / len, sy / len) : Vector2d.Zero;
        }

        static Vector3d NormalizeScaled3(Vector3d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (maxAbs == 0.0) return Vector3d.Zero;
            int exp = BinaryExp(maxAbs);
            double sx = ExactPoint3.ScaleB(v.x, -exp);
            double sy = ExactPoint3.ScaleB(v.y, -exp);
            double sz = ExactPoint3.ScaleB(v.z, -exp);
            double len = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            return len > 0.0 ? new Vector3d(sx / len, sy / len, sz / len) : Vector3d.Zero;
        }

        static int BinaryExp(double x)
        {
            double ax = Math.Abs(x);
            if (ax == 0.0) return 0;
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            if (rawExp == 0) {
                double scaled = ExactPoint3.ScaleB(ax, 64);
                long sbits = BitConverter.DoubleToInt64Bits(scaled);
                return (int)((sbits >> 52) & 0x7FFL) - 1023 - 64;
            }
            return rawExp - 1023;
        }
    }
}
