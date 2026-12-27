// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using System.Diagnostics.CodeAnalysis;

namespace gs
{
    /// <summary>Outcome of <see cref="TerrainProfile.Compute"/>.</summary>
    public enum TerrainProfileStatus
    {
        Ok = 0,
        /// <summary>Missing or empty terrain, undefined <see cref="TerrainProfile.UpAxis"/>, or missing/too-short <see cref="TerrainProfile.Path"/> (&lt; 2 points).</summary>
        InvalidInput,
        /// <summary>A coordinate of <see cref="TerrainProfile.Path"/> or of a used terrain vertex is NaN or infinite.</summary>
        NonFiniteCoordinate,
        /// <summary>The mesh is not a height field along <see cref="TerrainProfile.UpAxis"/> (overlapping plan triangles or no non-vertical triangles).</summary>
        NotHeightField,
        /// <summary><see cref="TerrainProfile.CancelF"/> returned true.</summary>
        Cancelled
    }

    /// <summary>
    /// One sample along a terrain height profile produced by <see cref="TerrainProfile"/>.
    /// Experimental API: names and details may change before stabilisation.
    /// </summary>
    public struct TerrainProfileSample
    {
        /// <summary>Cumulative plan length from the start of <see cref="TerrainProfile.Path"/>.</summary>
        public double Station { get; }
        /// <summary>3D position on the terrain surface (height interpolated along <see cref="TerrainProfile.UpAxis"/>).</summary>
        public Vector3d Point { get; }

        public TerrainProfileSample(double station, Vector3d point)
        {
            Station = station;
            Point = point;
        }
    }

    /// <summary>
    /// A station interval where <see cref="TerrainProfile.Path"/> lies outside the terrain or over a mesh hole.
    /// No heights are guessed inside a gap.
    /// Experimental API: names and details may change before stabilisation.
    /// </summary>
    public struct TerrainProfileGap
    {
        /// <summary>Plan station where the gap begins.</summary>
        public double StartStation { get; }
        /// <summary>Plan station where the gap ends.</summary>
        public double EndStation { get; }

        public TerrainProfileGap(double startStation, double endStation)
        {
            StartStation = startStation;
            EndStation = endStation;
        }
    }

    /// <summary>
    /// Extracts the exact piecewise-linear height profile of a terrain TIN (<see cref="DMesh3"/> height field)
    /// along a plan-view polyline.
    /// <para>
    /// Experimental API: additive surface introduced for terrain profiles; details may adjust before stabilisation.
    /// </para>
    /// <para>
    /// Produces a sample at every path vertex inside or on the terrain and at every crossing of the path with a
    /// non-vertical triangle edge in plan view, using <see cref="ExactPredicates.Orient2d"/> and exact rational
    /// parameter ordering on ties. A vertical wall produces two samples at the same station (arrival height then
    /// departure height). Portions of the path outside the terrain or over holes are reported in <see cref="Gaps"/>
    /// with no guessed heights. Output is independent of triangle order and bit-identical under power-of-two scaling.
    /// </para>
    /// </summary>
    [Experimental("G3EXP005")]
    public sealed class TerrainProfile
    {
        /// <summary>The terrain TIN (a height field along <see cref="UpAxis"/>).</summary>
        public DMesh3 Terrain;
        /// <summary>
        /// Polyline in plan coordinates corresponding to <see cref="UpAxis"/>:
        /// (x, y) for <see cref="TerrainUpAxis.Z"/>, (z, x) for <see cref="TerrainUpAxis.Y"/>,
        /// (y, z) for <see cref="TerrainUpAxis.X"/>. Must contain at least 2 points.
        /// </summary>
        public IReadOnlyList<Vector2d> Path;
        /// <summary>Axis along which elevation is read (default <see cref="TerrainUpAxis.Z"/>).</summary>
        public TerrainUpAxis UpAxis = TerrainUpAxis.Z;
        /// <summary>Polled during <see cref="Compute"/>; returning true cancels the run.</summary>
        public Func<bool> CancelF = () => false;

        /// <summary>Status of the last <see cref="Compute"/> call.</summary>
        public TerrainProfileStatus Status { get; private set; }
        /// <summary>Diagnostic message when <see cref="Status"/> is not <see cref="TerrainProfileStatus.Ok"/>; empty on success.</summary>
        public string Message { get; private set; } = "";
        /// <summary>Ordered profile samples along <see cref="Path"/>.</summary>
        public IReadOnlyList<TerrainProfileSample> Samples { get; private set; } = EmptySamples;
        /// <summary>Ordered station ranges where <see cref="Path"/> is outside the terrain or over holes.</summary>
        public IReadOnlyList<TerrainProfileGap> Gaps { get; private set; } = EmptyGaps;
        /// <summary>Total plan length of <see cref="Path"/>.</summary>
        public double TotalLength { get; private set; }

        static readonly IReadOnlyList<TerrainProfileSample> EmptySamples = Array.AsReadOnly(new TerrainProfileSample[0]);
        static readonly IReadOnlyList<TerrainProfileGap> EmptyGaps = Array.AsReadOnly(new TerrainProfileGap[0]);

        const double EpsUnit = 1.1102230246251565e-16; // 2^-53

        public TerrainProfile() { }

        public TerrainProfile(DMesh3 terrain)
        {
            Terrain = terrain;
        }

        /// <summary>
        /// Computes the height profile along <see cref="Path"/>. Returns true on <see cref="TerrainProfileStatus.Ok"/>;
        /// on failure returns false and populates <see cref="Status"/> and <see cref="Message"/>.
        /// </summary>
        public bool Compute()
        {
            Samples = EmptySamples;
            Gaps = EmptyGaps;
            TotalLength = 0.0;
            Status = TerrainProfileStatus.Ok;
            Message = "";

            Func<bool> cancel = CancelF ?? (() => false);
            if (cancel()) return Fail(TerrainProfileStatus.Cancelled, "cancelled");

            if (Terrain == null || Terrain.TriangleCount == 0 || Enum.IsDefined(typeof(TerrainUpAxis), UpAxis) == false)
                return Fail(TerrainProfileStatus.InvalidInput, "no terrain, no triangles, or an undefined up axis");
            if (Path == null || Path.Count < 2)
                return Fail(TerrainProfileStatus.InvalidInput, "Path must contain at least 2 points");

            int pathCount = Path.Count;
            var pathPts = new Vector2d[pathCount];
            for (int i = 0; i < pathCount; ++i) {
                Vector2d pt = Path[i];
                if (!TerrainContours.IsFinite(pt.x) || !TerrainContours.IsFinite(pt.y))
                    return Fail(TerrainProfileStatus.NonFiniteCoordinate, "Path point " + i + " has a non-finite coordinate");
                pathPts[i] = pt;
            }
            if (cancel()) return Fail(TerrainProfileStatus.Cancelled, "cancelled");

            if (!Prepare(cancel)) return false;
            Triangle3d[] tris = preparedTris;
            Index3i[] triVids = preparedVids;
            TriangleQuadtree2d tree = preparedTree;

            // 3. Sweep each path segment against the spatial index.
            var samples = new List<TerrainProfileSample>();
            var gaps = new List<TerrainProfileGap>();
            var candidates = new List<int>();
            var pieces = new List<ClipPiece>();
            var rawBreaks = new List<ParamT>();
            var uniqueBreaks = new List<ParamT>();

            double cumStation = 0.0;
            for (int seg = 0; seg < pathCount - 1; ++seg) {
                if (cancel()) return Fail(TerrainProfileStatus.Cancelled, "cancelled");

                Vector2d A = pathPts[seg];
                Vector2d B = pathPts[seg + 1];
                double segLen = SegmentLength(A, B);
                if (!TerrainContours.IsFinite(cumStation + segLen))
                    return Fail(TerrainProfileStatus.NonFiniteCoordinate, "cumulative profile station overflows finite double");

                candidates.Clear();
                tree.QuerySegment(A, B, candidates);

                if (segLen == 0.0) {
                    // Degenerate zero-length segment: only point-sample A when no prior segment already sampled this station
                    // (avoids injecting a spurious upper-shelf jump when arriving at the foot of a vertical wall).
                    if (samples.Count == 0 || samples[samples.Count - 1].Station != cumStation) {
                        bool hitAny = false;
                        double bestZ = double.NegativeInfinity;
                        for (int ci = 0; ci < candidates.Count; ++ci) {
                            int tidx = candidates[ci];
                            if (!QuadtreeGeometry2d.Contains(tris[tidx], A)) continue;
                            double z = EvaluateTriangleHeightAtPoint(tris[tidx], A);
                            if (!hitAny || z > bestZ) {
                                bestZ = z;
                                hitAny = true;
                            }
                        }
                        if (hitAny) {
                            Vector3d pt3 = TerrainContours.FromPlanHeight(A.x, A.y, bestZ, UpAxis);
                            AppendSampleDedup(samples, cumStation, pt3);
                        }
                    }
                    continue;
                }

                pieces.Clear();
                for (int ci = 0; ci < candidates.Count; ++ci) {
                    int tidx = candidates[ci];
                    ClipPiece piece;
                    if (ClipSegmentToTriangle(A, B, tris[tidx], triVids[tidx], out piece))
                        pieces.Add(piece);
                }

                double segEnd = cumStation + segLen;
                if (pieces.Count == 0) {
                    AppendOrMergeGap(gaps, samples, cumStation, segEnd);
                    cumStation = segEnd;
                    continue;
                }

                // Build sorted unique exact breakpoints T_0 < T_1 < ... < T_m in [0, 1].
                rawBreaks.Clear();
                for (int i = 0; i < pieces.Count; ++i) {
                    rawBreaks.Add(pieces[i].Enter);
                    rawBreaks.Add(pieces[i].Exit);
                }
                rawBreaks.Sort((x, y) => CompareParamCanonical(x, y, A, B));

                uniqueBreaks.Clear();
                for (int i = 0; i < rawBreaks.Count; ++i) {
                    if (uniqueBreaks.Count == 0 || CompareParam(uniqueBreaks[uniqueBreaks.Count - 1], rawBreaks[i], A, B) != 0)
                        uniqueBreaks.Add(rawBreaks[i]);
                }

                int bpCount = uniqueBreaks.Count;
                int elemCount = bpCount - 1;
                var covered = new bool[elemCount];
                var elemZLeft = new double[elemCount];
                var elemZRight = new double[elemCount];
                var elemMidZ = new double[elemCount];
                var hasGraze = new bool[bpCount];
                var grazeZ = new double[bpCount];

                // Precompute rounded t for each breakpoint, then refine any close pair via exact rationals
                // so bpT and bpStation are guaranteed monotonic even when cancellation error exceeds spacing.
                var bpT = new double[bpCount];
                var bpExact = new bool[bpCount];
                for (int j = 0; j < bpCount; ++j) {
                    ParamT p = uniqueBreaks[j];
                    bpT[j] = ResolveDoubleT(p, A, B);
                    bpExact[j] = (p.Kind <= 1) || p.NeedsExactValue;
                }
                for (int j = 1; j < bpCount; ++j) {
                    double margin = uniqueBreaks[j - 1].Err + uniqueBreaks[j].Err;
                    if (bpT[j] <= bpT[j - 1] || (bpT[j] - bpT[j - 1]) <= margin) {
                        if (!bpExact[j - 1]) {
                            bpT[j - 1] = ResolveExactDoubleT(uniqueBreaks[j - 1], A, B);
                            bpExact[j - 1] = true;
                        }
                        if (!bpExact[j]) {
                            bpT[j] = ResolveExactDoubleT(uniqueBreaks[j], A, B);
                            bpExact[j] = true;
                        }
                    }
                }

                var bpStation = new double[bpCount];
                var bpPlan = new Vector2d[bpCount];
                for (int j = 0; j < bpCount; ++j) {
                    ParamT p = uniqueBreaks[j];
                    double tv = bpT[j];
                    if (p.Kind == 0) {
                        bpStation[j] = cumStation;
                        bpPlan[j] = A;
                    } else if (p.Kind == 1) {
                        bpStation[j] = segEnd;
                        bpPlan[j] = B;
                    } else if (p.Kind == 3) {
                        bpStation[j] = cumStation + tv * segLen;
                        bpPlan[j] = p.Q0;
                    } else {
                        bpStation[j] = cumStation + tv * segLen;
                        bpPlan[j] = new Vector2d(LerpSafe(A.x, B.x, tv), LerpSafe(A.y, B.y, tv));
                    }
                }

                // Assign each clipped piece to its exact breakpoint index range [bi0, bi1].
                for (int pi = 0; pi < pieces.Count; ++pi) {
                    ClipPiece cp = pieces[pi];
                    int bi0 = BinarySearchParam(uniqueBreaks, cp.Enter, A, B);
                    int bi1 = BinarySearchParam(uniqueBreaks, cp.Exit, A, B);
                    if (bi0 == bi1) {
                        // Point graze at breakpoint bi0.
                        double gz = cp.ZEnter;
                        if (!hasGraze[bi0] || gz > grazeZ[bi0]) {
                            hasGraze[bi0] = true;
                            grazeZ[bi0] = gz;
                        }
                    } else {
                        for (int j = bi0; j < bi1; ++j) {
                            double zl, zr;
                            if (j == bi0 && j + 1 == bi1) {
                                zl = cp.ZEnter;
                                zr = cp.ZExit;
                            } else {
                                // T-junction along a collinear edge: interpolate along this triangle's linear segment.
                                zl = (j == bi0) ? cp.ZEnter : EvaluateTriangleHeightAtPoint(cp.Tri, bpPlan[j]);
                                zr = (j + 1 == bi1) ? cp.ZExit : EvaluateTriangleHeightAtPoint(cp.Tri, bpPlan[j + 1]);
                            }
                            double midZ = 0.5 * zl + 0.5 * zr;
                            if (!covered[j] || midZ > elemMidZ[j] || (midZ == elemMidZ[j] && (zl > elemZLeft[j] || (zl == elemZLeft[j] && zr > elemZRight[j])))) {
                                covered[j] = true;
                                elemZLeft[j] = zl;
                                elemZRight[j] = zr;
                                elemMidZ[j] = midZ;
                            }
                        }
                    }
                }

                // Gap before first breakpoint if T_0 > 0.
                if (uniqueBreaks[0].Kind != 0)
                    AppendOrMergeGap(gaps, samples, cumStation, bpStation[0]);

                // Emit samples at each breakpoint and gaps over uncovered elementary intervals.
                for (int j = 0; j < bpCount; ++j) {
                    bool hasLeft = (j > 0 && covered[j - 1]);
                    bool hasRight = (j < elemCount && covered[j]);
                    double st = bpStation[j];
                    Vector2d plan = bpPlan[j];

                    if (hasLeft && hasRight) {
                        double zArr = elemZRight[j - 1];
                        double zDep = elemZLeft[j];
                        AppendSampleDedup(samples, st, TerrainContours.FromPlanHeight(plan.x, plan.y, zArr, UpAxis));
                        if (zDep != zArr) {
                            // Vertical wall: emit second sample at exact same station with departure height.
                            samples.Add(new TerrainProfileSample(st, TerrainContours.FromPlanHeight(plan.x, plan.y, zDep, UpAxis)));
                        }
                    } else if (hasLeft) {
                        double zArr = elemZRight[j - 1];
                        AppendSampleDedup(samples, st, TerrainContours.FromPlanHeight(plan.x, plan.y, zArr, UpAxis));
                    } else if (hasRight) {
                        double zDep = elemZLeft[j];
                        AppendSampleDedup(samples, st, TerrainContours.FromPlanHeight(plan.x, plan.y, zDep, UpAxis));
                    } else if (hasGraze[j]) {
                        AppendSampleDedup(samples, st, TerrainContours.FromPlanHeight(plan.x, plan.y, grazeZ[j], UpAxis));
                    }

                    if (j < elemCount && !covered[j]) {
                        AppendOrMergeGap(gaps, samples, bpStation[j], bpStation[j + 1]);
                    }
                }

                // Gap after last breakpoint if T_m < 1.
                if (uniqueBreaks[bpCount - 1].Kind != 1)
                    AppendOrMergeGap(gaps, samples, bpStation[bpCount - 1], segEnd);

                cumStation = segEnd;
            }

            TotalLength = cumStation;
            Samples = samples.AsReadOnly();
            Gaps = gaps.AsReadOnly();
            return true;
        }

        // The checked triangles and their index, kept for the next Compute with another Path on the same unchanged terrain.
        DMesh3 preparedTerrain;
        int preparedStamp;
        TerrainUpAxis preparedAxis;
        Triangle3d[] preparedTris;
        Index3i[] preparedVids;
        TriangleQuadtree2d preparedTree;

        bool Prepare(Func<bool> cancel)
        {
            if (preparedTree != null && preparedTerrain == Terrain && preparedStamp == Terrain.ShapeTimestamp && preparedAxis == UpAxis)
                return true;
            preparedTree = null;
            int stamp = Terrain.ShapeTimestamp;
            // 1. Validate used terrain vertices and extract (u, v, h).
            int maxV = Terrain.MaxVertexID;
            var used = new bool[maxV];
            int triCount = Terrain.TriangleCount;
            var triIds = new int[triCount];
            int tPos = 0;
            foreach (int tid in Terrain.TriangleIndices()) {
                triIds[tPos++] = tid;
                Index3i t = Terrain.GetTriangle(tid);
                used[t.a] = used[t.b] = used[t.c] = true;
            }

            var u = new double[maxV];
            var v = new double[maxV];
            var h = new double[maxV];
            for (int vid = 0; vid < maxV; ++vid) {
                if (!used[vid] || !Terrain.IsVertex(vid)) continue;
                Vector3d p = Terrain.GetVertex(vid);
                if (!TerrainContours.IsFinite(p.x) || !TerrainContours.IsFinite(p.y) || !TerrainContours.IsFinite(p.z))
                    return Fail(TerrainProfileStatus.NonFiniteCoordinate, "vertex " + vid + " has a non-finite coordinate");
                double pu, pv, ph;
                TerrainContours.ToPlanHeight(p, UpAxis, out pu, out pv, out ph);
                u[vid] = pu;
                v[vid] = pv;
                h[vid] = ph;
            }
            if (cancel()) return Fail(TerrainProfileStatus.Cancelled, "cancelled");

            // 2. Collect non-vertical triangles in canonical CCW vertex order and verify height-field property.
            var triList = new List<Triangle3d>(triCount);
            var vidList = new List<Index3i>(triCount);
            var orientation = new sbyte[triCount];
            for (int i = 0; i < triCount; ++i) {
                Index3i t = Terrain.GetTriangle(triIds[i]);
                Vector2d pa = new Vector2d(u[t.a], v[t.a]);
                Vector2d pb = new Vector2d(u[t.b], v[t.b]);
                Vector2d pc = new Vector2d(u[t.c], v[t.c]);
                int o = ExactPredicates.Orient2d(pa, pb, pc);
                orientation[i] = (sbyte)Math.Sign(o);
                if (o == 0) continue;

                int a = t.a, b = (o > 0) ? t.b : t.c, c = (o > 0) ? t.c : t.b;
                // Canonical cyclic CCW rotation starting at lexicographically smallest (u, v) vertex,
                // so interior height interpolation is independent of triangle vertex ordering.
                Vector2d p0 = new Vector2d(u[a], v[a]);
                Vector2d p1 = new Vector2d(u[b], v[b]);
                Vector2d p2 = new Vector2d(u[c], v[c]);
                if (CompareUV(p1, p0) < 0 && CompareUV(p1, p2) <= 0) {
                    int tmp = a; a = b; b = c; c = tmp;
                } else if (CompareUV(p2, p0) < 0 && CompareUV(p2, p1) < 0) {
                    int tmp = c; c = b; b = a; a = tmp;
                }
                triList.Add(new Triangle3d(
                    new Vector3d(u[a], v[a], h[a]),
                    new Vector3d(u[b], v[b], h[b]),
                    new Vector3d(u[c], v[c], h[c])));
                vidList.Add(new Index3i(a, b, c));
            }
            if (triList.Count == 0)
                return Fail(TerrainProfileStatus.NotHeightField, "terrain has no non-vertical triangles in the plan projection");
            if (cancel()) return Fail(TerrainProfileStatus.Cancelled, "cancelled");

            bool[] border;
            if (!MarkBorders(Terrain, triIds, orientation, triList.Count, out border))
                return Fail(TerrainProfileStatus.NotHeightField, "terrain has overlapping triangles in plan view");
            Triangle3d[] tris = triList.ToArray();
            Index3i[] triVids = vidList.ToArray();
            TriangleQuadtree2d tree = TriangleQuadtree2d.Over(tris, parallelBuild: true);
            if (cancel()) return Fail(TerrainProfileStatus.Cancelled, "cancelled");

            int[] borderIds = Enumerable.Range(0, tris.Length).Where(k => border[k]).ToArray();
            bool cancelledOverlap;
            if (HasPlanOverlap(Array.ConvertAll(borderIds, k => tris[k]), tris, borderIds, tree, cancel, out cancelledOverlap))
                return Fail(TerrainProfileStatus.NotHeightField, "terrain has overlapping triangles in plan view");
            if (cancelledOverlap || cancel())
                return Fail(TerrainProfileStatus.Cancelled, "cancelled");

            preparedTris = tris;
            preparedVids = triVids;
            preparedTree = tree;
            preparedTerrain = Terrain;
            preparedStamp = stamp;
            preparedAxis = UpAxis;
            return true;
        }

        struct ParamT
        {
            // 0 = exact 0 (A), 1 = exact 1 (B), 2 = interior crossing with edge (Q0, Q1), 3 = exact mesh vertex Q0 on AB.
            public byte Kind;
            public long EdgeKey;
            public Vector2d Q0, Q1;
            public double Approx;
            public double Err;
            public bool NeedsExactValue;

            public static ParamT Zero { get { return new ParamT { Kind = 0, Approx = 0.0, Err = 0.0 }; } }
            public static ParamT One { get { return new ParamT { Kind = 1, Approx = 1.0, Err = 0.0 }; } }
        }

        struct ClipPiece
        {
            public ParamT Enter, Exit;
            public double ZEnter, ZExit;
            public Triangle3d Tri;
        }

        static bool ClipSegmentToTriangle(Vector2d A, Vector2d B, in Triangle3d tri, Index3i vids, out ClipPiece piece)
        {
            piece = default(ClipPiece);
            Vector2d p0 = new Vector2d(tri.V0.x, tri.V0.y);
            Vector2d p1 = new Vector2d(tri.V1.x, tri.V1.y);
            Vector2d p2 = new Vector2d(tri.V2.x, tri.V2.y);

            ParamT tEnter = ParamT.Zero;
            ParamT tExit = ParamT.One;
            int enterEdge = -1, exitEdge = -1;

            // Clip [tEnter, tExit] against the 3 CCW half-planes of tri.
            if (!ClipHalfPlane(A, B, p0, p1, vids.a, vids.b, 0, ref tEnter, ref tExit, ref enterEdge, ref exitEdge))
                return false;
            if (!ClipHalfPlane(A, B, p1, p2, vids.b, vids.c, 1, ref tEnter, ref tExit, ref enterEdge, ref exitEdge))
                return false;
            if (!ClipHalfPlane(A, B, p2, p0, vids.c, vids.a, 2, ref tEnter, ref tExit, ref enterEdge, ref exitEdge))
                return false;

            if (CompareParam(tEnter, tExit, A, B) > 0)
                return false;

            double zEnter = EvaluateEndpointHeight(A, B, tri, tEnter, enterEdge);
            double zExit = (CompareParam(tEnter, tExit, A, B) == 0)
                ? zEnter
                : EvaluateEndpointHeight(A, B, tri, tExit, exitEdge);

            piece = new ClipPiece {
                Enter = tEnter,
                Exit = tExit,
                ZEnter = zEnter,
                ZExit = zExit,
                Tri = tri
            };
            return true;
        }

        static bool ClipHalfPlane(
            Vector2d A, Vector2d B,
            Vector2d q0, Vector2d q1,
            int v0, int v1,
            int edgeIdx,
            ref ParamT tEnter, ref ParamT tExit,
            ref int enterEdge, ref int exitEdge)
        {
            int sA = ExactPredicates.Orient2d(q0, q1, A);
            int sB = ExactPredicates.Orient2d(q0, q1, B);

            if (sA < 0 && sB < 0) return false;
            if (sA >= 0 && sB >= 0) return true;

            if (sA < 0) {
                // Entering half-plane (q0, q1).
                ParamT t = (sB == 0) ? ParamT.One : MakeEdgeParam(A, B, q0, q1, v0, v1);
                if (CompareParam(t, tEnter, A, B) > 0) {
                    tEnter = t;
                    enterEdge = (t.Kind >= 2) ? edgeIdx : -1;
                }
            } else {
                // Exiting half-plane (q0, q1): sA >= 0, sB < 0.
                ParamT t = (sA == 0) ? ParamT.Zero : MakeEdgeParam(A, B, q0, q1, v0, v1);
                if (CompareParam(t, tExit, A, B) < 0) {
                    tExit = t;
                    exitEdge = (t.Kind >= 2) ? edgeIdx : -1;
                }
            }
            return true;
        }

        static ParamT MakeEdgeParam(Vector2d A, Vector2d B, Vector2d q0, Vector2d q1, int v0, int v1)
        {
            // Canonicalize (q0, q1) by (u, v) coordinate order so opposite/shared edges produce identical parameters.
            Vector2d c0, c1;
            if (CompareUV(q0, q1) <= 0) { c0 = q0; c1 = q1; } else { c0 = q1; c1 = q0; }

            // Exact vertex hit on AB: all incident edges yield the exact same ParamT independent of triangle order.
            if (ExactPredicates.Orient2d(A, B, c0) == 0)
                return MakeVertexParam(A, B, c0);
            if (ExactPredicates.Orient2d(A, B, c1) == 0)
                return MakeVertexParam(A, B, c1);

            int loV = v0 < v1 ? v0 : v1;
            int hiV = v0 < v1 ? v1 : v0;
            long key = ((long)loV << 32) | (uint)hiV;

            double approx, err;
            bool needsExact;
            ComputeOrientRatio(c0, c1, A, B, out approx, out err, out needsExact);

            return new ParamT {
                Kind = 2,
                EdgeKey = key,
                Q0 = c0,
                Q1 = c1,
                Approx = approx,
                Err = err,
                NeedsExactValue = needsExact
            };
        }

        static ParamT MakeVertexParam(Vector2d A, Vector2d B, Vector2d V)
        {
            if (V == A) return ParamT.Zero;
            if (V == B) return ParamT.One;

            double numD, denD;
            if (UseXAxis(A, B)) {
                double span = B.x - A.x;
                if (double.IsInfinity(span)) {
                    numD = V.x * 0.5 - A.x * 0.5;
                    denD = B.x * 0.5 - A.x * 0.5;
                } else {
                    numD = V.x - A.x;
                    denD = span;
                }
            } else {
                double span = B.y - A.y;
                if (double.IsInfinity(span)) {
                    numD = V.y * 0.5 - A.y * 0.5;
                    denD = B.y * 0.5 - A.y * 0.5;
                } else {
                    numD = V.y - A.y;
                    denD = span;
                }
            }
            double approx = numD / denD;
            bool needsExact = !TerrainContours.IsFinite(approx);
            double err = needsExact ? 1.0 : 8.0 * EpsUnit;
            return new ParamT {
                Kind = 3,
                EdgeKey = -1,
                Q0 = V,
                Q1 = V,
                Approx = needsExact ? 0.5 : approx,
                Err = err,
                NeedsExactValue = needsExact
            };
        }

        // Exact power-of-two rescaling of a double without rounding (netstandard2.0 / net48 compatible).
        internal static double ScalePow2(double value, int expDelta)
        {
            if (value == 0.0 || expDelta == 0) return value;
            if (expDelta > 1022) {
                int half = expDelta >> 1;
                return (value * Math.Pow(2.0, half)) * Math.Pow(2.0, expDelta - half);
            }
            if (expDelta < -1022) {
                int half = expDelta / 2;
                return (value * Math.Pow(2.0, half)) * Math.Pow(2.0, expDelta - half);
            }
            return value * Math.Pow(2.0, expDelta);
        }

        internal static int BinaryExponent(double absVal)
        {
            long bits = BitConverter.DoubleToInt64Bits(absVal);
            int biased = (int)((bits >> 52) & 0x7FF);
            if (biased != 0) return biased - 1023;
            // Subnormal: normalize by 2^54 to extract exact exponent.
            long nbits = BitConverter.DoubleToInt64Bits(absVal * 18014398509481984.0);
            return ((int)((nbits >> 52) & 0x7FF) - 1023) - 54;
        }

        // Computes |Orient2d(e0, e1, p0)| / (|Orient2d(e0, e1, p0)| + |Orient2d(e0, e1, p1)|)
        // with a rigorous upper bound on |approx - exact|. Pre-normalizes inputs by a single power of two so
        // normal and extreme 2^k exponents (±500) execute identical mantissa operations with zero overflow/underflow.
        internal static void ComputeOrientRatio(
            Vector2d e0, Vector2d e1, Vector2d p0, Vector2d p1,
            out double approx, out double err, out bool needsExact)
        {
            double maxAbs = Math.Max(
                Math.Max(Math.Max(Math.Abs(e0.x), Math.Abs(e0.y)), Math.Max(Math.Abs(e1.x), Math.Abs(e1.y))),
                Math.Max(Math.Max(Math.Abs(p0.x), Math.Abs(p0.y)), Math.Max(Math.Abs(p1.x), Math.Abs(p1.y))));
            if (maxAbs == 0.0) {
                approx = 0.5; err = 1.0; needsExact = true; return;
            }
            int shift = -BinaryExponent(maxAbs);
            double e0x = ScalePow2(e0.x, shift), e0y = ScalePow2(e0.y, shift);
            double e1x = ScalePow2(e1.x, shift), e1y = ScalePow2(e1.y, shift);
            double p0x = ScalePow2(p0.x, shift), p0y = ScalePow2(p0.y, shift);
            double p1x = ScalePow2(p1.x, shift), p1y = ScalePow2(p1.y, shift);

            double dx = e1x - e0x, dy = e1y - e0y;
            double ax = p0x - e0x, ay = p0y - e0y;
            double bx = p1x - e0x, by = p1y - e0y;

            double a1 = dx * ay, a2 = dy * ax;
            double b1 = dx * by, b2 = dy * bx;
            double dA = a1 - a2;
            double dB = b1 - b2;
            double magA = Math.Abs(a1) + Math.Abs(a2);
            double magB = Math.Abs(b1) + Math.Abs(b2);

            double absA = Math.Abs(dA);
            double absB = Math.Abs(dB);
            double sum = absA + absB;

            const double MinNormal = 2.2250738585072014e-308;
            if (!TerrainContours.IsFinite(magA) || !TerrainContours.IsFinite(magB) || !TerrainContours.IsFinite(sum) ||
                absA < MinNormal * 1e16 || absB < MinNormal * 1e16 || sum == 0.0) {
                approx = 0.5;
                err = 1.0;
                needsExact = true;
                return;
            }

            double errA = 8.0 * EpsUnit * magA;
            double errB = 8.0 * EpsUnit * magB;
            if (errA >= 0.25 * absA || errB >= 0.25 * absB) {
                approx = 0.5;
                err = 1.0;
                needsExact = true;
                return;
            }

            approx = absA / sum;
            err = 2.0 * (errA + errB) / sum + 8.0 * EpsUnit;
            // Require exact BigInteger value if cancellation eroded more than ~8 bits of precision.
            needsExact = (errA > 2.842170943040401e-14 * absA) || (errB > 2.842170943040401e-14 * absB);
        }

        static double ResolveDoubleT(ParamT p, Vector2d A, Vector2d B)
        {
            if (p.Kind == 0) return 0.0;
            if (p.Kind == 1) return 1.0;
            if (!p.NeedsExactValue) return p.Approx;
            return ResolveExactDoubleT(p, A, B);
        }

        static double ResolveExactDoubleT(ParamT p, Vector2d A, Vector2d B)
        {
            if (p.Kind == 0) return 0.0;
            if (p.Kind == 1) return 1.0;
            BigInteger num, den;
            ExactParamFraction(p, A, B, out num, out den);
            return ExactPoint3.ToDouble(num, den, 0);
        }

        static int CompareParamCanonical(ParamT x, ParamT y, Vector2d A, Vector2d B)
        {
            int c = CompareParam(x, y, A, B);
            if (c != 0) return c;
            // Prefer exact vertex representation (Kind 3) over edge representation (Kind 2) on ties,
            // then break remaining ties canonically by (Q0, Q1) coordinates.
            c = y.Kind.CompareTo(x.Kind);
            if (c != 0) return c;
            c = CompareUV(x.Q0, y.Q0);
            if (c != 0) return c;
            return CompareUV(x.Q1, y.Q1);
        }

        static int CompareParam(ParamT x, ParamT y, Vector2d A, Vector2d B)
        {
            if (x.Kind == 0) return y.Kind == 0 ? 0 : -1;
            if (y.Kind == 0) return 1;
            if (x.Kind == 1) return y.Kind == 1 ? 0 : 1;
            if (y.Kind == 1) return -1;

            if (x.Kind == 3 && y.Kind == 3) {
                if (x.Q0 == y.Q0) return 0;
                if (UseXAxis(A, B))
                    return B.x > A.x ? x.Q0.x.CompareTo(y.Q0.x) : y.Q0.x.CompareTo(x.Q0.x);
                return B.y > A.y ? x.Q0.y.CompareTo(y.Q0.y) : y.Q0.y.CompareTo(x.Q0.y);
            }

            if (x.Kind == 2 && y.Kind == 2) {
                if (x.EdgeKey == y.EdgeKey) return 0;
                if (x.Q0 == y.Q0 && x.Q1 == y.Q1) return 0;
            }

            double diff = x.Approx - y.Approx;
            double bound = x.Err + y.Err;
            if (Math.Abs(diff) > bound)
                return diff < 0.0 ? -1 : 1;

            BigInteger xNum, xDen, yNum, yDen;
            ExactParamFraction(x, A, B, out xNum, out xDen);
            ExactParamFraction(y, A, B, out yNum, out yDen);
            return (xNum * yDen).CompareTo(yNum * xDen);
        }

        static void ExactParamFraction(ParamT p, Vector2d A, Vector2d B, out BigInteger num, out BigInteger den)
        {
            if (p.Kind == 3) {
                // Exact 1D ratio along the non-degenerate axis of AB (p.Q0 lies exactly on line AB).
                bool useX = UseXAxis(A, B);
                double aCoord = useX ? A.x : A.y;
                double bCoord = useX ? B.x : B.y;
                double vCoord = useX ? p.Q0.x : p.Q0.y;
                int minExp = int.MaxValue;
                AccumMinExp(aCoord, ref minExp);
                AccumMinExp(bCoord, ref minExp);
                AccumMinExp(vCoord, ref minExp);
                if (minExp == int.MaxValue) minExp = 0;
                BigInteger ai = ScaledInt(aCoord, minExp);
                BigInteger bi = ScaledInt(bCoord, minExp);
                BigInteger vi = ScaledInt(vCoord, minExp);
                num = vi - ai;
                den = bi - ai;
                if (den.Sign < 0) { num = -num; den = -den; }
                return;
            }
            ExactOrientRatio(p.Q0, p.Q1, A, B, out num, out den);
        }

        static int BinarySearchParam(List<ParamT> sorted, ParamT target, Vector2d A, Vector2d B)
        {
            int lo = 0, hi = sorted.Count - 1;
            while (lo <= hi) {
                int mid = lo + ((hi - lo) >> 1);
                int cmp = CompareParam(sorted[mid], target, A, B);
                if (cmp == 0) return mid;
                if (cmp < 0) lo = mid + 1;
                else hi = mid - 1;
            }
            return lo;
        }

        // Exact rational |Orient2d(e0, e1, p0)| / (|Orient2d(e0, e1, p0)| + |Orient2d(e0, e1, p1)|)
        // using minimal power-of-two integer scaling (exact across the full IEEE-754 double range and 2^k invariant).
        internal static void ExactOrientRatio(Vector2d e0, Vector2d e1, Vector2d p0, Vector2d p1, out BigInteger num, out BigInteger den)
        {
            int minExp = int.MaxValue;
            AccumMinExp(e0.x, ref minExp); AccumMinExp(e0.y, ref minExp);
            AccumMinExp(e1.x, ref minExp); AccumMinExp(e1.y, ref minExp);
            AccumMinExp(p0.x, ref minExp); AccumMinExp(p0.y, ref minExp);
            AccumMinExp(p1.x, ref minExp); AccumMinExp(p1.y, ref minExp);
            if (minExp == int.MaxValue) minExp = 0;

            BigInteger e0x = ScaledInt(e0.x, minExp), e0y = ScaledInt(e0.y, minExp);
            BigInteger e1x = ScaledInt(e1.x, minExp), e1y = ScaledInt(e1.y, minExp);
            BigInteger p0x = ScaledInt(p0.x, minExp), p0y = ScaledInt(p0.y, minExp);
            BigInteger p1x = ScaledInt(p1.x, minExp), p1y = ScaledInt(p1.y, minExp);

            BigInteger dx = e1x - e0x, dy = e1y - e0y;
            BigInteger dA = BigInteger.Abs(dx * (p0y - e0y) - dy * (p0x - e0x));
            BigInteger dB = BigInteger.Abs(dx * (p1y - e0y) - dy * (p1x - e0x));
            num = dA;
            den = dA + dB;
        }

        internal static void AccumMinExp(double value, ref int minExp)
        {
            if (value == 0.0) return;
            long bits = BitConverter.DoubleToInt64Bits(value);
            int biased = (int)((bits >> 52) & 0x7FF);
            int exp2 = (biased == 0) ? -1074 : (biased - 1075);
            if (exp2 < minExp) minExp = exp2;
        }

        internal static BigInteger ScaledInt(double value, int baseExp)
        {
            if (value == 0.0) return BigInteger.Zero;
            long bits = BitConverter.DoubleToInt64Bits(value);
            int biased = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            int exp2;
            if (biased == 0) {
                exp2 = -1074;
            } else {
                mantissa |= 0x10000000000000L;
                exp2 = biased - 1075;
            }
            if (bits < 0) mantissa = -mantissa;
            int shift = exp2 - baseExp;
            return shift == 0 ? new BigInteger(mantissa) : (new BigInteger(mantissa) << shift);
        }

        static double EvaluateEndpointHeight(Vector2d A, Vector2d B, in Triangle3d tri, ParamT t, int edgeIdx)
        {
            if (t.Kind == 0) return EvaluateTriangleHeightAtPoint(tri, A);
            if (t.Kind == 1) return EvaluateTriangleHeightAtPoint(tri, B);

            // Crossing of AB with triangle edge edgeIdx.
            Vector3d ev0, ev1;
            switch (edgeIdx) {
                case 0: ev0 = tri.V0; ev1 = tri.V1; break;
                case 1: ev0 = tri.V1; ev1 = tri.V2; break;
                default: ev0 = tri.V2; ev1 = tri.V0; break;
            }
            Vector2d p0 = new Vector2d(ev0.x, ev0.y);
            Vector2d p1 = new Vector2d(ev1.x, ev1.y);
            // Canonicalize edge orientation by (u, v) coordinates so adjacent triangles produce bit-identical heights.
            if (CompareUV(p0, p1) > 0) {
                Vector3d tv = ev0; ev0 = ev1; ev1 = tv;
                Vector2d tp = p0; p0 = p1; p1 = tp;
            }

            if (ev0.z == ev1.z) return ev0.z;

            int o0 = ExactPredicates.Orient2d(A, B, p0);
            if (o0 == 0) return ev0.z;
            int o1 = ExactPredicates.Orient2d(A, B, p1);
            if (o1 == 0) return ev1.z;

            double sApprox, sErr;
            bool sNeedsExact;
            ComputeOrientRatio(A, B, p0, p1, out sApprox, out sErr, out sNeedsExact);
            double s;
            if (sNeedsExact) {
                BigInteger num, den;
                ExactOrientRatio(A, B, p0, p1, out num, out den);
                s = ExactPoint3.ToDouble(num, den, 0);
            } else {
                s = sApprox;
            }
            return LerpSafe(ev0.z, ev1.z, s);
        }

        static double EvaluateTriangleHeightAtPoint(in Triangle3d tri, Vector2d pt)
        {
            Vector2d p0 = new Vector2d(tri.V0.x, tri.V0.y);
            Vector2d p1 = new Vector2d(tri.V1.x, tri.V1.y);
            Vector2d p2 = new Vector2d(tri.V2.x, tri.V2.y);

            if (pt == p0) return tri.V0.z;
            if (pt == p1) return tri.V1.z;
            if (pt == p2) return tri.V2.z;

            // If pt lies exactly on an edge, interpolate along that canonicalized edge so both incident triangles agree bit-for-bit.
            if (ExactPredicates.Orient2d(p0, p1, pt) == 0)
                return InterpolateOnEdge(tri.V0, tri.V1, pt);
            if (ExactPredicates.Orient2d(p1, p2, pt) == 0)
                return InterpolateOnEdge(tri.V1, tri.V2, pt);
            if (ExactPredicates.Orient2d(p2, p0, pt) == 0)
                return InterpolateOnEdge(tri.V2, tri.V0, pt);

            return QuadtreeGeometry2d.Height(tri, pt);
        }

        static double InterpolateOnEdge(Vector3d a, Vector3d b, Vector2d pt)
        {
            Vector2d pa = new Vector2d(a.x, a.y), pb = new Vector2d(b.x, b.y);
            if (CompareUV(pa, pb) > 0) {
                Vector3d t = a; a = b; b = t;
                Vector2d tp = pa; pa = pb; pb = tp;
            }
            if (a.z == b.z) return a.z;

            double s;
            if (UseXAxis(pa, pb)) {
                double span = pb.x - pa.x;
                s = double.IsInfinity(span)
                    ? (pt.x * 0.5 - pa.x * 0.5) / (pb.x * 0.5 - pa.x * 0.5)
                    : (pt.x - pa.x) / span;
            } else {
                double span = pb.y - pa.y;
                s = double.IsInfinity(span)
                    ? (pt.y * 0.5 - pa.y * 0.5) / (pb.y * 0.5 - pa.y * 0.5)
                    : (pt.y - pa.y) / span;
            }
            if (s < 0.0) s = 0.0;
            else if (s > 1.0) s = 1.0;
            return LerpSafe(a.z, b.z, s);
        }

        // Selects the dominant axis consistently even when one component difference overflows double.
        internal static bool UseXAxis(Vector2d a, Vector2d b)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            if (double.IsInfinity(dx) || double.IsInfinity(dy)) {
                dx = b.x * 0.5 - a.x * 0.5;
                dy = b.y * 0.5 - a.y * 0.5;
            }
            return Math.Abs(dx) >= Math.Abs(dy);
        }

        static void AppendSampleDedup(List<TerrainProfileSample> samples, double station, Vector3d pt)
        {
            if (samples.Count > 0) {
                TerrainProfileSample last = samples[samples.Count - 1];
                if (last.Station == station && last.Point == pt)
                    return;
            }
            samples.Add(new TerrainProfileSample(station, pt));
        }

        static void AppendOrMergeGap(List<TerrainProfileGap> gaps, List<TerrainProfileSample> samples, double start, double end)
        {
            if (!(end > start)) return;
            if (gaps.Count > 0) {
                TerrainProfileGap last = gaps[gaps.Count - 1];
                // Merge adjacent gaps across a path vertex only if no sample was recorded at the join station.
                bool hasSampleAtJoin = samples.Count > 0 && samples[samples.Count - 1].Station == start;
                if (last.EndStation == start && !hasSampleAtJoin) {
                    gaps[gaps.Count - 1] = new TerrainProfileGap(last.StartStation, end);
                    return;
                }
            }
            gaps.Add(new TerrainProfileGap(start, end));
        }

        internal static int CompareUV(Vector2d a, Vector2d b)
        {
            int c = a.x.CompareTo(b.x);
            return c != 0 ? c : a.y.CompareTo(b.y);
        }

        // Overflow-, underflow-, and 2^k-scaling-invariant Euclidean segment length.
        internal static double SegmentLength(Vector2d a, Vector2d b)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            if (double.IsInfinity(dx) || double.IsInfinity(dy)) {
                dx = b.x * 0.5 - a.x * 0.5;
                dy = b.y * 0.5 - a.y * 0.5;
                return 2.0 * HypotInvariant(dx, dy);
            }
            return HypotInvariant(dx, dy);
        }

        static double HypotInvariant(double dx, double dy)
        {
            double ax = Math.Abs(dx);
            double ay = Math.Abs(dy);
            double m = ax >= ay ? ax : ay;
            if (m == 0.0) return 0.0;
            double r = (ax >= ay ? ay : ax) / m;
            return m * Math.Sqrt(1.0 + r * r);
        }

        internal static double LerpSafe(double a, double b, double t)
        {
            if (a == b || t <= 0.0) return a;
            if (t >= 1.0) return b;
            double d = b - a;
            if (double.IsInfinity(d))
                return 2.0 * (a * 0.5 + t * (b * 0.5 - a * 0.5));
            return a + t * d;
        }

        // Marks the non-vertical triangles with an edge that has no non-vertical triangle on its other side. orientation: the sign of Orient2d of
        // each triangle (0: vertical), planIndex: its index in border. False at a fold: two triangles that lie on the same side of a shared edge.
        internal static bool MarkBorders(DMesh3 mesh, int[] triIds, sbyte[] orientation, int planCount, out bool[] border)
        {
            var side = new sbyte[mesh.MaxEdgeID];      // 0: no triangle yet, +-1: one, on that side, 2: one on each side
            border = new bool[planCount];
            for (int i = 0; i < triIds.Length; ++i) {
                if (orientation[i] == 0) continue;
                Index3i t = mesh.GetTriangle(triIds[i]), e = mesh.GetTriEdges(triIds[i]);
                for (int k = 0; k < 3; ++k) {
                    sbyte s = (t[k] < t[(k + 1) % 3]) ? orientation[i] : (sbyte)-orientation[i];
                    if (side[e[k]] == s) return false;
                    side[e[k]] = (side[e[k]] == 0) ? s : (sbyte)2;
                }
            }
            for (int i = 0, n = 0; i < triIds.Length; ++i) {
                if (orientation[i] == 0) continue;
                Index3i e = mesh.GetTriEdges(triIds[i]);
                border[n++] = side[e.a] != 2 || side[e.b] != 2 || side[e.c] != 2;
            }
            return true;
        }

        // Exact 2D triangle-overlap check over CCW plan triangles using TriangleQuadtree2d (zero per-pair heap allocation,
        // early exit on first overlap or cancellation). Equivalent to TerrainVolumeDifference.XYOverlaps(mesh) > 0.
        // One of queries and indexed holds all triangles, the other only those of MarkBorders. That is enough: the number of triangles that
        // cover a plan point changes only across free borders (at an edge with two triangles one lies on each side, else it is a fold). So a region
        // covered twice ends at a free border, and the triangle of that border overlaps another one there.
        internal static bool HasPlanOverlap(Triangle3d[] queries, Triangle3d[] indexed, int[] self, TriangleQuadtree2d tree, Func<bool> cancel, out bool cancelled)
        {
            cancelled = false;
            int n = queries.Length;

            int found = 0;
            int wasCancelled = 0;
            var cancelLock = new object();
            gParallel.ForEach(Interval1i.Range(n), i => {
                if (System.Threading.Volatile.Read(ref found) != 0 || System.Threading.Volatile.Read(ref wasCancelled) != 0)
                    return;
                if ((i & 1023) == 0) {
                    bool stop;
                    lock (cancelLock) {
                        stop = (System.Threading.Volatile.Read(ref wasCancelled) != 0) || cancel();
                    }
                    if (stop) {
                        System.Threading.Interlocked.Exchange(ref wasCancelled, 1);
                        return;
                    }
                }
                ref Triangle3d ta = ref queries[i];
                var a0 = new Vector2d(ta.V0.x, ta.V0.y);
                var a1 = new Vector2d(ta.V1.x, ta.V1.y);
                var a2 = new Vector2d(ta.V2.x, ta.V2.y);
                var box = new AxisAlignedBox2d(
                    Math.Min(a0.x, Math.Min(a1.x, a2.x)),
                    Math.Min(a0.y, Math.Min(a1.y, a2.y)),
                    Math.Max(a0.x, Math.Max(a1.x, a2.x)),
                    Math.Max(a0.y, Math.Max(a1.y, a2.y)));
                var visitor = new OverlapVisitor {
                    Tris = indexed,
                    SelfIdx = self[i],      // (the same triangle in indexed, -1: not there)
                    A0 = a0, A1 = a1, A2 = a2,
                    Box = box
                };
                if (tree.Traverse(ref visitor))
                    System.Threading.Interlocked.Exchange(ref found, 1);
            });

            if (found != 0) return true;
            if (wasCancelled != 0) cancelled = true;
            return false;
        }

        struct OverlapVisitor : IQuadtreeVisitor2d
        {
            public Triangle3d[] Tris;
            public int SelfIdx;
            public Vector2d A0, A1, A2;
            public AxisAlignedBox2d Box;

            public bool TestRegion(AxisAlignedBox2d region)
            {
                return region.Min.x <= Box.Max.x && region.Max.x >= Box.Min.x &&
                       region.Min.y <= Box.Max.y && region.Max.y >= Box.Min.y;
            }

            public bool Visit(int id)
            {
                if (id == SelfIdx) return false;
                ref Triangle3d tb = ref Tris[id];
                var b0 = new Vector2d(tb.V0.x, tb.V0.y);
                var b1 = new Vector2d(tb.V1.x, tb.V1.y);
                var b2 = new Vector2d(tb.V2.x, tb.V2.y);
                if (Math.Max(b0.x, Math.Max(b1.x, b2.x)) < Box.Min.x ||
                    Math.Min(b0.x, Math.Min(b1.x, b2.x)) > Box.Max.x ||
                    Math.Max(b0.y, Math.Max(b1.y, b2.y)) < Box.Min.y ||
                    Math.Min(b0.y, Math.Min(b1.y, b2.y)) > Box.Max.y)
                    return false;
                return !Separated(A0, A1, A2, b0, b1, b2) && !Separated(b0, b1, b2, A0, A1, A2);
            }

            static bool Separated(Vector2d t0, Vector2d t1, Vector2d t2, Vector2d u0, Vector2d u1, Vector2d u2)
            {
                if (ExactPredicates.Orient2d(t0, t1, u0) <= 0 && ExactPredicates.Orient2d(t0, t1, u1) <= 0 && ExactPredicates.Orient2d(t0, t1, u2) <= 0)
                    return true;
                if (ExactPredicates.Orient2d(t1, t2, u0) <= 0 && ExactPredicates.Orient2d(t1, t2, u1) <= 0 && ExactPredicates.Orient2d(t1, t2, u2) <= 0)
                    return true;
                if (ExactPredicates.Orient2d(t2, t0, u0) <= 0 && ExactPredicates.Orient2d(t2, t0, u1) <= 0 && ExactPredicates.Orient2d(t2, t0, u2) <= 0)
                    return true;
                return false;
            }
        }

        bool Fail(TerrainProfileStatus status, string message)
        {
            Status = status;
            Message = message;
            Samples = EmptySamples;
            Gaps = EmptyGaps;
            TotalLength = 0.0;
            return false;
        }
    }
}
