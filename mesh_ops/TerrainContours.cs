// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using System.Diagnostics.CodeAnalysis;

namespace gs
{
    /// <summary>Outcome of <see cref="TerrainContours.Compute"/>.</summary>
    public enum TerrainContoursStatus
    {
        Ok = 0,
        /// <summary>Missing or empty terrain, undefined <see cref="TerrainContours.UpAxis"/>, invalid interval/base/levels, or level count above <see cref="TerrainContours.MaxLevels"/>.</summary>
        InvalidInput,
        /// <summary>A coordinate of a used vertex is NaN or infinite.</summary>
        NonFiniteCoordinate,
        /// <summary>The mesh is not a manifold height field along <see cref="TerrainContours.UpAxis"/> (overlapping plan triangles, no non-vertical triangles, or inconsistent/non-manifold crossing).</summary>
        NotHeightField,
        /// <summary><see cref="TerrainContours.CancelF"/> returned true.</summary>
        Cancelled
    }

    /// <summary>
    /// One ordered contour line produced by <see cref="TerrainContours"/>.
    /// Experimental API: names and details may change before stabilisation.
    /// </summary>
    public sealed class TerrainContourLine
    {
        /// <summary>Elevation level along <see cref="TerrainContours.UpAxis"/>.</summary>
        public double Level { get; }
        /// <summary>Ordered 3D points along the contour. When <see cref="Closed"/> is true, the closing segment runs from the last point back to the first.</summary>
        public IReadOnlyList<Vector3d> Points { get; }
        /// <summary>True for a closed loop, false for an open line whose ends lie on the mesh or hole boundary.</summary>
        public bool Closed { get; }

        internal TerrainContourLine(double level, Vector3d[] points, bool closed)
        {
            Level = level;
            Points = Array.AsReadOnly(points);
            Closed = closed;
        }

        /// <summary>Creates a <see cref="DCurve3"/> copy of this contour line.</summary>
        public DCurve3 ToCurve3()
        {
            var curve = new DCurve3();
            for (int i = 0; i < Points.Count; ++i)
                curve.AppendVertex(Points[i]);
            curve.Closed = Closed;
            return curve;
        }
    }

    /// <summary>
    /// Extracts unsmoothed contour (iso-elevation) lines from a terrain TIN (<see cref="DMesh3"/> height field)
    /// as ordered open or closed 3D polylines oriented with higher ground on the left.
    /// <para>
    /// Experimental API: additive surface introduced for terrain contouring; details may adjust before stabilisation.
    /// </para>
    /// <para>
    /// Topology rule: a vertex with height &gt;= level counts as above, and only this comparison decides which edges cross
    /// and how segments connect, so the output is bit-identical under power-of-two scaling and independent of triangle order.
    /// A contour line is the boundary between "below" (&lt; level) and "not below" (&gt;= level):
    /// flat triangles at the level count as above (a plateau produces a rim line along its boundary with lower ground;
    /// a flat pit bottom at the level produces no line). A peak or a 1D ridge crest that only touches the level from below
    /// produces no line; a saddle vertex at the level may be shared by lines that touch without crossing.
    /// Edge crossings are always interpolated from the lower endpoint to the higher endpoint, with the height coordinate set
    /// directly to the level.
    /// </para>
    /// </summary>
    [Experimental("G3EXP005")]
    public sealed class TerrainContours
    {
        /// <summary>Default cap on the number of levels evaluated in a single <see cref="Compute"/> call.</summary>
        public const int DefaultMaxLevels = 10000;

        /// <summary>The terrain TIN (a height field along <see cref="UpAxis"/>).</summary>
        public DMesh3 Terrain;
        /// <summary>Elevation step when <see cref="Levels"/> is null. Must be finite and strictly positive.</summary>
        public double Interval = 1.0;
        /// <summary>Reference elevation when <see cref="Levels"/> is null; levels are <c>Base + k * Interval</c> for integer <c>k</c>.</summary>
        public double Base = 0.0;
        /// <summary>Optional explicit elevation levels. When non-null, <see cref="Interval"/> and <see cref="Base"/> are ignored.</summary>
        public IReadOnlyList<double> Levels;
        /// <summary>Maximum permitted number of levels (default <see cref="DefaultMaxLevels"/>). Requests above this cap fail with <see cref="TerrainContoursStatus.InvalidInput"/>.</summary>
        public int MaxLevels = DefaultMaxLevels;
        /// <summary>Axis along which elevation is read (default <see cref="TerrainUpAxis.Z"/>).</summary>
        public TerrainUpAxis UpAxis = TerrainUpAxis.Z;
        /// <summary>Polled during <see cref="Compute"/>; returning true cancels the run.</summary>
        public Func<bool> CancelF = () => false;

        /// <summary>Status of the last <see cref="Compute"/> call.</summary>
        public TerrainContoursStatus Status { get; private set; }
        /// <summary>Diagnostic message when <see cref="Status"/> is not <see cref="TerrainContoursStatus.Ok"/>; empty on success.</summary>
        public string Message { get; private set; } = "";
        /// <summary>Extracted contour lines in canonical order (by level, open/closed, and start coordinates).</summary>
        public IReadOnlyList<TerrainContourLine> Lines { get; private set; } = EmptyLines;
        /// <summary>Sorted unique levels evaluated in the last <see cref="Compute"/> call.</summary>
        public IReadOnlyList<double> ComputedLevels { get; private set; } = EmptyLevels;

        static readonly IReadOnlyList<TerrainContourLine> EmptyLines = Array.AsReadOnly(new TerrainContourLine[0]);
        static readonly IReadOnlyList<double> EmptyLevels = Array.AsReadOnly(new double[0]);

        public TerrainContours() { }

        public TerrainContours(DMesh3 terrain)
        {
            Terrain = terrain;
        }

        /// <summary>
        /// Computes contour lines for <see cref="Terrain"/>. Returns true on <see cref="TerrainContoursStatus.Ok"/>;
        /// on failure returns false and populates <see cref="Status"/> and <see cref="Message"/>.
        /// </summary>
        public bool Compute()
        {
            Lines = EmptyLines;
            ComputedLevels = EmptyLevels;
            Status = TerrainContoursStatus.Ok;
            Message = "";

            Func<bool> cancel = CancelF ?? (() => false);
            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            if (Terrain == null || Terrain.TriangleCount == 0 || Enum.IsDefined(typeof(TerrainUpAxis), UpAxis) == false)
                return Fail(TerrainContoursStatus.InvalidInput, "no terrain, no triangles, or an undefined up axis");
            if (MaxLevels < 1)
                return Fail(TerrainContoursStatus.InvalidInput, "MaxLevels must be at least 1");

            // 1. Validate used vertices and extract (u, v, h) coordinates.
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
            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            var u = new double[maxV];
            var v = new double[maxV];
            var h = new double[maxV];
            double zMin = double.PositiveInfinity, zMax = double.NegativeInfinity;
            for (int vid = 0; vid < maxV; ++vid) {
                if (!used[vid] || !Terrain.IsVertex(vid)) continue;
                Vector3d p = Terrain.GetVertex(vid);
                if (!IsFinite(p.x) || !IsFinite(p.y) || !IsFinite(p.z))
                    return Fail(TerrainContoursStatus.NonFiniteCoordinate, "vertex " + vid + " has a non-finite coordinate");
                double pu, pv, ph;
                ToPlanHeight(p, UpAxis, out pu, out pv, out ph);
                u[vid] = pu;
                v[vid] = pv;
                h[vid] = ph;
                if (ph < zMin) zMin = ph;
                if (ph > zMax) zMax = ph;
            }

            // 2. Build the sorted, deduplicated level list and enforce MaxLevels.
            double[] levels;
            string levelErr;
            if (!BuildLevels(zMin, zMax, out levels, out levelErr))
                return Fail(TerrainContoursStatus.InvalidInput, levelErr);
            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            // 3. Orient triangles CCW in (u, v) and verify height-field property (no plan overlaps).
            var triA = new int[triCount];
            var triB = new int[triCount];
            var triC = new int[triCount];
            var triOriented = new bool[triCount];
            var triTidToIdx = new int[Terrain.MaxTriangleID];
            for (int i = 0; i < triTidToIdx.Length; ++i) triTidToIdx[i] = -1;

            var ccwTris = new List<Triangle3d>(triCount);
            var orientation = new sbyte[triCount];
            int nonVerticalCount = 0;
            for (int idx = 0; idx < triCount; ++idx) {
                int tid = triIds[idx];
                triTidToIdx[tid] = idx;
                Index3i t = Terrain.GetTriangle(tid);
                int o = ExactPredicates.Orient2d(
                    new Vector2d(u[t.a], v[t.a]),
                    new Vector2d(u[t.b], v[t.b]),
                    new Vector2d(u[t.c], v[t.c]));
                orientation[idx] = (sbyte)Math.Sign(o);
                if (o > 0) {
                    triA[idx] = t.a; triB[idx] = t.b; triC[idx] = t.c;
                    triOriented[idx] = true;
                    nonVerticalCount++;
                    ccwTris.Add(new Triangle3d(
                        new Vector3d(u[t.a], v[t.a], 0.0),
                        new Vector3d(u[t.b], v[t.b], 0.0),
                        new Vector3d(u[t.c], v[t.c], 0.0)));
                } else if (o < 0) {
                    triA[idx] = t.a; triB[idx] = t.c; triC[idx] = t.b;
                    triOriented[idx] = true;
                    nonVerticalCount++;
                    ccwTris.Add(new Triangle3d(
                        new Vector3d(u[t.a], v[t.a], 0.0),
                        new Vector3d(u[t.c], v[t.c], 0.0),
                        new Vector3d(u[t.b], v[t.b], 0.0)));
                } else {
                    triA[idx] = t.a; triB[idx] = t.b; triC[idx] = t.c;
                    triOriented[idx] = false;
                }
            }
            if (nonVerticalCount == 0)
                return Fail(TerrainContoursStatus.NotHeightField, "terrain has no non-vertical triangles in the plan projection");
            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            bool[] border;
            if (!TerrainProfile.MarkBorders(Terrain, triIds, orientation, ccwTris.Count, out border))
                return Fail(TerrainContoursStatus.NotHeightField, "terrain has overlapping triangles in plan view");
            Triangle3d[] ccwArr = ccwTris.ToArray();
            var self = new int[ccwArr.Length];
            var borderTris = new List<Triangle3d>();
            for (int i = 0; i < self.Length; ++i) {
                self[i] = border[i] ? borderTris.Count : -1;
                if (border[i]) borderTris.Add(ccwArr[i]);
            }
            Triangle3d[] borderArr = borderTris.ToArray();
            TriangleQuadtree2d planTree = TriangleQuadtree2d.Over(borderArr, parallelBuild: true);
            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");
            bool cancelledOverlap;
            if (TerrainProfile.HasPlanOverlap(ccwArr, borderArr, self, planTree, cancel, out cancelledOverlap))
                return Fail(TerrainContoursStatus.NotHeightField, "terrain has overlapping triangles in plan view");
            if (cancelledOverlap || cancel())
                return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            // Propagate consistent orientation into vertical wall triangles via BFS across shared mesh edges.
            if (nonVerticalCount < triCount) {
                if (!OrientVerticalTriangles(triIds, triTidToIdx, triA, triB, triC, triOriented, h, cancel)) {
                    if (Status == TerrainContoursStatus.Cancelled) return false;
                    return Fail(TerrainContoursStatus.NotHeightField, "vertical wall triangles cannot be consistently oriented as a height field (contradictory winding or disconnected vertical wall)");
                }
            }

            if (levels.Length == 0) {
                ComputedLevels = EmptyLevels;
                Lines = EmptyLines;
                return true;
            }

            // 4. Bucket triangles into levels in O(T log K + totalCrossings).
            int levelCount = levels.Length;
            var bucketCount = new int[levelCount];
            var triStartLevel = new int[triCount];
            var triEndLevel = new int[triCount];
            long totalEntries = 0;

            for (int idx = 0; idx < triCount; ++idx) {
                if ((idx & 4095) == 0 && cancel())
                    return Fail(TerrainContoursStatus.Cancelled, "cancelled");
                if (!triOriented[idx]) {
                    triStartLevel[idx] = 0;
                    triEndLevel[idx] = 0;
                    continue;
                }
                double ha = h[triA[idx]], hb = h[triB[idx]], hc = h[triC[idx]];
                double tMin = ha < hb ? (ha < hc ? ha : hc) : (hb < hc ? hb : hc);
                double tMax = ha > hb ? (ha > hc ? ha : hc) : (hb > hc ? hb : hc);
                if (tMin == tMax) {
                    triStartLevel[idx] = 0;
                    triEndLevel[idx] = 0;
                    continue;
                }
                // Triangle crosses level L iff tMin < L && L <= tMax.
                int lo = UpperBound(levels, tMin);
                int hi = UpperBound(levels, tMax);
                triStartLevel[idx] = lo;
                triEndLevel[idx] = hi;
                for (int li = lo; li < hi; ++li)
                    bucketCount[li]++;
                totalEntries += (hi - lo);
            }

            if (totalEntries > int.MaxValue - 16)
                return Fail(TerrainContoursStatus.InvalidInput, "too many triangle-level crossings to allocate");

            var bucketOffset = new int[levelCount + 1];
            for (int li = 0; li < levelCount; ++li)
                bucketOffset[li + 1] = bucketOffset[li] + bucketCount[li];

            var bucketTris = new int[(int)totalEntries];
            var writePos = new int[levelCount];
            Array.Copy(bucketOffset, writePos, levelCount);
            for (int idx = 0; idx < triCount; ++idx) {
                int lo = triStartLevel[idx], hi = triEndLevel[idx];
                for (int li = lo; li < hi; ++li)
                    bucketTris[writePos[li]++] = idx;
            }
            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            // 5. Trace contour lines per level.
            var allLines = new List<TerrainContourLine>();
            var edgeNodeMap = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var knifeMap = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var nodeLo = new List<int>();
            var nodeHi = new List<int>();
            var nodeNext = new List<int>();
            var nodeHasIn = new List<bool>();
            var nodeVisited = new List<bool>();
            var nodePoints = new List<Vector3d>();
            var chainNodes = new List<int>();
            var rawPts = new List<Vector3d>();

            for (int li = 0; li < levelCount; ++li) {
                if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");
                int bStart = bucketOffset[li];
                int bEnd = bucketOffset[li + 1];
                if (bStart == bEnd) continue;

                double level = levels[li];
                edgeNodeMap.Clear();
                knifeMap.Clear();
                nodeLo.Clear();
                nodeHi.Clear();
                nodeNext.Clear();
                nodeHasIn.Clear();

                for (int bi = bStart; bi < bEnd; ++bi) {
                    int idx = bucketTris[bi];
                    int a = triA[idx], b = triB[idx], c = triC[idx];
                    bool abA = h[a] >= level;
                    bool abB = h[b] >= level;
                    bool abC = h[c] >= level;

                    int inLo = -1, inHi = -1, outLo = -1, outHi = -1;
                    // Directed edges of CCW triangle (a, b, c):
                    //   above -> below is INCOMING; below -> above is OUTGOING (higher ground on left).
                    if (abA != abB) {
                        if (abA) { inHi = a; inLo = b; } else { outLo = a; outHi = b; }
                    }
                    if (abB != abC) {
                        if (abB) { inHi = b; inLo = c; } else { outLo = b; outHi = c; }
                    }
                    if (abC != abA) {
                        if (abC) { inHi = c; inLo = a; } else { outLo = c; outHi = a; }
                    }
                    if (inLo < 0 || outLo < 0) continue;

                    int inNode = GetOrAddNode(edgeNodeMap, nodeLo, nodeHi, nodeNext, nodeHasIn, inLo, inHi);
                    int outNode = GetOrAddNode(edgeNodeMap, nodeLo, nodeHi, nodeNext, nodeHasIn, outLo, outHi);

                    if (nodeNext[inNode] >= 0 || nodeHasIn[outNode])
                        return Fail(TerrainContoursStatus.NotHeightField, "non-manifold or inconsistent contour crossing at level " + level);

                    nodeNext[inNode] = outNode;
                    nodeHasIn[outNode] = true;

                    // Detect 1D knife-edge touching the level from below on both sides:
                    // triangle emits mesh edge inHi -> outHi with h[inHi] == level, h[outHi] == level, third vertex < level.
                    if (inHi != outHi && h[inHi] == level && h[outHi] == level) {
                        long revKey = PackPair(outHi, inHi);
                        int oppInNode;
                        if (knifeMap.TryGetValue(revKey, out oppInNode)) {
                            // Opposite triangle emitted outHi -> inHi (both sides < level).
                            // Splice (inNode -> outNode, oppInNode -> oppOutNode) into (inNode -> oppOutNode, oppInNode -> outNode)
                            // to cancel the zero-width doubled-back 1D ridge/antenna/bridge while preserving degrees <= 1.
                            int oppOutNode = nodeNext[oppInNode];
                            nodeNext[inNode] = oppOutNode;
                            nodeNext[oppInNode] = outNode;
                            knifeMap.Remove(revKey);
                        } else {
                            long fwdKey = PackPair(inHi, outHi);
                            if (knifeMap.ContainsKey(fwdKey))
                                return Fail(TerrainContoursStatus.NotHeightField, "duplicate directed knife-edge at level " + level);
                            knifeMap[fwdKey] = inNode;
                        }
                    }
                }

                int nodeCount = nodeLo.Count;
                nodeVisited.Clear();
                nodePoints.Clear();
                for (int ni = 0; ni < nodeCount; ++ni) {
                    nodeVisited.Add(false);
                    nodePoints.Add(ComputeCrossingPoint(Terrain, nodeLo[ni], nodeHi[ni], h[nodeLo[ni]], h[nodeHi[ni]], level, UpAxis));
                }

                // Trace open chains first (nodes with no incoming arc and an outgoing arc).
                for (int start = 0; start < nodeCount; ++start) {
                    if (nodeHasIn[start] || nodeNext[start] < 0 || nodeVisited[start]) continue;
                    chainNodes.Clear();
                    int cur = start;
                    while (cur >= 0 && !nodeVisited[cur]) {
                        nodeVisited[cur] = true;
                        chainNodes.Add(cur);
                        cur = nodeNext[cur];
                    }
                    EmitContoursFromChain(chainNodes, false, level, nodePoints, rawPts, allLines);
                }

                // Trace closed cycles among remaining unvisited nodes.
                for (int start = 0; start < nodeCount; ++start) {
                    if (nodeVisited[start] || nodeNext[start] < 0) continue;
                    chainNodes.Clear();
                    int cur = start;
                    while (cur >= 0 && !nodeVisited[cur]) {
                        nodeVisited[cur] = true;
                        chainNodes.Add(cur);
                        cur = nodeNext[cur];
                    }
                    bool closed = (cur == start);
                    EmitContoursFromChain(chainNodes, closed, level, nodePoints, rawPts, allLines);
                }
            }

            if (cancel()) return Fail(TerrainContoursStatus.Cancelled, "cancelled");

            // 6. Sort all contour lines canonically (independent of triangle/vertex ordering and 2^k invariant).
            allLines.Sort((a, b) => CompareLines(a, b, UpAxis));

            ComputedLevels = Array.AsReadOnly(levels);
            Lines = allLines.AsReadOnly();
            return true;
        }

        bool BuildLevels(double zMin, double zMax, out double[] levels, out string error)
        {
            levels = null;
            error = null;

            if (Levels != null) {
                if (Levels.Count == 0) {
                    levels = new double[0];
                    return true;
                }
                var tmp = new double[Levels.Count];
                for (int i = 0; i < Levels.Count; ++i) {
                    double lv = Levels[i];
                    if (!IsFinite(lv)) {
                        error = "explicit level at index " + i + " is not finite";
                        return false;
                    }
                    tmp[i] = lv == 0.0 ? 0.0 : lv;
                }
                Array.Sort(tmp);
                var unique = new List<double>(tmp.Length);
                for (int i = 0; i < tmp.Length; ++i) {
                    if (i == 0 || tmp[i] != tmp[i - 1])
                        unique.Add(tmp[i]);
                }
                if (unique.Count > MaxLevels) {
                    error = "requested " + unique.Count + " levels, which exceeds MaxLevels (" + MaxLevels + ")";
                    return false;
                }
                levels = unique.ToArray();
                return true;
            }

            if (!IsFinite(Interval) || !(Interval > 0.0)) {
                error = "Interval must be finite and strictly positive";
                return false;
            }
            if (!IsFinite(Base)) {
                error = "Base must be finite";
                return false;
            }
            if (zMin == zMax) {
                levels = new double[0];
                return true;
            }

            double minOffset = zMin - Base;
            double maxOffset = zMax - Base;
            double kLoD, kHiD;
            if (double.IsInfinity(minOffset) || double.IsInfinity(maxOffset)) {
                // Halve both sides to avoid overflow when zMin/zMax and Base have opposite extreme signs.
                double halfInt = Interval * 0.5;
                if (halfInt == 0.0) {
                    error = "interval too small relative to elevation range (exceeds MaxLevels " + MaxLevels + ")";
                    return false;
                }
                kLoD = Math.Floor((zMin * 0.5 - Base * 0.5) / halfInt);
                kHiD = Math.Ceiling((zMax * 0.5 - Base * 0.5) / halfInt);
            } else {
                kLoD = Math.Floor(minOffset / Interval);
                kHiD = Math.Ceiling(maxOffset / Interval);
            }

            if (!IsFinite(kLoD) || !IsFinite(kHiD)) {
                error = "level index range overflows finite double (exceeds MaxLevels " + MaxLevels + ")";
                return false;
            }
            double spanD = kHiD - kLoD;
            if (!IsFinite(spanD) || spanD > (double)MaxLevels + 4.0) {
                error = "requested level count (~" + spanD + ") exceeds MaxLevels (" + MaxLevels + ")";
                return false;
            }

            // Guard conversion to long (double integers up to 2^53 are exact).
            const double MaxExactLong = 9007199254740990.0;
            if (Math.Abs(kLoD) > MaxExactLong || Math.Abs(kHiD) > MaxExactLong) {
                error = "level index exceeds exact integer precision";
                return false;
            }

            long kLo = (long)kLoD;
            long kHi = (long)kHiD;
            // Two-sided clamp for kLo and kHi to guarantee exact coverage of (zMin, zMax] even near 2^53.
            for (int guard = 0; guard < 8 && kLo > -(long)MaxExactLong; ++guard) {
                double prevLv = ComputeLevel(Base, kLo - 1, Interval);
                if (!IsFinite(prevLv) || prevLv <= zMin) break;
                kLo--;
            }
            while (kLo <= kHi) {
                double lv = ComputeLevel(Base, kLo, Interval);
                if (!IsFinite(lv)) {
                    error = "computed level overflows finite double";
                    return false;
                }
                if (lv > zMin) break;
                kLo++;
            }
            for (int guard = 0; guard < 8 && kHi < (long)MaxExactLong; ++guard) {
                double nextLv = ComputeLevel(Base, kHi + 1, Interval);
                if (!IsFinite(nextLv) || nextLv > zMax) break;
                kHi++;
            }
            while (kHi >= kLo) {
                double lv = ComputeLevel(Base, kHi, Interval);
                if (!IsFinite(lv)) {
                    error = "computed level overflows finite double";
                    return false;
                }
                if (lv <= zMax) break;
                kHi--;
            }

            if (kLo > kHi) {
                levels = new double[0];
                return true;
            }

            long rawCount = kHi - kLo + 1;
            if (rawCount > MaxLevels) {
                error = "requested " + rawCount + " levels, which exceeds MaxLevels (" + MaxLevels + ")";
                return false;
            }

            var list = new List<double>((int)rawCount);
            for (long k = kLo; k <= kHi; ++k) {
                double lv = ComputeLevel(Base, k, Interval);
                if (!IsFinite(lv)) {
                    error = "computed level overflows finite double";
                    return false;
                }
                if (lv > zMin && lv <= zMax && (list.Count == 0 || lv != list[list.Count - 1]))
                    list.Add(lv);
            }
            levels = list.ToArray();
            return true;
        }

        // k * interval, for an interval next to 1/n (0.1, 0.05, 0.25) computed as k / n: 3 * 0.1 is 0.30000000000000004, so a terrace at 0.3
        // would lie below its own level. n = odd * 2^e, and only odd is divided by, so the result scales with a power of two.
        static double Multiple(long k, double interval)
        {
            double n = 1.0 / interval;
            if (!(n > 1e-280 && n < 1e280) || 1.0 / n != interval) return k * interval;
            long bits = BitConverter.DoubleToInt64Bits(n);
            int e = (int)((bits >> 52) & 0x7FF) - 1075;
            long odd = (bits & 0xFFFFFFFFFFFFFL) | 0x10000000000000L;
            while ((odd & 1) == 0) { odd >>= 1; ++e; }
            if (odd > 1000000) return k * interval;
            return (double)k / odd * Math.Pow(2.0, -e);
        }

        static double ComputeLevel(double baseVal, long k, double interval)
        {
            double prod = Multiple(k, interval);
            double lv;
            if (double.IsInfinity(prod)) {
                lv = 2.0 * (baseVal * 0.5 + k * (interval * 0.5));
            } else {
                lv = baseVal + prod;
                if (double.IsInfinity(lv))
                    lv = 2.0 * (baseVal * 0.5 + prod * 0.5);
            }
            return lv == 0.0 ? 0.0 : lv;
        }

        bool OrientVerticalTriangles(
            int[] triIds,
            int[] triTidToIdx,
            int[] triA,
            int[] triB,
            int[] triC,
            bool[] triOriented,
            double[] h,
            Func<bool> cancel)
        {
            int triCount = triIds.Length;
            var queue = new Queue<int>();
            for (int idx = 0; idx < triCount; ++idx) {
                if (triOriented[idx]) queue.Enqueue(idx);
            }

            int steps = 0;
            while (queue.Count > 0) {
                if ((++steps & 4095) == 0 && cancel()) {
                    Fail(TerrainContoursStatus.Cancelled, "cancelled");
                    return false;
                }
                int idx = queue.Dequeue();
                int tid = triIds[idx];
                Index3i te = Terrain.GetTriEdges(tid);
                int a = triA[idx], b = triB[idx], c = triC[idx];
                for (int e = 0; e < 3; ++e) {
                    int eid = te[e];
                    Index2i et = Terrain.GetEdgeT(eid);
                    int otherTid = (et.a == tid) ? et.b : et.a;
                    if (otherTid == DMesh3.InvalidID) continue;
                    int otherIdx = triTidToIdx[otherTid];
                    if (otherIdx < 0) continue;

                    Index2i ev = Terrain.GetEdgeV(eid);
                    // Determine directed half-edge (p -> q) of oriented triangle idx along eid.
                    int p, q;
                    if (!TryFindDirectedEdge(a, b, c, ev.a, ev.b, out p, out q)) continue;

                    if (!triOriented[otherIdx]) {
                        // Orient otherIdx so it traverses q -> p (opposite to idx).
                        int oa = triA[otherIdx], ob = triB[otherIdx], oc = triC[otherIdx];
                        int op, oq;
                        if (!TryFindDirectedEdge(oa, ob, oc, ev.a, ev.b, out op, out oq)) return false;
                        if (op == p && oq == q) {
                            // Swap ob and oc to flip orientation.
                            triB[otherIdx] = oc;
                            triC[otherIdx] = ob;
                        }
                        triOriented[otherIdx] = true;
                        queue.Enqueue(otherIdx);
                    } else {
                        // Verify consistent orientation across the shared edge when either triangle is vertical.
                        int oa = triA[otherIdx], ob = triB[otherIdx], oc = triC[otherIdx];
                        int op, oq;
                        if (TryFindDirectedEdge(oa, ob, oc, ev.a, ev.b, out op, out oq)) {
                            if (op == p && oq == q)
                                return false;
                        }
                    }
                }
            }

            // Any remaining unoriented triangle belongs to a disconnected component with zero non-vertical triangles.
            // If it spans any height range (a floating vertical sheet), the mesh is not a height field.
            for (int idx = 0; idx < triCount; ++idx) {
                if (triOriented[idx]) continue;
                double ha = h[triA[idx]], hb = h[triB[idx]], hc = h[triC[idx]];
                if (ha != hb || hb != hc)
                    return false;
            }
            return true;
        }

        static bool TryFindDirectedEdge(int a, int b, int c, int u, int v, out int from, out int to)
        {
            if ((a == u && b == v) || (a == v && b == u)) { from = a; to = b; return true; }
            if ((b == u && c == v) || (b == v && c == u)) { from = b; to = c; return true; }
            if ((c == u && a == v) || (c == v && a == u)) { from = c; to = a; return true; }
            from = to = -1;
            return false;
        }

        void EmitContoursFromChain(
            List<int> chainNodes,
            bool closed,
            double level,
            List<Vector3d> nodePoints,
            List<Vector3d> rawPts,
            List<TerrainContourLine> outLines)
        {
            rawPts.Clear();

            for (int i = 0; i < chainNodes.Count; ++i) {
                int ni = chainNodes[i];
                Vector3d pt = nodePoints[ni];
                if (rawPts.Count > 0 && rawPts[rawPts.Count - 1] == pt)
                    continue;
                rawPts.Add(pt);
            }

            if (closed) {
                while (rawPts.Count > 1 && rawPts[rawPts.Count - 1] == rawPts[0]) {
                    rawPts.RemoveAt(rawPts.Count - 1);
                }
                if (rawPts.Count < 3) return;

                // Canonicalize raw cycle start before decomposing repeated points so
                // loop decomposition is independent of starting triangle/edge order.
                int rot = CanonicalCycleRotation(rawPts, UpAxis);
                if (rot > 0) {
                    RotateInPlace(rawPts, rot);
                }
            } else {
                if (rawPts.Count < 2) return;
            }

            // Decompose any pinched loop/chain at repeated points: a saddle vertex at the level, two vertices of a wall at one point, or
            // crossings of several edges that round to one point (a vertex next to the level, eg 0.3 and the level 3 * 0.1)
            // into simple closed cycles (and at most one simple open chain).
            var stackPts = new List<Vector3d>(rawPts.Count);
            var pointPos = new Dictionary<Vector3d, int>();

            for (int i = 0; i < rawPts.Count; ++i) {
                Vector3d pt = rawPts[i];

                // Guard against immediate backtrack A -> B -> A (e.g. if a boundary knife-edge survived).
                if (stackPts.Count >= 2 && stackPts[stackPts.Count - 2] == pt) {
                    pointPos.Remove(Key(stackPts[stackPts.Count - 1]));
                    stackPts.RemoveAt(stackPts.Count - 1);
                    continue;
                }

                int prevIdx;
                if (pointPos.TryGetValue(Key(pt), out prevIdx)) {
                    // Extract simple closed sub-cycle stackPts[prevIdx .. stackPts.Count - 1].
                    int subCount = stackPts.Count - prevIdx;
                    if (subCount >= 3) {
                        var subPts = new Vector3d[subCount];
                        for (int k = 0; k < subCount; ++k)
                            subPts[k] = stackPts[prevIdx + k];
                        CanonicalizeClosedArray(subPts, UpAxis);
                        outLines.Add(new TerrainContourLine(level, subPts, true));
                    }
                    // Pop sub-cycle vertices above prevIdx, keeping prevIdx on the stack.
                    for (int k = stackPts.Count - 1; k > prevIdx; --k)
                        pointPos.Remove(Key(stackPts[k]));
                    stackPts.RemoveRange(prevIdx + 1, stackPts.Count - (prevIdx + 1));
                } else {
                    pointPos[Key(pt)] = stackPts.Count;
                    stackPts.Add(pt);
                }
            }

            if (closed) {
                while (stackPts.Count > 1 && stackPts[stackPts.Count - 1] == stackPts[0])
                    stackPts.RemoveAt(stackPts.Count - 1);
                if (stackPts.Count >= 3) {
                    var arr = stackPts.ToArray();
                    CanonicalizeClosedArray(arr, UpAxis);
                    outLines.Add(new TerrainContourLine(level, arr, true));
                }
            } else {
                if (stackPts.Count >= 2) {
                    outLines.Add(new TerrainContourLine(level, stackPts.ToArray(), false));
                }
            }
        }

        // (-0.0 equals 0.0 but has another hash code)
        static Vector3d Key(Vector3d p) { return new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0); }

        static Vector3d ComputeCrossingPoint(DMesh3 mesh, int vLo, int vHi, double zLo, double zHi, double level, TerrainUpAxis up)
        {
            Vector3d pHi = mesh.GetVertex(vHi);
            if (zHi == level)
                return SetUpCoord(pHi, level, up);

            Vector3d pLo = mesh.GetVertex(vLo);
            double dz = zHi - zLo;
            double t;
            if (double.IsInfinity(dz)) {
                t = (level * 0.5 - zLo * 0.5) / (zHi * 0.5 - zLo * 0.5);
            } else {
                t = (level - zLo) / dz;
            }
            if (t < 0.0) t = 0.0;
            else if (t > 1.0) t = 1.0;

            double x = LerpSafe(pLo.x, pHi.x, t);
            double y = LerpSafe(pLo.y, pHi.y, t);
            double z = LerpSafe(pLo.z, pHi.z, t);
            switch (up) {
                case TerrainUpAxis.Z: return new Vector3d(x, y, level);
                case TerrainUpAxis.Y: return new Vector3d(x, level, z);
                default: return new Vector3d(level, y, z);
            }
        }

        static double LerpSafe(double a, double b, double t)
        {
            if (a == b || t <= 0.0) return a;
            if (t >= 1.0) return b;
            double d = b - a;
            if (double.IsInfinity(d))
                return 2.0 * (a * 0.5 + t * (b * 0.5 - a * 0.5));
            return a + t * d;
        }

        static Vector3d SetUpCoord(Vector3d p, double level, TerrainUpAxis up)
        {
            switch (up) {
                case TerrainUpAxis.Z: return new Vector3d(p.x, p.y, level);
                case TerrainUpAxis.Y: return new Vector3d(p.x, level, p.z);
                default: return new Vector3d(level, p.y, p.z);
            }
        }

        static int GetOrAddNode(
            Dictionary<long, int> map,
            List<int> nodeLo,
            List<int> nodeHi,
            List<int> nodeNext,
            List<bool> nodeHasIn,
            int vLo,
            int vHi)
        {
            long key = PackPair(vLo, vHi);
            int id;
            if (map.TryGetValue(key, out id)) return id;
            id = nodeLo.Count;
            map[key] = id;
            nodeLo.Add(vLo);
            nodeHi.Add(vHi);
            nodeNext.Add(-1);
            nodeHasIn.Add(false);
            return id;
        }

        static long PackPair(int a, int b)
        {
            return ((long)a << 32) | (uint)b;
        }

        // First index i in [0, arr.Length] with arr[i] > value.
        static int UpperBound(double[] arr, double value)
        {
            int lo = 0, hi = arr.Length;
            while (lo < hi) {
                int mid = lo + ((hi - lo) >> 1);
                if (arr[mid] <= value) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        static int CanonicalCycleRotation(IReadOnlyList<Vector3d> pts, TerrainUpAxis up)
        {
            int n = pts.Count;
            if (n <= 1) return 0;
            int best = 0;
            for (int i = 1; i < n; ++i) {
                int cmp = ComparePlan(pts[i], pts[best], up);
                if (cmp < 0) {
                    best = i;
                } else if (cmp == 0) {
                    for (int k = 1; k < n; ++k) {
                        int c2 = ComparePlan(pts[(i + k) % n], pts[(best + k) % n], up);
                        if (c2 != 0) {
                            if (c2 < 0) best = i;
                            break;
                        }
                    }
                }
            }
            return best;
        }

        static void CanonicalizeClosedArray(Vector3d[] pts, TerrainUpAxis up)
        {
            int rot = CanonicalCycleRotation(pts, up);
            if (rot <= 0) return;
            int n = pts.Length;
            var tmp = new Vector3d[n];
            Array.Copy(pts, rot, tmp, 0, n - rot);
            Array.Copy(pts, 0, tmp, n - rot, rot);
            Array.Copy(tmp, pts, n);
        }

        static void RotateInPlace<T>(List<T> list, int rot)
        {
            int n = list.Count;
            if (rot <= 0 || rot >= n) return;
            var tmp = new T[n];
            for (int i = 0; i < n; ++i)
                tmp[i] = list[(i + rot) % n];
            for (int i = 0; i < n; ++i)
                list[i] = tmp[i];
        }

        static int CompareLines(TerrainContourLine a, TerrainContourLine b, TerrainUpAxis up)
        {
            int c = a.Level.CompareTo(b.Level);
            if (c != 0) return c;
            c = a.Closed.CompareTo(b.Closed);
            if (c != 0) return c;
            int minN = a.Points.Count < b.Points.Count ? a.Points.Count : b.Points.Count;
            for (int i = 0; i < minN; ++i) {
                c = ComparePlan(a.Points[i], b.Points[i], up);
                if (c != 0) return c;
            }
            return a.Points.Count.CompareTo(b.Points.Count);
        }

        static int ComparePlan(Vector3d a, Vector3d b, TerrainUpAxis up)
        {
            double au, av, ah, bu, bv, bh;
            ToPlanHeight(a, up, out au, out av, out ah);
            ToPlanHeight(b, up, out bu, out bv, out bh);
            int c = au.CompareTo(bu);
            if (c != 0) return c;
            c = av.CompareTo(bv);
            if (c != 0) return c;
            return ah.CompareTo(bh);
        }

        internal static void ToPlanHeight(Vector3d p, TerrainUpAxis up, out double u, out double v, out double h)
        {
            switch (up) {
                case TerrainUpAxis.Z: u = p.x; v = p.y; h = p.z; break;
                case TerrainUpAxis.Y: u = p.z; v = p.x; h = p.y; break;
                default: u = p.y; v = p.z; h = p.x; break;
            }
        }

        internal static Vector3d FromPlanHeight(double u, double v, double h, TerrainUpAxis up)
        {
            switch (up) {
                case TerrainUpAxis.Z: return new Vector3d(u, v, h);
                case TerrainUpAxis.Y: return new Vector3d(v, h, u);
                default: return new Vector3d(h, u, v);
            }
        }

        internal static bool IsFinite(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }

        bool Fail(TerrainContoursStatus status, string message)
        {
            Status = status;
            Message = message;
            Lines = EmptyLines;
            ComputedLevels = EmptyLevels;
            return false;
        }
    }
}
