// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Constrained Delaunay builder: the point Delaunay triangulation, merging near points, input validation and heights
namespace g3
{
    public partial class ConstrainedDelaunayMesh2
    {
        internal partial class Builder
        {
            DelaunayKernel2 BuildPointDtDivideAndConquer(Vector2d[] buildPts, int leafCount, bool par, out bool area)
            {
                if (par) {
                    using (var runner = new DelaunayKernel2.ParallelRunner(MaxThreads, ForceBlocksForTests))
                        return BuildPointDtDivideAndConquerWithRunner(buildPts, leafCount, runner, out area);
                }
                return BuildPointDtDivideAndConquerWithRunner(buildPts, leafCount, null, out area);
            }

            DelaunayKernel2 BuildPointDtDivideAndConquerWithRunner(Vector2d[] buildPts, int leafCount,
                DelaunayKernel2.ParallelRunner runner, out bool area)
            {
                var items = DelaunayMesh2.PartitionAlternatingCutsPacked(buildPts, leafCount, runner, out var cuts, out var leafLo, out var leafHi);
                cancel.ThrowIfCancellationRequested();
                LeavesStartForTests?.Invoke();
                var assembly = DelaunayMesh2.BuildAndAssembleFlatLeaves(items, cuts, leafLo, leafHi, runner, cancel);
                return DelaunayMesh2.MergeTree(assembly, runner, cancel, out area);
            }

            /// <summary>
            /// Points within the automatic tolerance of an earlier point are merged into it (spec O11, Q14): they get its coordinates
            /// for the triangulation, so the kernel maps them to it as exact duplicates; their slots keep their own coordinates
            /// (D17). A point merges only into a point that merged into nothing, so no chain moves anything farther than the tolerance.
            /// An exact duplicate of an earlier point takes that point's coordinates as they are then: identical inputs map to one vertex,
            /// also when the earlier one merged into a third point (a merged point is not in the cells, so the duplicate found another point
            /// within the tolerance, and the two inputs mapped differently; #863). The diagnostic counts the points merged into another
            /// point; exact duplicates, also of a merged point, are not counted
            /// </summary>
            bool MergeNearPoints(double[] x, double[] y)
            {
                if (!(scaledTolerance > 0) || n < 2) return false;
                if (!NoMergePrefilter && DelaunayKernel2.UsesRadixOrder(n) && NoPointsWithinTolerance(x, y)) return false;
                double cell = 2 * scaledTolerance, tol2 = scaledTolerance * scaledTolerance;
                double ox = x[0], oy = y[0];
                // intrusive singly-linked lists per cell (head in high 32 bits, tail in low 32 bits): preserves exact ascending
                // index order without allocating a List<int> per point
                var cells = new Dictionary<long, long>(n, PairKeys.Comparer);
                var cellNext = new int[n];
                long Key(long cx, long cy) => (cx << 32) ^ (cy & 0xffffffff);
                int merged = 0;
                var first = new Dictionary<(double, double), int>(n);
                for (int i = 0; i < n; ++i) {
                    // (keyed by the input coordinates, before any merge moved them; Run has turned -0 into 0 already)
                    if (first.TryGetValue((x[i], y[i]), out int twin)) { x[i] = x[twin]; y[i] = y[twin]; continue; }
                    first.Add((x[i], y[i]), i);
                    ++WorkMergeInserts;
                    double sx = Scaled(x[i] - ox), sy = Scaled(y[i] - oy);
                    long cx = MathUtil.ToLongSaturating(Math.Floor(sx / cell)), cy = MathUtil.ToLongSaturating(Math.Floor(sy / cell));
                    int into = -1;
                    for (long dx = -1; dx <= 1 && into < 0; ++dx)
                        for (long dy = -1; dy <= 1 && into < 0; ++dy) {
                            if (!cells.TryGetValue(Key(cx + dx, cy + dy), out long ht)) continue;
                            // (no exact duplicate of a point in the cells comes here: the cells hold first occurrences at their input
                            // coordinates, and a later occurrence took the branch above)
                            for (int j = (int)(ht >> 32); j >= 0; j = cellNext[j]) {
                                double ex = Scaled(x[i] - x[j]), ey = Scaled(y[i] - y[j]);
                                if (ex * ex + ey * ey <= tol2) { into = j; break; }
                            }
                        }
                    if (into >= 0) { x[i] = x[into]; y[i] = y[into]; ++merged; continue; }
                    long ownKey = Key(cx, cy);
                    cellNext[i] = -1;
                    if (!cells.TryGetValue(ownKey, out long ownHt)) {
                        cells.Add(ownKey, ((long)i << 32) | (uint)i);
                    } else {
                        int head = (int)(ownHt >> 32);
                        int tail = (int)ownHt;
                        cellNext[tail] = i;
                        cells[ownKey] = ((long)head << 32) | (uint)i;
                    }
                }
                if (merged > 0) diagnostics.Add(merged + " points within the automatic tolerance of another point were merged into it");
                return merged > 0;
            }

            /// <summary> ranks of the points, kept from <see cref="NoPointsWithinTolerance"/> for the insertion order while no point has moved </summary>
            DelaunayKernel2.RankedPoints ranked;
            /// <summary> for tests: the points put into the near-point hash (0 when the prefilter finds no pair) </summary>
            internal long WorkMergeInserts, WorkPrefilterSteps;
            /// <summary> for tests: run the merge without the prefilter, and build the cover grid as a hash of cell keys, as the unfiltered code does </summary>
            internal bool NoMergePrefilter, ForceSparseGrid, ForceGeneralGridBuild;

            /// <summary>
            /// An exact prefilter of <see cref="MergeNearPoints"/>: true when no two points are within the tolerance in both coordinates
            /// (the box of half side tol, which the circle of the merge test lies in), so that the merge would change nothing: no
            /// duplicates, no merges, no diagnostic. The points are taken in lexicographic (x, y) order, which the radix sorts of the
            /// insertion order produce anyway; a point is compared with the following points while their x lies within the tolerance, and
            /// in a run of equal x (a grid) the y ascend, so the run ends at the first y beyond it. The window is the tolerance itself,
            /// compared as the merge test computes the differences: with T the significand of tol (2^52 &lt;= T &lt; 2^53), the next double
            /// above tol squares to T^2 + 2T + 1 units, more than the spacing of the doubles there (at most 2^53 units, 2T + 1 &gt; 2^53), so
            /// a difference above tol has a rounded square above the rounded square of tol, and no pair outside the box passes the merge test.
            /// Worst case: the sweep takes at most 16 n + 4096 steps and then gives up (false: the merge runs as before). Points whose x differ
            /// by less than the tolerance but are not equal (a near-vertical road with noise in x) make the x window as long as the input,
            /// and the sweep quadratic, without the box ever holding two points; the budget bounds that, so that the filter costs the
            /// two radix sorts (the insertion order needs them anyway, 16 n at most more) plus O(n) steps, never more than the hash path it tries to save.
            /// </summary>
            bool NoPointsWithinTolerance(double[] x, double[] y)
            {
                var r = new DelaunayKernel2.RankedPoints(x, y);
                var lex = r.Lex;
                double win = scaledTolerance;
                long stepsAtStart = WorkPrefilterSteps, budget = 16L * n + 4096;
                int runEnd = 0;
                for (int p = 0; p < n; ++p) {
                    int ip = lex[p];
                    double xp = x[ip], yp = y[ip];
                    if (p >= runEnd) {
                        runEnd = p + 1;
                        while (runEnd < n && x[lex[runEnd]] == xp) ++runEnd;
                    }
                    for (int q = p + 1; q < n; ++q) {
                        int iq = lex[q];
                        if (++WorkPrefilterSteps - stepsAtStart > budget) return false;
                        double dx = Scaled(x[iq] - xp);
                        if (dx > win) break;
                        double dy = Scaled(y[iq] - yp);
                        if (Math.Abs(dy) <= win) return false;
                        if (dx == 0 && q < runEnd) q = runEnd - 1;   // (dy ascends within a run of equal x)
                    }
                }
                ranked = r;
                return true;
            }

            internal void Validate()
            {
                var pts = input.Points ?? throw new ArgumentException("input.Points is null");
                int ptCount = pts.Count;
                const double limit = DelaunayMesh2.CoordinateLimit;
                for (int i = 0; i < ptCount; ++i) {
                    var p = pts[i];
                    if (!(Math.Abs(p.x) <= limit) || !(Math.Abs(p.y) <= limit))
                        DelaunayMesh2.CheckCoordinate(p.x, p.y, "points[" + i + "]");
                }
                static void ThrowBadIndex(int v, string what, int count)
                    => throw new ArgumentException(what + " refers to point " + v + ", which does not exist (" + count + " points)");
                var segs = input.Segments;
                if (segs != null) {
                    int segCount = segs.Count;
                    for (int i = 0; i < segCount; ++i) {
                        var s = segs[i] ?? throw new ArgumentException("segments[" + i + "] is null");
                        if ((uint)s.A >= (uint)ptCount) ThrowBadIndex(s.A, "segments[" + i + "].A", ptCount);
                        if ((uint)s.B >= (uint)ptCount) ThrowBadIndex(s.B, "segments[" + i + "].B", ptCount);
                    }
                }
                var rings = input.Rings;
                if (rings != null) {
                    int ringCount = rings.Count;
                    for (int i = 0; i < ringCount; ++i) {
                        var r = rings[i] ?? throw new ArgumentException("rings[" + i + "] is null");
                        var rv = r.Vertices ?? throw new ArgumentException("rings[" + i + "] has no vertices");
                        for (int j = 0; j < rv.Length; ++j)
                            if ((uint)rv[j] >= (uint)ptCount) ThrowBadIndex(rv[j], "rings[" + i + "]", ptCount);
                    }
                }
                var holeSeeds = input.HoleSeeds;
                if (holeSeeds != null) {
                    int holeCount = holeSeeds.Count;
                    for (int i = 0; i < holeCount; ++i) {
                        var hs = holeSeeds[i];
                        if (!(Math.Abs(hs.x) <= limit) || !(Math.Abs(hs.y) <= limit))
                            DelaunayMesh2.CheckCoordinate(hs.x, hs.y, "holeSeeds[" + i + "]");
                    }
                }
                var regions = input.Regions;
                if (regions != null) {
                    int regionCount = regions.Count;
                    for (int i = 0; i < regionCount; ++i) {
                        var r = regions[i] ?? throw new ArgumentException("regions[" + i + "] is null");
                        if (r.Ring != null) {
                            var rr = r.Ring;
                            for (int j = 0; j < rr.Length; ++j)
                                if ((uint)rr[j] >= (uint)ptCount) ThrowBadIndex(rr[j], "regions[" + i + "]", ptCount);
                        } else {
                            var rs = r.Seed;
                            if (!(Math.Abs(rs.x) <= limit) || !(Math.Abs(rs.y) <= limit))
                                DelaunayMesh2.CheckCoordinate(rs.x, rs.y, "regions[" + i + "].Seed");
                        }
                    }
                }
                var inHeights = input.Heights;
                if (inHeights != null) {
                    if (inHeights.Count != ptCount) throw new ArgumentException("heights: one per point is needed");
                    for (int i = 0; i < ptCount; ++i)
                        if (double.IsNaN(inHeights[i]) || double.IsInfinity(inHeights[i])) throw new ArgumentException("heights[" + i + "] is not finite");
                }
            }

            internal int KV(int inputIndex) => k.Vertex[rank[inputIndex]];

            void InitHeights()
            {
                if (input.Heights == null) return;
                heights = new double[Math.Max(16, n + 1)];
                var set = new bool[n];
                for (int i = 0; i < n; ++i) {
                    int v = KV(i);
                    double z = input.Heights[i];
                    // the lowest index wins (decision D11): Representative is the lowest index of the vertex
                    if (k.Representative[v] == i) { heights[v] = z; set[v] = true; }
                }
                for (int i = 0; i < n; ++i) {
                    int v = KV(i);
                    if (k.Representative[v] != i && input.Heights[i] != heights[v])
                        diagnostics.Add("point " + i + " coincides with point " + k.Representative[v] + " but has another height; the lower index wins");
                }
            }

            /// <summary>
            /// The height of a crossing (Q9, D11): linear along the input segment with the lower index of the two that cross, between
            /// the heights of its input end points; independent of the insertion order. A diagnostic if the other segment disagrees.
            /// </summary>
            void SetCrossingHeight(int v, Piece piece, DelaunayKernel2.ConstraintSourceSlice c)
            {
                if (heights == null) return;
                if (v >= heights.Length) Array.Resize(ref heights, Math.Max(v + 1, 2 * heights.Length));
                int sa = piece.Sources == null ? piece.SingleSource : MinOf(piece.Sources);
                int sc = MinOf(c);
                double za = Along(v, sources[sa]), zc = Along(v, sources[sc]);
                heights[v] = sa <= sc ? za : zc;
                if (za != zc) diagnostics.Add("a crossing at (" + k.Pts[v].x.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ", "
                    + k.Pts[v].y.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ") lies on two constraints with different heights; the one given first wins");
            }

            static int MinOf(List<int> list)
            {
                int m = list[0];
                for (int i = 1; i < list.Count; ++i) if (list[i] < m) m = list[i];
                return m;
            }

            static int MinOf(DelaunayKernel2.ConstraintSourceSlice list)
            {
                int m = list[0];
                int c = list.Count;
                for (int i = 1; i < c; ++i) if (list[i] < m) m = list[i];
                return m;
            }

            double Along(int v, Source q)
            {
                if (q.VA < 0 || q.VB < 0) return 0;
                double dx = q.BX - q.AX, dy = q.BY - q.AY, l2 = dx * dx + dy * dy;
                var pv = k.Pts[v];
                double t = l2 > 0 ? ((pv.x - q.AX) * dx + (pv.y - q.AY) * dy) / l2 : 0;
                t = Math.Max(0, Math.Min(1, t));
                return heights[q.VA] + t * (heights[q.VB] - heights[q.VA]);
            }

            // the constrained triangulation before refinement, for the heights of Steiner points (Q9)
            int[] refV, refH;
            double[] refX, refY, refZ;

            internal void SnapshotReference()
            {
                if (heights == null) return;
                refHint = -1;
                int slots = k.TriangleSlots;
                refV = new int[3 * slots]; Array.Copy(k.V, refV, refV.Length);
                refH = new int[3 * slots]; Array.Copy(k.H, refH, refH.Length);
                refX = new double[k.VertexCount]; refY = new double[k.VertexCount]; refZ = new double[k.VertexCount];
                for (int v = 0; v < k.VertexCount; ++v) {
                    if (v == k.Infinite) continue;
                    var pv = k.Pts[v];
                    refX[v] = pv.x; refY[v] = pv.y; refZ[v] = v < heights.Length ? heights[v] : 0;
                }
            }

            /// <summary> the height of vertex v by linear interpolation on the reference triangulation (Q9) </summary>
            internal void SetHeightOnReference(int v)
            {
                if (heights == null || refV == null) return;
                if (v >= heights.Length) Array.Resize(ref heights, Math.Max(v + 1, 2 * heights.Length));
                var p = k.Point(v);
                int slots = refV.Length / 3, t = -1;
                bool Solid(int s0) => refV[3 * s0] != k.Infinite && refV[3 * s0 + 1] != k.Infinite && refV[3 * s0 + 2] != k.Infinite;
                Vector2d R(int i) => new Vector2d(refX[refV[i]], refY[refV[i]]);
                // from the triangle the last point was found in (refinement inserts near where it inserted before)
                if (refHint >= 0 && refHint < slots && Solid(refHint)) t = refHint;
                for (int s0 = 0; s0 < slots && t < 0; ++s0) if (Solid(s0)) t = s0;
                if (t < 0) return;
                // a visibility walk on a constrained triangulation that need not be Delaunay: the first edge tried is chosen by a
                // fixed pseudo-random sequence, so the walk cannot cycle for ever (a stochastic walk; review of M3); deterministic
                uint state = 2463534242u ^ (uint)v * 2654435761u;
                long guard = 8L * slots + 64;
                bool found = false;
                for (long step = 0; step < guard; ++step) {
                    state ^= state << 13; state ^= state >> 17; state ^= state << 5;
                    int start = (int)(state % 3), moved = -1;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + (start + j) % 3, f = 3 * t + (start + j + 1) % 3;
                        if (ExactPredicates.Orient2d(R(e), R(f), p) < 0) { moved = e; break; }
                    }
                    if (moved < 0) { found = true; break; }
                    int next = refH[moved] / 3;
                    if (!Solid(next)) { found = true; break; }   // outside the reference hull (a hull split rounded outwards): extrapolate
                    t = next;
                }
                if (!found) {
                    // (not expected) a scan for the containing triangle
                    for (int s0 = 0; s0 < slots; ++s0) {
                        if (!Solid(s0)) continue;
                        if (ExactPredicates.Orient2d(R(3 * s0), R(3 * s0 + 1), p) >= 0 && ExactPredicates.Orient2d(R(3 * s0 + 1), R(3 * s0 + 2), p) >= 0
                            && ExactPredicates.Orient2d(R(3 * s0 + 2), R(3 * s0), p) >= 0) { t = s0; break; }
                    }
                }
                refHint = t;
                int a = refV[3 * t], bb = refV[3 * t + 1], c = refV[3 * t + 2];
                double x0 = refX[a], y0 = refY[a], x1 = refX[bb] - x0, y1 = refY[bb] - y0, x2 = refX[c] - x0, y2 = refY[c] - y0;
                double det = x1 * y2 - y1 * x2, px = p.x - x0, py = p.y - y0;
                double l1 = (px * y2 - py * x2) / det, l2 = (x1 * py - y1 * px) / det;
                heights[v] = refZ[a] + l1 * (refZ[bb] - refZ[a]) + l2 * (refZ[c] - refZ[a]);
            }

            internal void SetHeight(int v, int u, int w)
            {
                if (heights == null) return;
                if (v >= heights.Length) Array.Resize(ref heights, Math.Max(v + 1, 2 * heights.Length));
                // linear along the piece u-w that v splits
                var pu = k.Pts[u]; var pw = k.Pts[w]; var pv = k.Pts[v];
                double dx = pw.x - pu.x, dy = pw.y - pu.y, l2 = dx * dx + dy * dy;
                double t = l2 > 0 ? ((pv.x - pu.x) * dx + (pv.y - pu.y) * dy) / l2 : 0;
                t = Math.Max(0, Math.Min(1, t));
                heights[v] = heights[u] + t * (heights[w] - heights[u]);
            }
        }
    }
}
