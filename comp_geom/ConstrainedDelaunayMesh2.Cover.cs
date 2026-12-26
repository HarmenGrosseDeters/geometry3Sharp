// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Constrained Delaunay builder: covering subsegments with their sources, with the certificate and its grid
namespace g3
{
    public partial class ConstrainedDelaunayMesh2
    {
        internal partial class Builder
        {
            /// <summary>
            /// Augments a subsegment's markers and lock flag with any non-hull source whose input segment passes within twice the
            /// automatic tolerance (2^-40 relative) of both ends u and w (spec O11, R8).
            /// </summary>
            void CoverSubsegment(int u, int w, int ownSegId, ref bool locked, ref int m0, List<int> markerBuf,
                bool anyLocked, bool anyMarker, bool singleMarkerOnly, int uniqueMarker)
            {
                double tube = 2 * scaledTolerance;
                if (!(tube > 0)) return;
                if (!gridBuilt) BuildGrid();
                if (!gridHasSources) return;
                ++WorkCoverCalls;
                var pu = k.Pts[u]; var pw = k.Pts[w];
                double ux = Scaled(pu.x - gridX), uy = Scaled(pu.y - gridY), wx = Scaled(pw.x - gridX), wy = Scaled(pw.y - gridY);
                double tube2 = tube * tube;
                double perpFactor = 4.0 * tube2;
                // every source is in the cells it passes through; one that passes within the tube of u is in u's cell or in a cell
                // across a border within the tube (review of M2: the star of u can hide a source)
                double x = ux / gridCellX, y = uy / gridCellY, rx = tube / gridCellX, ry = tube / gridCellY;
                long x0 = MathUtil.ToLongSaturating(Math.Floor(x - rx)), x1 = MathUtil.ToLongSaturating(Math.Floor(x + rx)), y0 = MathUtil.ToLongSaturating(Math.Floor(y - ry)), y1 = MathUtil.ToLongSaturating(Math.Floor(y + ry));
                // the certificate: when no source of the candidates of u and w passes the tests at both ends, the scans below change nothing
                if (!NoCoverCertificate) {
                    if (CoverFree(u, w, ux, uy, wx, wy, tube, tube2, perpFactor, locked, m0, markerBuf)) { ++WorkCoverSkipped; return; }
                    ++WorkCoverFallbacks;
                }
                ClampToGrid(ref x0, ref x1, ref y0, ref y1);
                for (long cx = x0; cx <= x1; ++cx)
                    for (long cy = y0; cy <= y1; ++cy) {
                        if (!TryCell(cx, cy, out int at, out int end)) continue;
                        for (int q = at; q < end; ++q) {
                            int s = cellSources[q];
                            ++WorkCoverCandidates;
                            if (ConsiderCoverSource(s, ux, uy, wx, wy, tube2, perpFactor, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker))
                                return;
                        }
                    }
                // and the constraints of the triangles at both ends (in case rounding in the traversal skipped a corner cell);
                // checking e0 (spoke leaving v) and Next(e0) (opposite v) visits every edge in the closed star once (Prev(e0) shares k.Seg with the next spoke)
                for (int pass = 0; pass < 2; ++pass) {
                    int v = pass == 0 ? u : w;
                    foreach (int e0 in k.Star(v)) {
                        int c0 = k.Seg[e0];
                        if (c0 >= 0 && c0 != ownSegId) {
                            var cs = k.Sources[c0];
                            for (int si = 0; si < cs.Count; ++si) {
                                if (ConsiderCoverSource(cs[si], ux, uy, wx, wy, tube2, perpFactor, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker))
                                    return;
                            }
                        }
                        int c1 = k.Seg[Next(e0)];
                        if (c1 >= 0 && c1 != ownSegId) {
                            var cs = k.Sources[c1];
                            for (int si = 0; si < cs.Count; ++si) {
                                if (ConsiderCoverSource(cs[si], ux, uy, wx, wy, tube2, perpFactor, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker))
                                    return;
                            }
                        }
                    }
                }
            }

            // ---- the cover certificate (#2220 PR 3, docs/internal/design/CDT_M2_COVER_CERTIFICATE.md)
            // For a vertex v, the sources the cover scans of CoverSubsegment can take from it: the sources in the cells of the grid that v
            // reaches and those of the constraints in the star of v (and across it), that pass the perpendicular filter and the distance
            // test at v. Kept per vertex (computed once, a vertex has several subsegments). A source adds to a subsegment u-w only when it
            // passes both tests at u and at w, and only a candidate of u or of w is looked at: when no source of the two lists passes both
            // tests (and would add a marker or the lock), the scans add nothing and are skipped. Otherwise they run as before.
            int[] nearOff, nearLen, nearPool, nearStamp;   // (nearStamp[s] == v + 1: s is in the list of v being built)
            int nearPoolLen;
            /// <summary> for tests: scan always (the certificate off), or let the certificate always fail (the scans run after it); counters of the certificate </summary>
            internal bool NoCoverCertificate, ForceCoverFallback;
            internal long WorkCoverSkipped, WorkCoverFallbacks, WorkNearBuilt, WorkNearEntries, WorkNearDedupChecks;

            bool CoverFree(int u, int w, double ux, double uy, double wx, double wy, double tube, double tube2, double perpFactor,
                bool locked, int m0, List<int> markerBuf)
            {
                if (ForceCoverFallback) return false;
                if (nearOff == null) {
                    int vc = k.VertexCount;
                    nearOff = new int[vc]; nearLen = new int[vc];
                    for (int i = 0; i < vc; ++i) nearOff[i] = -1;
                    nearStamp = new int[sax.Length];
                    nearPool = new int[1024];
                    nearPoolLen = 0;
                    nearDirections = null;
                }
                for (int pass = 0; pass < 2; ++pass) {
                    int v = pass == 0 ? u : w;
                    if (nearOff[v] < 0) BuildNear(v, pass == 0 ? ux : wx, pass == 0 ? uy : wy, tube, tube2, perpFactor);
                    int start = nearOff[v], end = start + nearLen[v];
                    double dx = wx - ux, dy = wy - uy;
                    // a source within the tube of both ends is almost parallel to u-w: the sine of the angle is at most 2 tube / length,
                    // and the pseudo angle moves no faster than the angle. 8 tube / length leaves room for rounding
                    double spread = 8 * tube / Math.Sqrt(dx * dx + dy * dy);
                    if (nearLen[v] > CoverDirectionMin && spread < 0.25 && !NoCoverDirectionsForTests) {
                        var (keys, byKey) = NearByDirection(v);
                        double at = PseudoAngle(dx, dy), lo = at - spread - 1e-12, hi = at + spread + 1e-12;
                        // (-1 and 1 are the same line)
                        if (WouldAddBetween(keys, byKey, lo, hi, ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)
                            || (hi > 1 && WouldAddBetween(keys, byKey, -1, hi - 2, ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf))
                            || (lo < -1 && WouldAddBetween(keys, byKey, lo + 2, 1, ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)))
                            return false;
                        continue;
                    }
                    for (int i = start; i < end; ++i) {
                        ++WorkNearChecks;
                        if (CoverWouldAdd(nearPool[i], ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)) return false;
                    }
                }
                return true;
            }

            /// <summary> a vertex with more sources near it keeps them ordered by direction (else n subsegments at one point cost n^2, #4141) </summary>
            const int CoverDirectionMin = 64;
            Dictionary<int, (double[] Keys, int[] Sources)> nearDirections;
            /// <summary> for tests: every list is scanned from end to end; the sources looked at in the lists </summary>
            internal bool NoCoverDirectionsForTests;
            internal long WorkNearChecks;

            (double[] Keys, int[] Sources) NearByDirection(int v)
            {
                if (nearDirections == null) nearDirections = new Dictionary<int, (double[], int[])>();
                if (nearDirections.TryGetValue(v, out var entry)) return entry;
                int len = nearLen[v];
                var keys = new double[len];
                var byKey = new int[len];
                Array.Copy(nearPool, nearOff[v], byKey, 0, len);
                for (int i = 0; i < len; ++i) keys[i] = PseudoAngle(sdx[byKey[i]], sdy[byKey[i]]);
                Array.Sort(keys, byKey);
                nearDirections.Add(v, (keys, byKey));
                return (keys, byKey);
            }

            /// <summary> monotone in the angle of the line through (dx, dy), in [-1, 1] with -1 and 1 the same line, with slope between 1/2 and 1; no libm </summary>
            static double PseudoAngle(double dx, double dy)
            {
                if (dy < 0) { dx = -dx; dy = -dy; }
                double s = Math.Abs(dx) + dy;
                return s > 0 ? dx / s : 0;
            }

            bool WouldAddBetween(double[] keys, int[] byKey, double lo, double hi, double ux, double uy, double wx, double wy, double tube2,
                double perpFactor, bool locked, int m0, List<int> markerBuf)
            {
                int i = 0, end = keys.Length;
                while (i < end) {
                    int mid = (i + end) >> 1;
                    if (keys[mid] < lo) i = mid + 1; else end = mid;
                }
                for (; i < keys.Length && keys[i] <= hi; ++i) {
                    ++WorkNearChecks;
                    if (CoverWouldAdd(byKey[i], ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)) return true;
                }
                return false;
            }

            void BuildNear(int v, double vx, double vy, double tube, double tube2, double perpFactor)
            {
                ++WorkNearBuilt;
                int first = nearPoolLen;
                // (the cells of the grid, as CoverSubsegment reaches them from v)
                double x = vx / gridCellX, y = vy / gridCellY, rx = tube / gridCellX, ry = tube / gridCellY;
                long x0 = MathUtil.ToLongSaturating(Math.Floor(x - rx)), x1 = MathUtil.ToLongSaturating(Math.Floor(x + rx)), y0 = MathUtil.ToLongSaturating(Math.Floor(y - ry)), y1 = MathUtil.ToLongSaturating(Math.Floor(y + ry));
                ClampToGrid(ref x0, ref x1, ref y0, ref y1);
                for (long cx = x0; cx <= x1; ++cx)
                    for (long cy = y0; cy <= y1; ++cy) {
                        if (!TryCell(cx, cy, out int at, out int end)) continue;
                        for (int q = at; q < end; ++q) AddNear(v, cellSources[q], vx, vy, tube2, perpFactor);
                    }
                // (and the constraints of the triangles at v, as CoverSubsegment does at both its ends)
                foreach (int e0 in k.Star(v)) {
                    int c0 = k.Seg[e0];
                    if (c0 >= 0) {
                        var cs = k.Sources[c0];
                        for (int si = 0; si < cs.Count; ++si) AddNear(v, cs[si], vx, vy, tube2, perpFactor);
                    }
                    int c1 = k.Seg[Next(e0)];
                    if (c1 >= 0) {
                        var cs = k.Sources[c1];
                        for (int si = 0; si < cs.Count; ++si) AddNear(v, cs[si], vx, vy, tube2, perpFactor);
                    }
                }
                nearOff[v] = first; nearLen[v] = nearPoolLen - first;
                WorkNearEntries += nearLen[v];
            }

            /// <summary> for tests: the near list of a vertex (builds it if needed), and the same by a scan of every source; the grid cell size and origin (original units) </summary>
            internal int[] NearListForTests(int v)
            {
                var (ux, uy, tube, tube2, perpFactor) = CoverScalars(v);
                if (nearOff == null) { int vc = k.VertexCount; nearOff = new int[vc]; nearLen = new int[vc]; for (int i = 0; i < vc; ++i) nearOff[i] = -1; nearPool = new int[1024]; nearStamp = new int[sax.Length]; }
                if (nearOff[v] < 0) BuildNear(v, ux, uy, tube, tube2, perpFactor);
                var r = new int[nearLen[v]];
                Array.Copy(nearPool, nearOff[v], r, 0, r.Length);
                return r;
            }

            internal int[] NearListByScanForTests(int v)
            {
                var (ux, uy, tube, tube2, perpFactor) = CoverScalars(v);
                var r = new List<int>();
                for (int s = 0; s < sax.Length; ++s) {
                    if (double.IsNaN(sax[s])) continue;
                    double qx = ux - sax[s], qy = uy - say[s], c = qx * sdy[s] - qy * sdx[s];
                    if (c * c > perpFactor * sl2[s]) continue;
                    if (SegDist2(qx, qy, sdx[s], sdy[s], sl2[s]) <= tube2) r.Add(s);
                }
                return r.ToArray();
            }

            (double ux, double uy, double tube, double tube2, double perpFactor) CoverScalars(int v)
            {
                double tube = 2 * scaledTolerance;
                if (!gridBuilt) BuildGrid();
                var pv = k.Pts[v];
                return (Scaled(pv.x - gridX), Scaled(pv.y - gridY), tube, tube * tube, 4.0 * tube * tube);
            }

            internal int KernelVertexCountForTests => k.VertexCount;
            internal int KernelInfiniteForTests => k.Infinite;
            /// <summary> the y of the border between the grid rows k - 1 and k, in the units of the input </summary>
            internal double GridBorderYForTests(long row) => gridY + ExactPoint3.ScaleB(row * gridCellY, -shift);
            internal long GridRowOfForTests(double y) => (long)Math.Floor(Scaled(y - gridY) / gridCellY);

            /// <summary> s passes the perpendicular filter and the distance test of ConsiderCoverSource at the point (vx, vy) (the same expressions) </summary>
            void AddNear(int v, int s, double vx, double vy, double tube2, double perpFactor)
            {
                double ax = sax[s];
                if (double.IsNaN(ax)) return;   // a hull source
                double ay = say[s], dx = sdx[s], dy = sdy[s], l2 = sl2[s];
                double qx = vx - ax, qy = vy - ay;
                double c = qx * dy - qy * dx;
                if (c * c > perpFactor * l2) return;
                if (SegDist2(qx, qy, dx, dy, l2) > tube2) return;
                ++WorkNearDedupChecks;   // (one check per candidate: the steps of the duplicate test, a stamp compare)
                if (nearStamp[s] == v + 1) return;   // (once per list: a stamp, no scan of the list built so far, which was quadratic in the list)
                nearStamp[s] = v + 1;
                if (nearPoolLen == nearPool.Length) {
                    if (nearPool.Length >= 0x3FFFFFC7) throw new InvalidOperationException("ConstrainedDelaunayMesh2: the near lists of the cover test are too long");
                    Array.Resize(ref nearPool, 2 * nearPool.Length);
                }
                nearPool[nearPoolLen++] = s;
            }

            /// <summary> <see cref="ConsiderCoverSource"/> without its effects: the source would add the lock or a marker to the subsegment (given what it has) </summary>
            bool CoverWouldAdd(int s, double ux, double uy, double wx, double wy, double tube2, double perpFactor, bool locked, int m0, List<int> markerBuf)
            {
                bool addsLock = slock[s] && !locked;
                int mk = smark[s];
                bool addsMarker = mk != 0 && !HasMarker(mk, m0, markerBuf);
                if (!addsLock && !addsMarker) return false;
                double ax = sax[s], ay = say[s], dx = sdx[s], dy = sdy[s], l2 = sl2[s];
                double limit = perpFactor * l2;
                double qux = ux - ax, quy = uy - ay;
                double cu = qux * dy - quy * dx;
                if (cu * cu > limit) return false;
                double qwx = wx - ax, qwy = wy - ay;
                double cw = qwx * dy - qwy * dx;
                if (cw * cw > limit) return false;
                return SegDist2(qux, quy, dx, dy, l2) <= tube2 && SegDist2(qwx, qwy, dx, dy, l2) <= tube2;
            }

            bool ConsiderCoverSource(int s, double ux, double uy, double wx, double wy, double tube2, double perpFactor,
                ref bool locked, ref int m0, List<int> markerBuf,
                bool anyLocked, bool anyMarker, bool singleMarkerOnly, int uniqueMarker)
            {
                double ax = sax[s];
                if (double.IsNaN(ax)) return false;   // NaN: a hull source
                // (the lock and marker of the source as the grid took them: no copy of the 56 bytes of the Source per candidate)
                bool addsLock = slock[s] && !locked;
                int mk = smark[s];
                bool addsMarker = mk != 0 && !HasMarker(mk, m0, markerBuf);
                if (!addsLock && !addsMarker) return false;
                // conservative division-free perpendicular filter: |cross| <= (tube + 2^-50) * sqrt(l2) < 2 * tube * sqrt(l2) whenever dist <= tube
                double ay = say[s], dx = sdx[s], dy = sdy[s], l2 = sl2[s];
                double limit = perpFactor * l2;
                double qux = ux - ax, quy = uy - ay;
                double cu = qux * dy - quy * dx;
                if (cu * cu > limit) return false;
                double qwx = wx - ax, qwy = wy - ay;
                double cw = qwx * dy - qwy * dx;
                if (cw * cw > limit) return false;
                if (SegDist2(qux, quy, dx, dy, l2) <= tube2 && SegDist2(qwx, qwy, dx, dy, l2) <= tube2) {
                    if (addsLock) locked = true;
                    if (addsMarker) AddMarker(mk, ref m0, markerBuf);
                    if ((!anyLocked || locked) && (!anyMarker || (singleMarkerOnly && m0 == uniqueMarker && markerBuf.Count == 0)))
                        return true;
                }
                return false;
            }

            /// <summary>
            /// The point lies within the automatic tolerance of a source other than the given ones (the closed segment). For the
            /// refinement: a split point there would merge the two constraints' chains (O11), which refinement must not cause.
            /// </summary>
            internal bool NearOtherSource(double px, double py, DelaunayKernel2.ConstraintSourceSlice own)
            {
                if (!(scaledTolerance > 0)) return false;
                if (!gridBuilt) BuildGrid();
                if (!gridHasSources) return false;
                double x = Scaled(px - gridX) / gridCellX, y = Scaled(py - gridY) / gridCellY, rx = scaledTolerance / gridCellX, ry = scaledTolerance / gridCellY;
                long x0 = MathUtil.ToLongSaturating(Math.Floor(x - rx)), x1 = MathUtil.ToLongSaturating(Math.Floor(x + rx)), y0 = MathUtil.ToLongSaturating(Math.Floor(y - ry)), y1 = MathUtil.ToLongSaturating(Math.Floor(y + ry));
                double tol2 = scaledTolerance * scaledTolerance;
                ClampToGrid(ref x0, ref x1, ref y0, ref y1);
                for (long cx = x0; cx <= x1; ++cx)
                    for (long cy = y0; cy <= y1; ++cy) {
                        if (!TryCell(cx, cy, out int at, out int end)) continue;
                        for (int q = at; q < end; ++q) {
                            int src = cellSources[q];
                            if (own.Contains(src)) continue;
                            sources.GetCoords(src, out double ax, out double ay, out double bx, out double by);
                            if (ScaledDist2(px, py, ax, ay, bx, by, out _) <= tol2) return true;
                        }
                    }
                return false;
            }

            /// <summary> for tests: <see cref="NearOtherSource"/> by a scan of every source, the reference for the cell grid </summary>
            internal bool NearOtherSourceLinear(double px, double py, DelaunayKernel2.ConstraintSourceSlice own)
            {
                if (!(scaledTolerance > 0)) return false;
                double tol2 = scaledTolerance * scaledTolerance;
                var compactSources = sources.Items;
                for (int src = 0; src < compactSources.Count; ++src) {
                    if (compactSources[src].Hull || own.Contains(src)) continue;
                    sources.GetCoords(src, out double ax, out double ay, out double bx, out double by);
                    if (ScaledDist2(px, py, ax, ay, bx, by, out _) <= tol2) return true;
                }
                return false;
            }

            /// <summary> squared distance of a point (relative to source start) to segment (dx, dy) with squared length l2 </summary>
            static double SegDist2(double qx, double qy, double dx, double dy, double l2)
            {
                double t = l2 > 0 ? Math.Max(0, Math.Min(1, (qx * dx + qy * dy) / l2)) : 0;
                double cx = t * dx - qx, cy = t * dy - qy;
                return cx * cx + cy * cy;
            }

            // a uniform grid over the sources' bounding box, mapping cell keys to CSR ranges in cellSources; the sources'
            // start points, vectors, and squared lengths scaled and relative to the grid origin
            bool gridBuilt, gridHasSources;
            // the cells are a dense array (cx - gridMinCx) * gridNy + (cy - gridMinCy) when the traversed cells span at most
            // 4 per entry (always for the sqrt(m) grid: the box is covered by (side + 1)^2 cells), else a hash of the cell keys
            Dictionary<long, int> cellIndex;
            bool gridDense;
            long gridMinCx, gridMinCy, gridMaxCx, gridMaxCy;
            long gridNy;
            int[] cellStart, cellSources;
            /// <summary> for tests: BuildGrid runs, CoverSubsegment calls that reached the grid, and the sources they considered from the cells </summary>
            internal long WorkGridBuilds, WorkCoverCalls, WorkCoverCandidates, WorkGridHashes, WorkGridTwoPassDense;
            internal bool GridIsDenseForTests => gridDense;
            internal int[] GridCellStartForTests => cellStart;
            internal int[] GridCellSourcesForTests => cellSources;
            internal (long minCx, long maxCx, long minCy, long maxCy, long ny) GridBoundsForTests => (gridMinCx, gridMaxCx, gridMinCy, gridMaxCy, gridNy);
            double[] sax, say, sdx, sdy, sl2;
            int[] smark;
            bool[] slock;
            double gridX, gridY, gridCellX, gridCellY;

            void BuildGrid()
            {
                gridBuilt = true;
                var compactSources = sources.Items;
                int m = compactSources.Count;
                sax = new double[m]; say = new double[m]; sdx = new double[m]; sdy = new double[m]; sl2 = new double[m];
                smark = new int[m]; slock = new bool[m];
                double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
                for (int s = 0; s < m; ++s) {
                    if (compactSources[s].Hull) continue;
                    sources.GetCoords(s, out double qax, out double qay, out double qbx, out double qby);
                    minX = Math.Min(minX, Math.Min(qax, qbx)); maxX = Math.Max(maxX, Math.Max(qax, qbx));
                    minY = Math.Min(minY, Math.Min(qay, qby)); maxY = Math.Max(maxY, Math.Max(qay, qby));
                }
                ++WorkGridBuilds;
                if (minX > maxX) { gridHasSources = false; return; }
                gridX = minX; gridY = minY;
                double side = Math.Max(1, Math.Sqrt(m));
                gridCellX = Math.Max(Scaled(maxX - minX) / side, 64 * scaledTolerance);
                gridCellY = Math.Max(Scaled(maxY - minY) / side, 64 * scaledTolerance);

                long epMinCx = long.MaxValue, epMaxCx = long.MinValue, epMinCy = long.MaxValue, epMaxCy = long.MinValue;
                for (int s = 0; s < m; ++s) {
                    var q = compactSources[s];
                    if (q.Hull) { sax[s] = double.NaN; continue; }
                    sources.GetCoords(s, out double qax, out double qay, out double qbx, out double qby);
                    double ax = Scaled(qax - gridX), ay = Scaled(qay - gridY);
                    double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                    double dx = bx - ax, dy = by - ay;
                    sax[s] = ax; say[s] = ay; sdx[s] = dx; sdy[s] = dy; sl2[s] = dx * dx + dy * dy;
                    smark[s] = q.Marker; slock[s] = q.Locked;
                    long cx0 = MathUtil.ToLongSaturating(Math.Floor(ax / gridCellX));
                    long cy0 = MathUtil.ToLongSaturating(Math.Floor(ay / gridCellY));
                    long cx1 = MathUtil.ToLongSaturating(Math.Floor(bx / gridCellX));
                    long cy1 = MathUtil.ToLongSaturating(Math.Floor(by / gridCellY));
                    if (cx0 < epMinCx) epMinCx = cx0; if (cx0 > epMaxCx) epMaxCx = cx0;
                    if (cx1 < epMinCx) epMinCx = cx1; if (cx1 > epMaxCx) epMaxCx = cx1;
                    if (cy0 < epMinCy) epMinCy = cy0; if (cy0 > epMaxCy) epMaxCy = cy0;
                    if (cy1 < epMinCy) epMinCy = cy1; if (cy1 > epMaxCy) epMaxCy = cy1;
                }

                // Fast 2-pass dense counting sort: counts directly into start[cells + 2] and scatters into exact-sized
                // cellSources[len] without allocating temporary ka[]/va[]/fill[] buffers. Falls back to ka/va if
                // ForceSparseGrid is set, coordinates saturate int32 cell keys, the grid is too sparse, or a traversal overshoots.
                if (!ForceSparseGrid && !ForceGeneralGridBuild
                    && epMinCx >= int.MinValue && epMaxCx <= int.MaxValue
                    && epMinCy >= int.MinValue && epMaxCy <= int.MaxValue) {
                    long nx = epMaxCx - epMinCx + 1, ny = epMaxCy - epMinCy + 1;
                    if (nx > 0 && ny > 0 && nx <= int.MaxValue && ny <= int.MaxValue) {
                        long cellsLong = nx * ny;
                        if (cellsLong <= int.MaxValue - 2 && cellsLong <= 4L * m + 1024) {
                            int cells = (int)cellsLong;
                            var denseStart = new int[cells + 2];
                            int denseLen = 0;
                            bool ok = true;
                            for (int s = 0; s < m; ++s) {
                                if (compactSources[s].Hull) continue;
                                sources.GetCoords(s, out _, out _, out double qbx, out double qby);
                                double ax = sax[s], ay = say[s];
                                double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                                if (!TraverseCount(ax / gridCellX, ay / gridCellY, bx / gridCellX, by / gridCellY,
                                    epMinCx, epMaxCx, epMinCy, epMaxCy, ny, denseStart, ref denseLen)) {
                                    ok = false;
                                    break;
                                }
                            }
                            if (ok && denseLen > 0 && cellsLong <= 4L * denseLen + 1024) {
                                for (int c = 1; c <= cells; ++c) denseStart[c + 1] += denseStart[c];
                                var denseSorted = new int[denseLen];
                                for (int s = 0; s < m; ++s) {
                                    if (compactSources[s].Hull) continue;
                                    sources.GetCoords(s, out _, out _, out double qbx, out double qby);
                                    double ax = sax[s], ay = say[s];
                                    double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                                    TraverseScatter(ax / gridCellX, ay / gridCellY, bx / gridCellX, by / gridCellY,
                                        epMinCx, epMinCy, ny, denseStart, denseSorted, s);
                                }
                                gridHasSources = true;
                                gridDense = true;
                                gridMinCx = epMinCx; gridMinCy = epMinCy; gridMaxCx = epMaxCx; gridMaxCy = epMaxCy; gridNy = ny;
                                cellStart = denseStart; cellSources = denseSorted;
                                ++WorkGridTwoPassDense;
                                return;
                            }
                        }
                    }
                }

                int cap = Math.Max(16, 2 * m);
                var ka = new long[cap];
                var va = new int[cap];
                int len = 0;
                for (int s = 0; s < m; ++s) {
                    if (compactSources[s].Hull) continue;
                    sources.GetCoords(s, out _, out _, out double qbx, out double qby);
                    double ax = sax[s], ay = say[s];
                    double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                    Traverse(ax / gridCellX, ay / gridCellY, bx / gridCellX, by / gridCellY, ref ka, ref va, ref len, s);
                }
                gridHasSources = len > 0;
                if (len > 0 && !ForceSparseGrid && TryDenseGrid(ka, va, len)) return;
                ++WorkGridHashes;
                Array.Sort(ka, va, 0, len);
                int uniqueCount = 0;
                for (int i = 0; i < len; ++i)
                    if (i == 0 || ka[i] != ka[i - 1]) ++uniqueCount;
                var idx = new Dictionary<long, int>(uniqueCount, PairKeys.Comparer);
                var start = new int[uniqueCount + 1];
                int u = 0;
                for (int i = 0; i < len; ++i) {
                    if (i == 0 || ka[i] != ka[i - 1]) {
                        idx.Add(ka[i], u);
                        start[u++] = i;
                    }
                }
                start[u] = len;
                cellIndex = idx; cellStart = start; cellSources = va;
            }

            /// <summary>
            /// The cell entries (key, source; the sources ascend) as a dense counting sort: the same cells with the same sources, only
            /// ordered by source within a cell (the cover result is a union, so the order of the sources decides nothing). False when the keys
            /// do not decode (saturated cells) or span too many cells.
            /// </summary>
            bool TryDenseGrid(long[] ka, int[] va, int len)
            {
                long minCx = long.MaxValue, maxCx = long.MinValue, minCy = long.MaxValue, maxCy = long.MinValue;
                for (int i = 0; i < len; ++i) {
                    long key = ka[i];
                    long cx = key >> 32, cy = (int)key;
                    if (((cx << 32) ^ (cy & 0xffffffff)) != key) return false;
                    if (cx < minCx) minCx = cx; if (cx > maxCx) maxCx = cx;
                    if (cy < minCy) minCy = cy; if (cy > maxCy) maxCy = cy;
                }
                long nx = maxCx - minCx + 1, ny = maxCy - minCy + 1;
                if (nx > int.MaxValue || ny > int.MaxValue || nx * ny > 4L * len + 1024 || nx * ny > int.MaxValue - 2) return false;
                int cells = (int)(nx * ny);
                var start = new int[cells + 2];
                for (int i = 0; i < len; ++i) {
                    long key = ka[i];
                    ++start[(int)((((key >> 32) - minCx) * ny + ((int)key - minCy)) + 2)];
                }
                for (int c = 1; c <= cells; ++c) start[c + 1] += start[c];
                var sorted = new int[len];
                for (int i = 0; i < len; ++i) {
                    long key = ka[i];
                    int c = (int)(((key >> 32) - minCx) * ny + ((int)key - minCy));
                    sorted[start[c + 1]++] = va[i];
                }
                gridDense = true;
                gridMinCx = minCx; gridMinCy = minCy; gridMaxCx = maxCx; gridMaxCy = maxCy; gridNy = ny;
                cellStart = start; cellSources = sorted;
                return true;
            }

            /// <summary> the cell range of a query inside the cells that hold sources (a dense grid has no others) </summary>
            void ClampToGrid(ref long x0, ref long x1, ref long y0, ref long y1)
            {
                if (!gridDense) return;
                if (x0 < gridMinCx) x0 = gridMinCx;
                if (x1 > gridMaxCx) x1 = gridMaxCx;
                if (y0 < gridMinCy) y0 = gridMinCy;
                if (y1 > gridMaxCy) y1 = gridMaxCy;
            }

            bool TryCell(long cx, long cy, out int start, out int end)
            {
                if (gridDense) {
                    int c = (int)((cx - gridMinCx) * gridNy + (cy - gridMinCy));
                    start = cellStart[c]; end = cellStart[c + 1];
                    return start < end;
                }
                if (!cellIndex.TryGetValue((cx << 32) ^ (cy & 0xffffffff), out int at)) { start = end = 0; return false; }
                start = cellStart[at]; end = cellStart[at + 1];
                return true;
            }

            /// <summary> Pass 1 of the dense grid build: counts traversed cells directly into start[c + 2], returning false on overshoot or overflow. </summary>
            internal static bool TraverseCount(double ax, double ay, double bx, double by,
                long minCx, long maxCx, long minCy, long maxCy, long ny, int[] start, ref int len)
            {
                long cx = MathUtil.ToLongSaturating(Math.Floor(ax)), cy = MathUtil.ToLongSaturating(Math.Floor(ay)), ex = MathUtil.ToLongSaturating(Math.Floor(bx)), ey = MathUtil.ToLongSaturating(Math.Floor(by));
                double dx = bx - ax, dy = by - ay;
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                double tdx = dx != 0 ? Math.Abs(1 / dx) : double.PositiveInfinity, tdy = dy != 0 ? Math.Abs(1 / dy) : double.PositiveInfinity;
                double tx = dx != 0 ? ((sx > 0 ? cx + 1 - ax : ax - cx) * tdx) : double.PositiveInfinity;
                double ty = dy != 0 ? ((sy > 0 ? cy + 1 - ay : ay - cy) * tdy) : double.PositiveInfinity;
                long guard = Math.Abs(ex - cx) + Math.Abs(ey - cy) + 2;
                for (long i = 0; i <= guard; ++i) {
                    if (cx < minCx || cx > maxCx || cy < minCy || cy > maxCy || len == int.MaxValue) return false;
                    ++start[(int)((cx - minCx) * ny + (cy - minCy)) + 2];
                    ++len;
                    if (cx == ex && cy == ey) break;
                    if (tx < ty) { tx += tdx; cx += sx; } else { ty += tdy; cy += sy; }
                }
                return true;
            }

            /// <summary> Pass 2 of the dense grid build: scatters source into sorted[start[c + 1]++] for the exact cells counted by TraverseCount. </summary>
            static void TraverseScatter(double ax, double ay, double bx, double by,
                long minCx, long minCy, long ny, int[] start, int[] sorted, int source)
            {
                long cx = MathUtil.ToLongSaturating(Math.Floor(ax)), cy = MathUtil.ToLongSaturating(Math.Floor(ay)), ex = MathUtil.ToLongSaturating(Math.Floor(bx)), ey = MathUtil.ToLongSaturating(Math.Floor(by));
                double dx = bx - ax, dy = by - ay;
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                double tdx = dx != 0 ? Math.Abs(1 / dx) : double.PositiveInfinity, tdy = dy != 0 ? Math.Abs(1 / dy) : double.PositiveInfinity;
                double tx = dx != 0 ? ((sx > 0 ? cx + 1 - ax : ax - cx) * tdx) : double.PositiveInfinity;
                double ty = dy != 0 ? ((sy > 0 ? cy + 1 - ay : ay - cy) * tdy) : double.PositiveInfinity;
                long guard = Math.Abs(ex - cx) + Math.Abs(ey - cy) + 2;
                for (long i = 0; i <= guard; ++i) {
                    sorted[start[(int)((cx - minCx) * ny + (cy - minCy)) + 1]++] = source;
                    if (cx == ex && cy == ey) break;
                    if (tx < ty) { tx += tdx; cx += sx; } else { ty += tdy; cy += sy; }
                }
            }

            /// <summary> the unit cells a segment passes through, in order (Amanatides and Woo 1987), each once </summary>
            static void Traverse(double ax, double ay, double bx, double by, ref long[] keys, ref int[] values, ref int len, int source)
            {
                long cx = MathUtil.ToLongSaturating(Math.Floor(ax)), cy = MathUtil.ToLongSaturating(Math.Floor(ay)), ex = MathUtil.ToLongSaturating(Math.Floor(bx)), ey = MathUtil.ToLongSaturating(Math.Floor(by));
                double dx = bx - ax, dy = by - ay;
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                double tdx = dx != 0 ? Math.Abs(1 / dx) : double.PositiveInfinity, tdy = dy != 0 ? Math.Abs(1 / dy) : double.PositiveInfinity;
                double tx = dx != 0 ? ((sx > 0 ? cx + 1 - ax : ax - cx) * tdx) : double.PositiveInfinity;
                double ty = dy != 0 ? ((sy > 0 ? cy + 1 - ay : ay - cy) * tdy) : double.PositiveInfinity;
                long guard = Math.Abs(ex - cx) + Math.Abs(ey - cy) + 2;
                for (long i = 0; i <= guard; ++i) {
                    if (len == keys.Length) {
                        int newCap = 2 * keys.Length;
                        Array.Resize(ref keys, newCap);
                        Array.Resize(ref values, newCap);
                    }
                    keys[len] = (cx << 32) ^ (cy & 0xffffffff);
                    values[len] = source;
                    ++len;
                    if (cx == ex && cy == ey) break;
                    if (tx < ty) { tx += tdx; cx += sx; } else { ty += tdy; cy += sy; }
                }
            }
        }
    }
}
