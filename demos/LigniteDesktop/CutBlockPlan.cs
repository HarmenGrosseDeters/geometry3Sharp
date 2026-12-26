using System;
using System.Collections.Generic;
using g3;

namespace LigniteDesktop
{
    /// <summary>
    /// Planned cut blocks for the bucket-wheel excavators (step B of docs/internal/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md, section 8).
    /// A block is the ring sector one stand reaches, cut top-down in slices; each slice is cut with a column cutter whose top lies above all ground in its
    /// footprint, so an exact difference with it cannot leave a roof. Whether the wheel reaches that ground is decided once, at plan time, from the exact
    /// chunk solids (<see cref="FootprintMaxZ"/>), not per strip on grid samples.
    /// </summary>
    public static class CutBlockPlan
    {
        /// <summary> how far above the nominal reach top the wheel still cuts (m). ASSUMED: the wheel's own radius is about 10 m, so the reach top is not a plane. </summary>
        public const double ReachToleranceM = 0.5;

        /// <summary> clearance of the column cutter's top above the highest ground the reach check allows (m) </summary>
        public const double ColumnHeadroomM = 1.0;

        /// <summary> window of the column cutter for a slice with floor <paramref name="floorZ"/> under a stand whose reach top is <paramref name="reachTopZ"/>: its top lies <see cref="ColumnHeadroomM"/> above the highest ground the reach check accepts </summary>
        public static double ColumnWindow(double floorZ, double reachTopZ) => Math.Max(0.5, reachTopZ + ReachToleranceM + ColumnHeadroomM - floorZ);

        /// <summary>
        /// Plan footprint of <see cref="ExactDigWorld.BuildCutter"/> with the same arguments: the polygon between its inner and outer chord arcs, counter-clockwise,
        /// with the same angular segmentation, so it is exactly the cutter's plan projection. Null if the cutter is empty or a full circle (an annulus has no simple polygon).
        /// </summary>
        public static List<Vector2d> CutterFootprint(double px, double py, double axis, double lo, double hi, double rIn, double rOut, double floorZ, double window, double tanBatter, double zMin)
        {
            double floor = Math.Max(floorZ, zMin + 1.0);
            double top = floor + Math.Max(0.5, window);
            double r0 = Math.Max(rIn, 0.5);
            if (!(rOut - r0 > 0.01) || lo + hi <= 1e-9) return null;
            double rB = tanBatter > 0.05 ? rOut + Math.Min((top - floor) / tanBatter, 80.0) : rOut;
            double total = lo + hi;
            if (total >= 2 * Math.PI - 1e-9) return null;
            int segs = Math.Max(1, (int)Math.Ceiling(total / (2.0 * Math.PI / 180.0)));
            double a0 = axis - lo;
            var poly = new List<Vector2d>(2 * segs + 2);
            for (int k = 0; k <= segs; ++k) {
                double th = a0 + total * k / segs;
                poly.Add(new Vector2d(px + rB * Math.Cos(th), py + rB * Math.Sin(th)));
            }
            for (int k = segs; k >= 0; --k) {
                double th = a0 + total * k / segs;
                poly.Add(new Vector2d(px + r0 * Math.Cos(th), py + r0 * Math.Sin(th)));
            }
            return poly;
        }

        /// <summary>
        /// Highest ground (m) of the exact chunk solids over the closed plan polygon <paramref name="poly"/>. The solids have no overhangs, so the ground at a plan
        /// point is the highest point of the solid above it, and the solids are piecewise linear: the maximum over the polygon lies at a solid vertex inside the
        /// polygon (or on its boundary), at a crossing of a solid edge with a polygon edge, or at a polygon corner. All three are evaluated; double arithmetic
        /// (errors of 1e-12 m) is far inside <see cref="ReachToleranceM"/>. Chunks not built yet are built from the grid. NegativeInfinity if the polygon misses the terrain.
        /// </summary>
        public static double FootprintMaxZ(DgmTileStore store, IReadOnlyList<Vector2d> poly) => FootprintMaxZ(store, poly, null);

        /// <summary> <see cref="FootprintMaxZ(DgmTileStore, IReadOnlyList{Vector2d})"/> with a grid world to reuse across calls while the store has no exact world yet (planning before the first cut) </summary>
        public static double FootprintMaxZ(DgmTileStore store, IReadOnlyList<Vector2d> poly, ExactDigWorld gridWorld)
        {
            if (store == null || poly == null || poly.Count < 3) return double.NegativeInfinity;
            // before the first exact cut the solids are the grid, so a world of the store's own grid gives the same chunks
            ExactDigWorld w = store.ExactWorld ?? gridWorld ?? new ExactDigWorld(store);
            int C = ExactDigWorld.ChunkCells;
            double xmin = double.MaxValue, ymin = double.MaxValue, xmax = double.MinValue, ymax = double.MinValue;
            foreach (var p in poly) { xmin = Math.Min(xmin, p.x); xmax = Math.Max(xmax, p.x); ymin = Math.Min(ymin, p.y); ymax = Math.Max(ymax, p.y); }
            int maxSampleX = store.TilesX * DgmTileStore.TileSize - 1, maxSampleY = store.TilesY * DgmTileStore.TileSize - 1;
            int cxMax = (maxSampleX - 1) / C, cyMax = (maxSampleY - 1) / C;
            int cx0 = Math.Max(0, (int)Math.Floor((xmin - 0.5) / C)), cx1 = Math.Min(cxMax, (int)Math.Floor((xmax - 0.5) / C));
            int cy0 = Math.Max(0, (int)Math.Floor((ymin - 0.5) / C)), cy1 = Math.Min(cyMax, (int)Math.Floor((ymax - 0.5) / C));
            double best = double.NegativeInfinity;
            int n = poly.Count;
            var nearEdges = new List<int>();
            for (int cy = cy0; cy <= cy1; ++cy)
                for (int cx = cx0; cx <= cx1; ++cx) {
                    DMesh3 m = w.ChunkMesh(cx, cy);
                    AxisAlignedBox3d b = m.CachedBounds;
                    // polygon edges whose box meets the chunk's plan box: the only ones that can cross a chunk edge or put a corner on the chunk
                    nearEdges.Clear();
                    for (int i = 0; i < n; ++i) {
                        Vector2d a = poly[i], c = poly[(i + 1) % n];
                        if (Math.Max(a.x, c.x) < b.Min.x || Math.Min(a.x, c.x) > b.Max.x || Math.Max(a.y, c.y) < b.Min.y || Math.Min(a.y, c.y) > b.Max.y) continue;
                        nearEdges.Add(i);
                    }
                    if (nearEdges.Count == 0) {
                        // the chunk lies wholly inside or wholly outside the polygon
                        if (!Inside(poly, new Vector2d(b.Center.x, b.Center.y))) continue;
                        best = Math.Max(best, b.Max.z);
                        continue;
                    }
                    // (a) vertices inside or on the boundary
                    foreach (int v in m.VertexIndices()) {
                        Vector3d q = m.GetVertex(v);
                        if (q.z <= best) continue;
                        var q2 = new Vector2d(q.x, q.y);
                        if (Inside(poly, q2) || OnBoundary(poly, nearEdges, q2)) best = q.z;
                    }
                    // (b) crossings of solid edges with polygon edges
                    foreach (int e in m.EdgeIndices()) {
                        Index2i ev = m.GetEdgeV(e);
                        Vector3d p0 = m.GetVertex(ev.a), p1 = m.GetVertex(ev.b);
                        if (Math.Max(p0.z, p1.z) <= best) continue;
                        double dx = p1.x - p0.x, dy = p1.y - p0.y;
                        if (dx * dx + dy * dy < 1e-24) continue;   // vertical edge: its ends are vertices
                        foreach (int i in nearEdges) {
                            Vector2d a = poly[i], c = poly[(i + 1) % n];
                            double ex = c.x - a.x, ey = c.y - a.y;
                            double den = dx * ey - dy * ex;
                            if (den == 0) continue;   // parallel: the overlap ends at vertices or polygon corners, covered by (a) and (c)
                            double t = ((a.x - p0.x) * ey - (a.y - p0.y) * ex) / den;
                            double s = ((a.x - p0.x) * dy - (a.y - p0.y) * dx) / den;
                            if (t < 0 || t > 1 || s < 0 || s > 1) continue;
                            best = Math.Max(best, p0.z + t * (p1.z - p0.z));
                        }
                    }
                    // (c) polygon corners on this chunk: highest triangle above the corner
                    foreach (int i in nearEdges) {
                        Vector2d a = poly[i];
                        if (a.x < b.Min.x || a.x > b.Max.x || a.y < b.Min.y || a.y > b.Max.y) continue;
                        foreach (int t in m.TriangleIndices()) {
                            Index3i tri = m.GetTriangle(t);
                            Vector3d A = m.GetVertex(tri.a), B = m.GetVertex(tri.b), Cc = m.GetVertex(tri.c);
                            double d = (B.x - A.x) * (Cc.y - A.y) - (B.y - A.y) * (Cc.x - A.x);
                            if (Math.Abs(d) < 1e-18) continue;   // vertical face
                            double l1 = ((a.x - A.x) * (Cc.y - A.y) - (a.y - A.y) * (Cc.x - A.x)) / d;
                            double l2 = ((B.x - A.x) * (a.y - A.y) - (B.y - A.y) * (a.x - A.x)) / d;
                            if (l1 < -1e-12 || l2 < -1e-12 || l1 + l2 > 1 + 1e-12) continue;
                            best = Math.Max(best, A.z + l1 * (B.z - A.z) + l2 * (Cc.z - A.z));
                        }
                    }
                }
            return best;
        }

        static bool Inside(IReadOnlyList<Vector2d> poly, Vector2d p)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                Vector2d a = poly[i], c = poly[j];
                if ((a.y > p.y) != (c.y > p.y) && p.x < (c.x - a.x) * (p.y - a.y) / (c.y - a.y) + a.x) inside = !inside;
            }
            return inside;
        }

        static bool OnBoundary(IReadOnlyList<Vector2d> poly, List<int> edges, Vector2d p)
        {
            int n = poly.Count;
            foreach (int i in edges) {
                Vector2d a = poly[i], c = poly[(i + 1) % n];
                Vector2d ab = c - a;
                double len2 = ab.LengthSquared;
                if (len2 <= 0) continue;
                double t = Math.Clamp((p - a).Dot(ab) / len2, 0.0, 1.0);
                if ((a + t * ab - p).LengthSquared < 1e-18) return true;
            }
            return false;
        }

        /// <summary> slice floors from the reach top down to the bench floor, each slice at most <paramref name="maxSliceM"/> high (top-down order; the last is <paramref name="benchFloorZ"/>) </summary>
        public static double[] SliceFloors(double reachTopZ, double benchFloorZ, double maxSliceM)
        {
            if (!(reachTopZ > benchFloorZ) || !(maxSliceM > 0)) return new[] { benchFloorZ };
            int k = Math.Max(1, (int)Math.Ceiling((reachTopZ - benchFloorZ) / maxSliceM - 1e-9));
            var f = new double[k];
            for (int i = 1; i < k; ++i) f[i - 1] = reachTopZ - (reachTopZ - benchFloorZ) * i / k;
            f[k - 1] = benchFloorZ;
            return f;
        }

        /// <summary>
        /// Every strip after the first of a slice starts this far (rad) before its edge, inside the ground the previous strip removed: a cutter whose radial face
        /// lies exactly on the previous cut's face gives coplanar faces that the rounding repair cannot always separate (seen: a fall-back with 6 crossing pairs).
        /// The overlap removes nothing (that ground is gone), so the strips still tile the slice. Same value as the planner's strip overlap.
        /// </summary>
        public const double StripOverlapRad = 0.003;

        /// <summary> <paramref name="count"/> strips tiling the slew interval [<paramref name="a0"/>, <paramref name="a1"/>]: strip i is [e[i], e[i+1]], neighbours share the same double </summary>
        public static double[] StripEdges(double a0, double a1, int count)
        {
            count = Math.Max(1, count);
            var e = new double[count + 1];
            for (int i = 0; i <= count; ++i) e[i] = i == count ? a1 : a0 + (a1 - a0) * i / count;
            return e;
        }

        /// <summary>
        /// H1 of docs/internal/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md section 8.3: moves a bench seed uphill along the terrain gradient in <paramref name="stepM"/> steps
        /// (at most <paramref name="maxSteps"/>) until the face a stand there would cut fits the reach: the column-cutter footprint of a sweep of
        /// <paramref name="sweepRad"/> facing uphill, floor at the ground and reach top at ground + <paramref name="highWindow"/>, holds no ground above the
        /// reach top + <see cref="ReachToleranceM"/>. Returns the first such point and the number of steps, or the seed and -1 if none passes.
        /// The seed is a point of the bench line; the stand is <paramref name="standOffM"/> downhill of it (<see cref="MiningPlan.StandOff"/>: the plan puts
        /// each pivot that far in front of the line), so the footprint, its floor and its reach top are those of that stand. 0 judges a stand on the line itself.
        /// </summary>
        public static (System.Numerics.Vector2 pos, int steps) RaiseToReachableBench(DgmTileStore store, System.Numerics.Vector2 seed, double highWindow, double sweepRad,
            double rIn, double rOut, double tanBatter, double stepM = 10.0, int maxSteps = 40, ExactDigWorld gridWorld = null, double standOffM = 0.0)
        {
            if (store == null) return (seed, -1);
            gridWorld ??= store.ExactWorld == null ? new ExactDigWorld(store) : null;
            var p = seed;
            float w = (float)store.WidthMetres, h = (float)store.HeightMetres;
            for (int k = 0; k <= maxSteps; ++k) {
                double gx = (store.SampleHeight(p.X + 25f, p.Y) - store.SampleHeight(p.X - 25f, p.Y)) / 50.0;
                double gy = (store.SampleHeight(p.X, p.Y + 25f) - store.SampleHeight(p.X, p.Y - 25f)) / 50.0;
                double gl = Math.Sqrt(gx * gx + gy * gy);
                double axis = gl > 1e-6 ? Math.Atan2(gy, gx) : 0.0;
                // the stand the plan builds for a line through p: standOffM in front of the face, i.e. downhill (MiningPlan.Build: pivot = face - normal * StandOff)
                double sx = Math.Clamp(p.X - Math.Cos(axis) * standOffM, 1.0, w - 1.0), sy = Math.Clamp(p.Y - Math.Sin(axis) * standOffM, 1.0, h - 1.0);
                double z = store.SampleHeight(sx, sy);
                double reachTop = z + highWindow;
                var poly = CutterFootprint(sx, sy, axis, 0.5 * sweepRad, 0.5 * sweepRad, rIn, rOut, z, ColumnWindow(z, reachTop), tanBatter, store.ZMin);
                if (poly != null && FootprintMaxZ(store, poly, gridWorld) <= reachTop + ReachToleranceM) return (p, k);
                if (gl <= 1e-6) break;   // flat and still too high around: nowhere uphill to go
                var next = p + new System.Numerics.Vector2((float)(gx / gl * stepM), (float)(gy / gl * stepM));
                next = new System.Numerics.Vector2(Math.Clamp(next.X, 150f, w - 150f), Math.Clamp(next.Y, 150f, h - 150f));
                if (System.Numerics.Vector2.DistanceSquared(next, p) < 1e-4f) break;   // clamped at the window edge
                p = next;
            }
            return (seed, -1);
        }

        /// <summary> result of the plan-time reach check of a block </summary>
        public sealed class BlockCheck
        {
            public bool Accepted;
            /// <summary> highest ground over each slice's column-cutter footprint, top-down </summary>
            public double[] SliceMaxZ;
            /// <summary> floors of the slices, top-down </summary>
            public double[] SliceFloors;
            /// <summary> index of the first slice whose footprint holds ground above reach top + tolerance, -1 if none </summary>
            public int FirstUnreachableSlice = -1;
        }

        /// <summary>
        /// Plan-time reach check of one block (stand at <paramref name="px"/>, <paramref name="py"/>, slew interval [axis - lo, axis + hi]): every slice's
        /// column-cutter footprint must hold no ground above <paramref name="reachTopZ"/> + <see cref="ReachToleranceM"/>. The ground is the current one,
        /// before the block is cut; cutting the upper slices only lowers it, so the check is conservative for the lower slices.
        /// </summary>
        public static BlockCheck CheckBlock(DgmTileStore store, double px, double py, double axis, double lo, double hi, double rIn, double rOut,
            double reachTopZ, double benchFloorZ, double maxSliceM, double tanBatter)
        {
            var floors = SliceFloors(reachTopZ, benchFloorZ, maxSliceM);
            var r = new BlockCheck { SliceFloors = floors, SliceMaxZ = new double[floors.Length], Accepted = true };
            for (int i = 0; i < floors.Length; ++i) {
                var poly = CutterFootprint(px, py, axis, lo, hi, rIn, rOut, floors[i], ColumnWindow(floors[i], reachTopZ), tanBatter, store.ZMin);
                double z = poly == null ? double.NegativeInfinity : FootprintMaxZ(store, poly);
                r.SliceMaxZ[i] = z;
                if (z > reachTopZ + ReachToleranceM && r.FirstUnreachableSlice < 0) { r.FirstUnreachableSlice = i; r.Accepted = false; }
            }
            return r;
        }
    }
}
