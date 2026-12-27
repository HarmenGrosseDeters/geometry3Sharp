using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MarkLostSurface: a single piece of the input's surface that is gone or filled, however small its share of the whole area is (#4098)
    public partial class MeshRobustRepair
    {
        /// <summary> MarkLostSurface: a connected piece of the input's surface that is lost or filled is marked from this length on, relative to the diagonal of the input (LostPieceLength, FilledPieceLength) </summary>
        public const double LostPieceMarkLength = 0.05;
        /// <summary>
        /// MarkLostSurface: the length of the longest connected piece of the input's surface that is gone, eg the flap of a pocket: the diagonal of its bounds, as a share of that of the input. It can be seen from outside in the input, lies outside the result's
        /// solid and, at its deepest, 0.75 % of the diagonal or more from the result. From LostPieceMarkLength on, ResultLosses has OuterSurface or OpenSurface, also where LostSurfaceShare is small. 0 for none, NaN if not measured
        /// </summary>
        public double LostPieceLength { get; private set; } = double.NaN;
        /// <summary>
        /// MarkLostSurface: as LostPieceLength, for surface of a solid that lies inside the result's solid, eg the wall of a bore that a lid closed. From LostPieceMarkLength on, ResultLosses has NarrowSpace.
        /// 0 for the grid step and the alpha wrap: their surface runs beside that of the input everywhere, and a sheet that they made thick covers a strip of what it touches
        /// </summary>
        public double FilledPieceLength { get; private set; } = double.NaN;

        // ResultLosses without what mark_lost_pieces adds
        Losses lossesOfAll;
        // (probe only)
        public Losses MarksBefore { get { return lossesOfAll; } }

        // in the working frame (a share does not depend on it). After everything that asks ResultLosses for a decision: it only describes the result. A cancel ends the mark only
        void mark_lost_pieces(DMesh3 given)
        {
            phase_timer.Restart();
            MeshRobustRepairLostPieces.Piece gone, filled;
            bool moved = ResultPath == ResultPaths.Solidify || ResultPath == ResultPaths.AlphaWrap;
            // (a grid can move the surface by a cell)
            if (MeshRobustRepairLostPieces.Longest(given, Mesh, CancelF, out gone, out filled, grid_cell(), moved == false)) {
                LostPieceLength = gone.Length;
                FilledPieceLength = filled.Length;
                if (gone.Length >= LostPieceMarkLength && (ResultLosses & (Losses.OuterSurface | Losses.OpenSurface)) == 0)
                    ResultLosses |= gone.OfSolid ? Losses.OuterSurface : Losses.OpenSurface;
                if (filled.Length >= LostPieceMarkLength)
                    ResultLosses |= Losses.NarrowSpace;
            }
            end_phase("lost_pieces");
        }
    }

    /// <summary>
    /// The connected pieces of an input's surface that one can see from outside and that a repair result lacks (MeshRobustRepair.LostPieceLength). The input is sampled about every Spacing; a sample is lost where the result is Far or more
    /// away, a piece where that is Deep (and atLeast) or more somewhere, and seen where a ray from it leaves the input without a hit. Lost samples closer than about twice that belong to one piece. All lengths are shares of the diagonal of the input's bounds
    /// </summary>
    internal static class MeshRobustRepairLostPieces
    {
        internal const double Spacing = 0.005, Far = 0.002, Deep = 0.0075;
        // (more only for very many large triangles over each other: all of them are then sampled coarser)
        internal const double MaxSamples = 2e6;
        const double Step = 1e-5;

        internal struct Piece
        {
            public double Length;
            /// <summary> it bounded a solid of the input (more than half of its samples) </summary>
            public bool OfSolid;
        }

        /// <summary> false if cancelled </summary>
        internal static bool Longest(DMesh3 given, DMesh3 result, Func<bool> cancelF, out Piece gone, out Piece filled, double atLeast = 0, bool askFilled = true, bool parallel = true)
        {
            gone = filled = new Piece();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (!(diagonal > 0 && diagonal < double.PositiveInfinity) || result.TriangleCount == 0)
                return cancelF() == false;
            var points = new List<Vector3d>();
            var normals = new List<Vector3d>();
            var areas = new List<double>();
            double spacing = sample(given, new MeshRobustRepairLostArea.Unchanged(given, result).Of(given), diagonal, points, normals, areas);
            if (points.Count == 0)
                return cancelF() == false;
            var made = new DMeshAABBTree3(result, true);
            var tree = new DMeshAABBTree3(given, true);
            // (their caches, before the parallel queries)
            made.FastWindingNumber(points[0]);
            tree.FastWindingNumber(points[0]);
            Vector3d[] rays = MeshRobustRepairWrapVolume.directions();
            var lost = new sbyte[points.Count];     // 1 gone, 2 filled
            var solid = new bool[points.Count];
            var deep = new bool[points.Count];
            Func<int, Action<int>, bool> all = (n, f) => {
                Action<int> one = (i) => {
                    if ((i & 255) != 0 || cancelF() == false)
                        f(i);
                };
                if (parallel)
                    gParallel.ForEach(Interval1i.Range(n), one);
                else
                    for (int i = 0; i < n; ++i)
                        one(i);
                return cancelF() == false;
            };
            if (all(points.Count, i => { lost[i] = (sbyte)(made.FindNearestTriangle(points[i], out _, Far * diagonal) == DMesh3.InvalidID ? 1 : 0); }) == false)
                return false;
            // (rays are most of the cost, and many samples lie inside other bodies: a few of each cell are asked for all of it)
            List<List<int>> cells = cells_of(points, lost, 2 * spacing);
            bool done = all(cells.Count, k => {
                List<int> cell = cells[k];
                bool visible = false;
                for (int a = 0; a < Asked && a < cell.Count && visible == false; ++a) {
                    int i = cell[cell.Count <= Asked ? a : a * (cell.Count - 1) / (Asked - 1)];
                    visible = seen(tree, points[i], normals[i], rays, diagonal);
                }
                foreach (int i in cell) {
                    lost[i] = 0;
                    if (visible == false)
                        continue;
                    Vector3d step = Step * diagonal * normals[i];
                    solid[i] = Math.Abs(tree.FastWindingNumber(points[i] - step)) > MeshRobustRepairLostArea.SolidWinding || Math.Abs(tree.FastWindingNumber(points[i] + step)) > MeshRobustRepairLostArea.SolidWinding;
                    deep[i] = made.FindNearestTriangle(points[i], out _, Math.Max(Deep * diagonal, atLeast)) == DMesh3.InvalidID;
                    if (Math.Abs(made.FastWindingNumber(points[i])) <= MeshRobustRepairLostArea.SolidWinding)
                        lost[i] = 1;
                    // (a sheet that bounds no solid lies in the middle of a plate that was made of it: ThickenedSurfaceShare)
                    // (each of its samples is asked: a cell at the foot of a fin has samples outside, and others inside the solid that no one saw)
                    else if (solid[i] && askFilled && seen(tree, points[i], normals[i], rays, diagonal))
                        lost[i] = 2;
                }
            });
            if (done == false)
                return false;
            gone = longest(points, areas, lost, 1, solid, deep, spacing, diagonal);
            filled = longest(points, areas, lost, 2, solid, deep, spacing, diagonal);
            return true;
        }
        const int Asked = 3;

        static Vector3i cell_at(Vector3d p, double cell) { return new Vector3i((int)Math.Floor(p.x / cell), (int)Math.Floor(p.y / cell), (int)Math.Floor(p.z / cell)); }

        static List<List<int>> cells_of(List<Vector3d> points, sbyte[] lost, double cell)
        {
            var grid = new Dictionary<Vector3i, List<int>>();
            var cells = new List<List<int>>();
            for (int i = 0; i < lost.Length; ++i) {
                if (lost[i] == 0)
                    continue;
                Vector3i at = cell_at(points[i], cell);
                List<int> list;
                if (grid.TryGetValue(at, out list) == false) {
                    grid[at] = list = new List<int>();
                    cells.Add(list);
                }
                list.Add(i);
            }
            return cells;
        }

        // Halves each triangle at its longest edge until that is at most spacing long, and takes the centres: a long thin triangle has a row of samples without gaps. A triangle that the result has too is not lost
        static double sample(DMesh3 given, bool[] unchanged, double diagonal, List<Vector3d> points, List<Vector3d> normals, List<double> areas)
        {
            double spacing = Spacing * diagonal, area2 = 0, length2 = 0;
            foreach (int t in given.TriangleIndices()) {
                if (unchanged[t])
                    continue;
                Vector3d a = Vector3d.Zero, b = a, c = a;
                given.GetTriVertices(t, ref a, ref b, ref c);
                area2 += 2 * given.GetTriArea(t);
                length2 += 2 * Math.Sqrt(Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a))));
            }
            while ((area2 / spacing + length2) / spacing > MaxSamples)
                spacing *= 1.5;
            var parts = new Stack<Triangle3d>();
            foreach (int t in given.TriangleIndices()) {
                double area = given.GetTriArea(t);
                if (!(area > 0) || unchanged[t])
                    continue;
                Vector3d n = given.GetTriNormal(t);
                var tri = new Triangle3d();
                given.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                int first = points.Count;
                parts.Push(tri);
                while (parts.Count > 0) {
                    Triangle3d p = parts.Pop();
                    double a = p.V0.DistanceSquared(p.V1), b = p.V1.DistanceSquared(p.V2), c = p.V2.DistanceSquared(p.V0);
                    // (the longest edge first)
                    if (b > a && b >= c)
                        p = new Triangle3d(p.V1, p.V2, p.V0);
                    else if (c > a && c > b)
                        p = new Triangle3d(p.V2, p.V0, p.V1);
                    if (Math.Max(a, Math.Max(b, c)) <= spacing * spacing) {
                        points.Add((p.V0 + p.V1 + p.V2) / 3);
                        normals.Add(n);
                        continue;
                    }
                    Vector3d half = 0.5 * (p.V0 + p.V1);
                    parts.Push(new Triangle3d(p.V0, half, p.V2));
                    parts.Push(new Triangle3d(half, p.V1, p.V2));
                }
                for (int i = first; i < points.Count; ++i)
                    areas.Add(area / (points.Count - first));
            }
            return spacing;
        }

        // samples in neighbouring cells of a grid belong together
        static Piece longest(List<Vector3d> points, List<double> areas, sbyte[] lost, int kind, bool[] solid, bool[] deep, double spacing, double diagonal)
        {
            double cell = spacing;
            var grid = new Dictionary<Vector3i, List<int>>();
            var order = new List<Vector3i>();
            for (int i = 0; i < lost.Length; ++i) {
                if (lost[i] != kind)
                    continue;
                Vector3i at = cell_at(points[i], cell);
                List<int> list;
                if (grid.TryGetValue(at, out list) == false) {
                    grid[at] = list = new List<int>();
                    order.Add(at);
                }
                list.Add(i);
            }
            var best = new Piece();
            var done = new HashSet<Vector3i>();
            var next = new Queue<Vector3i>();
            foreach (Vector3i first in order) {
                if (done.Add(first) == false)
                    continue;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                double all = 0, ofSolid = 0;
                bool isDeep = false;
                next.Enqueue(first);
                while (next.Count > 0) {
                    Vector3i u = next.Dequeue();
                    foreach (int i in grid[u]) {
                        box.Contain(points[i]);
                        all += areas[i];
                        isDeep |= deep[i];
                        ofSolid += solid[i] ? areas[i] : 0;
                    }
                    for (int x = -1; x <= 1; ++x)
                        for (int y = -1; y <= 1; ++y)
                            for (int z = -1; z <= 1; ++z) {
                                var v = new Vector3i(u.x + x, u.y + y, u.z + z);
                                if (grid.ContainsKey(v) && done.Add(v))
                                    next.Enqueue(v);
                            }
                }
                double length = box.DiagonalLength / diagonal;
                if (isDeep && length > best.Length)
                    best = new Piece() { Length = length, OfSolid = ofSolid > 0.5 * all };
            }
            return best;
        }

        static bool seen(DMeshAABBTree3 tree, Vector3d p, Vector3d n, Vector3d[] rays, double diagonal)
        {
            for (int side = -1; side <= 1; side += 2) {
                Vector3d from = p + side * Step * diagonal * n;
                foreach (Vector3d r in rays)
                    if (side * r.Dot(n) > 0.05 && tree.FindNearestHitTriangle(new Ray3d(from, r)) == DMesh3.InvalidID)
                        return true;
            }
            return false;
        }
    }
}
