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
        /// solid and, at its deepest, 0.5 % of the diagonal or more from the result. From LostPieceMarkLength on, ResultLosses has OuterSurface or OpenSurface, also where LostSurfaceShare is small. 0 for none, NaN if not measured
        /// </summary>
        public double LostPieceLength { get; private set; } = double.NaN;
        /// <summary>
        /// MarkLostSurface: as LostPieceLength, for surface that lies inside the result's solid, eg the wall of a bore that a lid closed. From LostPieceMarkLength on, ResultLosses has NarrowSpace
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
            if (MeshRobustRepairLostPieces.Longest(given, Mesh, CancelF, out gone, out filled)) {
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
    /// away, a piece where that is Deep or more somewhere, and seen where a ray from it leaves the input without a hit. Lost samples closer than about Joined belong to one piece. All lengths are shares of the diagonal of the input's bounds
    /// </summary>
    internal static class MeshRobustRepairLostPieces
    {
        internal const double Spacing = 0.005, Joined = 0.01, Far = 0.002, Deep = 0.005;
        // (samples of one triangle, along an edge: enough for one that spans the bounds)
        const int MaxSubdivisions = 200;
        const double Step = 1e-5;

        internal struct Piece
        {
            public double Length;
            /// <summary> it bounded a solid of the input (more than half of its samples) </summary>
            public bool OfSolid;
        }

        /// <summary> false if cancelled </summary>
        internal static bool Longest(DMesh3 given, DMesh3 result, Func<bool> cancelF, out Piece gone, out Piece filled, bool parallel = true)
        {
            gone = filled = new Piece();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (!(diagonal > 0 && diagonal < double.PositiveInfinity) || result.TriangleCount == 0)
                return cancelF() == false;
            var points = new List<Vector3d>();
            var normals = new List<Vector3d>();
            var areas = new List<double>();
            sample(given, new MeshRobustRepairLostArea.Unchanged(given, result).Of(given), diagonal, points, normals, areas);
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
            Action<int> ask = (i) => {
                if ((i & 255) == 0 && cancelF())
                    return;
                double d2;
                if (made.FindNearestTriangle(points[i], out d2, Far * diagonal) != DMesh3.InvalidID || seen(tree, points[i], normals[i], rays, diagonal) == false)
                    return;
                Vector3d step = Step * diagonal * normals[i];
                bool behind = Math.Abs(tree.FastWindingNumber(points[i] - step)) > MeshRobustRepairLostArea.SolidWinding, before = Math.Abs(tree.FastWindingNumber(points[i] + step)) > MeshRobustRepairLostArea.SolidWinding;
                solid[i] = behind || before;
                deep[i] = made.FindNearestTriangle(points[i], out d2, Deep * diagonal) == DMesh3.InvalidID;
                lost[i] = Math.Abs(made.FastWindingNumber(points[i])) > MeshRobustRepairLostArea.SolidWinding ? (sbyte)2 : (sbyte)1;
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(points.Count), ask);
            else
                for (int i = 0; i < points.Count; ++i)
                    ask(i);
            if (cancelF())
                return false;
            gone = longest(points, areas, lost, 1, solid, deep, diagonal);
            filled = longest(points, areas, lost, 2, solid, deep, diagonal);
            return true;
        }

        // (a triangle that the result has too is not lost)
        static void sample(DMesh3 given, bool[] unchanged, double diagonal, List<Vector3d> points, List<Vector3d> normals, List<double> areas)
        {
            foreach (int t in given.TriangleIndices()) {
                double area = given.GetTriArea(t);
                if (!(area > 0) || unchanged[t])
                    continue;
                int k = (int)Math.Min(MaxSubdivisions, Math.Ceiling(Math.Sqrt(area) / (Spacing * diagonal)));
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                given.GetTriVertices(t, ref a, ref b, ref c);
                var of = new Vector3d[k * k];
                MeshRobustRepairLostArea.Samples(a, b, c, k, of, 0);
                Vector3d n = given.GetTriNormal(t);
                foreach (Vector3d q in of) {
                    points.Add(q);
                    normals.Add(n);
                    areas.Add(area / of.Length);
                }
            }
        }

        // samples in neighbouring cells of a grid belong together
        static Piece longest(List<Vector3d> points, List<double> areas, sbyte[] lost, int kind, bool[] solid, bool[] deep, double diagonal)
        {
            double cell = 0.5 * Joined * diagonal;
            var grid = new Dictionary<Vector3i, List<int>>();
            var order = new List<Vector3i>();
            for (int i = 0; i < lost.Length; ++i) {
                if (lost[i] != kind)
                    continue;
                Vector3d p = points[i] / cell;
                var at = new Vector3i((int)Math.Floor(p.x), (int)Math.Floor(p.y), (int)Math.Floor(p.z));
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
