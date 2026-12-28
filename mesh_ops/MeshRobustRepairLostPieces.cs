using System;
using System.Collections.Generic;
using System.Linq;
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

        // (for a boolean: its own check of the result finds what matters to it, and the search took up to 10 s for a file of 5,000 triangles)
        internal bool NoLostPieces;
        // ResultLosses without what mark_lost_pieces adds
        Losses lossesOfAll;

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
                // (a lost sheet says nothing about a lost piece of a solid; a sheet beside a solid that lost surface adds nothing)
                if (gone.Length >= LostPieceMarkLength && (gone.OfSolid || (ResultLosses & Losses.OuterSurface) == 0))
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
            Func<int, bool> outside = (i) => Math.Abs(made.FastWindingNumber(points[i])) <= MeshRobustRepairLostArea.SolidWinding;
            Func<int, sbyte> kind = (i) => {
                if (outside(i))
                    return 1;
                // (a sheet that bounds no solid lies in the middle of a plate that was made of it: ThickenedSurfaceShare. Where two bodies overlap, both sides were solid before: nothing was filled)
                return (sbyte)(askFilled && solid_beside(tree, points[i], normals[i], diagonal) == 1 ? 2 : 0);
            };
            // (winding numbers and rays are most of the cost, and nearly all of these samples lie inside other bodies: a first look at a few samples of each larger cell leaves out what has nothing to name around it)
            List<List<int>> cells = cells_of(points, lost, 4 * spacing);
            var found = new bool[cells.Count];
            if (all(cells.Count, k => {
                for (int a = 0; a < Asked && a < cells[k].Count && found[k] == false; ++a)
                    found[k] = kind(one_of(cells[k], a)) != 0;
                // (a piece close above many hidden surfaces has only a few samples of the cell)
                if (found[k] == false && cells[k].Count > Asked)
                    foreach (int i in one_per_place(points, cells[k], spacing))
                        if (outside(i)) {
                            found[k] = true;
                            break;
                        }
            }) == false)
                return false;
            var near = new HashSet<Vector3i>();
            for (int k = 0; k < cells.Count; ++k)
                if (found[k]) {
                    Vector3i u = cell_at(points[cells[k][0]], 4 * spacing);
                    for (int x = -1; x <= 1; ++x)
                        for (int y = -1; y <= 1; ++y)
                            for (int z = -1; z <= 1; ++z)
                                near.Add(new Vector3i(u.x + x, u.y + y, u.z + z));
                }
            foreach (List<int> cell in cells)
                if (near.Contains(cell_at(points[cell[0]], 4 * spacing)) == false)
                    foreach (int i in cell)
                        lost[i] = 0;
            // (a few samples of each cell stand for all of it: a file can have hundreds of surfaces over each other)
            cells = cells_of(points, lost, 2 * spacing);
            bool done = all(cells.Count, k => {
                List<int> cell = cells[k];
                bool any = false, visible = false;
                for (int a = 0; a < Asked && a < cell.Count && visible == false; ++a) {
                    int i = one_of(cell, a);
                    any = any || kind(i) != 0;
                    visible = any && seen(tree, points[i], normals[i], rays, diagonal);
                }
                int every = 1 + (cell.Count - 1) / AskedOfCell;
                // (beside many hidden surfaces those samples can all be of them, or of the side of the piece that faces them: a few of what is gone)
                if (visible == false) {
                    List<int> lostOnes = cell.Where((i, a) => a % every == 0 && outside(i)).ToList();
                    for (int a = 0; a < Asked && a < lostOnes.Count && visible == false; ++a)
                        visible = seen(tree, points[one_of(lostOnes, a)], normals[one_of(lostOnes, a)], rays, diagonal);
                }
                for (int a = 0; a < cell.Count; ++a) {
                    int i = cell[a];
                    lost[i] = visible && a % every == 0 ? kind(i) : (sbyte)0;
                    // (each sample of a filled piece is asked: a cell at the foot of a fin has samples outside, and others inside the solid that no one saw)
                    if (lost[i] == 2 && seen(tree, points[i], normals[i], rays, diagonal) == false)
                        lost[i] = 0;
                    deep[i] = lost[i] != 0 && made.FindNearestTriangle(points[i], out _, Math.Max(Deep * diagonal, atLeast)) == DMesh3.InvalidID;
                }
            });
            if (done == false)
                return false;
            List<int> piece;
            gone = longest(points, lost, 1, deep, spacing, diagonal, out piece);
            filled = longest(points, lost, 2, deep, spacing, diagonal, out _);
            // (the winding numbers beside the surface of a file with many parts over each other are the slowest question: only for some samples of the piece that is named)
            double allArea = 0, ofSolid = 0;
            for (int a = 0; a < Math.Min(AskedForSolid, piece.Count); ++a) {
                int i = piece[(int)((long)a * piece.Count / Math.Min(AskedForSolid, piece.Count))];
                allArea += areas[i];
                ofSolid += solid_beside(tree, points[i], normals[i], diagonal) > 0 ? areas[i] : 0;
            }
            gone.OfSolid = ofSolid > 0.5 * allArea;
            filled.OfSolid = filled.Length > 0;
            return cancelF() == false;
        }
        // the first Asked of a cell, spread over it
        static int one_of(List<int> cell, int a) { return cell[cell.Count <= Asked ? a : a * (cell.Count - 1) / (Asked - 1)]; }
        const int Asked = 5, AskedOfCell = 256, AskedForSolid = 1000;
        // The first sample of a cell in each smaller cell of the given width. Where a piece is Deep away from the result it seldom shares one of Spacing with surface inside the result (they are farther apart than such a cell is wide)
        static List<int> one_per_place(List<Vector3d> points, List<int> cell, double width)
        {
            var places = new HashSet<Vector3i>();
            var first = new List<int>();
            foreach (int i in cell)
                if (places.Add(cell_at(points[i], width)))
                    first.Add(i);
            return first;
        }

        // on how many sides of the surface there the input is solid
        static int solid_beside(DMeshAABBTree3 tree, Vector3d p, Vector3d n, double diagonal)
        {
            Vector3d step = Step * diagonal * n;
            return (Math.Abs(tree.FastWindingNumber(p - step)) > MeshRobustRepairLostArea.SolidWinding ? 1 : 0) + (Math.Abs(tree.FastWindingNumber(p + step)) > MeshRobustRepairLostArea.SolidWinding ? 1 : 0);
        }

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

        // Cuts each triangle across its longest edge into strips at most Pitch * spacing wide, and each strip into pieces at most that long, and takes their centres: a long thin triangle has a row of samples without gaps, and the
        // count stays near the one that MaxSamples is compared with (at most about four times it, as with halved triangles that are no needles). (Halving at the longest edge takes 3^k samples for a needle that is 2^k spacings long: 8 million for a file of 6,236 triangles.) A triangle that the result has too is not lost
        const double Pitch = 0.35;
        internal static double sample(DMesh3 given, bool[] unchanged, double diagonal, List<Vector3d> points, List<Vector3d> normals, List<double> areas)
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
            double pitch = Pitch * spacing;
            foreach (int t in given.TriangleIndices()) {
                if (!(given.GetTriArea(t) > 0) || unchanged[t])
                    continue;
                Vector3d n = given.GetTriNormal(t);
                Vector3d a = Vector3d.Zero, b = a, c = a;
                given.GetTriVertices(t, ref a, ref b, ref c);
                double ab = a.DistanceSquared(b), bc = b.DistanceSquared(c), ca = c.DistanceSquared(a);
                // (the longest edge first)
                if (bc > ab && bc >= ca) {
                    Vector3d first = a;
                    a = b;
                    b = c;
                    c = first;
                } else if (ca > ab && ca > bc) {
                    Vector3d last = b;
                    b = a;
                    a = c;
                    c = last;
                }
                double length = a.Distance(b);
                Vector3d along = b - a;
                // (where the corner across lies beside that edge, as a share of it)
                double foot = Math.Min(1, Math.Max(0, (c - a).Dot(along) / along.LengthSquared));
                int strips = Math.Max(1, (int)Math.Ceiling(length / pitch));
                for (int i = 0; i < strips; ++i) {
                    double u = (i + 0.5) / strips;
                    // (from the longest edge to one of the two others)
                    Vector3d low = a + u * along;
                    Vector3d high = u < foot ? a + (u / foot) * (c - a) : foot < 1 ? b + ((1 - u) / (1 - foot)) * (c - b) : c;
                    double height = low.Distance(high);
                    int rows = Math.Max(1, (int)Math.Ceiling(height / pitch));
                    for (int j = 0; j < rows; ++j) {
                        points.Add(low + ((j + 0.5) / rows) * (high - low));
                        normals.Add(n);
                        areas.Add(length / strips * (height / rows));
                    }
                }
            }
            return spacing;
        }

        // samples in neighbouring cells of a grid belong together
        static Piece longest(List<Vector3d> points, sbyte[] lost, int kind, bool[] deep, double spacing, double diagonal, out List<int> samples)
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
            samples = new List<int>();
            var done = new HashSet<Vector3i>();
            var next = new Queue<Vector3i>();
            foreach (Vector3i first in order) {
                if (done.Add(first) == false)
                    continue;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                var of = new List<int>();
                bool isDeep = false;
                next.Enqueue(first);
                while (next.Count > 0) {
                    Vector3i u = next.Dequeue();
                    foreach (int i in grid[u]) {
                        box.Contain(points[i]);
                        of.Add(i);
                        isDeep |= deep[i];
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
                if (isDeep && length > best.Length) {
                    best = new Piece() { Length = length };
                    samples = of;
                }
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
