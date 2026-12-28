using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // Losses.DividedSpace, see MeshRobustRepair.ResultLosses
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: how much of the result's volume is wrong at least because the repair divided a space that the input closes on all sides (Losses.DividedSpace): the smaller of the two parts,
        /// relative to the volume of the result. NaN if not measured, eg where the input was closed already
        /// </summary>
        public double DividedSpaceShare { get; private set; } = double.NaN;

        // of the result that stands, in any frame that both meshes share
        void mark_divided_space(DMesh3 given)
        {
            phase_timer.Restart();
            double volume = Math.Abs(MeshMeasurements.VolumeArea(Mesh, Mesh.TriangleIndices(), Mesh.GetVertex).x);
            List<MeshRobustRepairDividedSpace.Cut> cuts = volume > 0 ? MeshRobustRepairDividedSpace.Find(given, Mesh, volume, CancelF) : null;
            if (cuts != null) {
                double sum = 0;
                foreach (MeshRobustRepairDividedSpace.Cut c in cuts)
                    sum += c.Volume;
                DividedSpaceShare = sum / volume;
                if (DividedSpaceShare > LostSurfaceMarkShare)
                    ResultLosses |= Losses.DividedSpace;
            }
            end_phase("divided_space");
        }
    }

    // A file can have walls around a space on all sides and yet not say whether it is solid: a block with a notch that has its own walls, and over it the faces of the whole block. The winding number is
    // near one half there, and a repair by winding numbers puts its surface where it passes one half: right through the space, a shape that the file has under no reading. Such surface is found by three
    // questions: it is away from the surface of the file; every way from it ends at the file; and it closes no opening, ie its rim does not run along free edges of the file (a hole in the wall of a hollow
    // space is closed inside the solid too, and rightly so)
    internal static class MeshRobustRepairDividedSpace
    {
        /// <summary> surface of the result farther than this from the file is new, as a share of the size </summary>
        internal const double AddedDistance = MeshRobustRepair.AddedSurfaceTolerance;
        const int Samples = 1024, LeastSamples = 16;    // (points on all of the new surface, and on each piece of it)
        const int Ways = 256;                           // (one of them may slip through a seam; a window that takes 2 % of the view leaves the space open)
        const int WayStep = 99;                         // (odd, so every way is asked once: ways that follow each other look to different sides, and an opening is met early)
        const int Asked = 64;                           // (triangles for each question whether the caller cancels)
        const double Closed = 0.5;                      // (of the points on a piece, as many are closed off at least)
        const double AtEdge = 0.02;                     // (how near to a free edge the rim has to be, as a share of the size: a grid or a wrap ends some cells beside it)
        const double OpenRim = 0.5;                     // (with more than this share of its rim there it closes an opening)
        const double SeamGap = 2e-4;                    // (a wall that ends this near to another one is joined to it: a lid a hair above its notch. More takes the two sides of a thin wall for one)
        const double LeastVolume = 1e-3;                // (pieces that cannot divide this share of the solid are not asked)

        /// <summary> a piece of new surface that divides a closed space of the file. Volume: the smaller part, so much is wrong whether the space is solid or empty </summary>
        internal struct Cut
        {
            public AxisAlignedBox3d Box;
            public double Volume;
            /// <summary> points spread evenly on the piece </summary>
            public List<Vector3d> Points;
        }

        /// <summary> null if cancelled. solid: the volume of the result </summary>
        internal static List<Cut> Find(DMesh3 given, DMesh3 result, double solid, Func<bool> cancel, bool serial = false)
        {
            var cuts = new List<Cut>();
            if (given.TriangleCount == 0 || result.TriangleCount == 0)
                return cuts;
            double size = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (!(size > 0 && size < double.PositiveInfinity))
                return cuts;
            var file = new DMeshAABBTree3(given, true);
            var ids = new List<int>(result.TriangleIndices());
            var added = new bool[result.MaxTriangleID];
            void each(int n, Action<int> f)
            {
                if (serial)
                    for (int i = 0; i < n; ++i)
                        f(i);
                else
                    gParallel.ForEach(Interval1i.Range(n), f);
            }
            // (the caller is asked once in a while: a triangle takes microseconds, and a small model would be asked more often here than in all of its repair)
            bool stopped = false;
            each(ids.Count, k => {
                if (k % Asked == 0 && !Volatile.Read(ref stopped) && cancel())
                    Volatile.Write(ref stopped, true);
                if (Volatile.Read(ref stopped))
                    return;
                Index3i v = result.GetTriangle(ids[k]);
                Vector3d a = result.GetVertex(v.a), b = result.GetVertex(v.b), c = result.GetVertex(v.c), m = (a + b + c) / 3;
                added[ids[k]] = IsFar(file, m, AddedDistance * size) || IsFar(file, 0.5 * (a + m), AddedDistance * size) || IsFar(file, 0.5 * (b + m), AddedDistance * size)
                    || IsFar(file, 0.5 * (c + m), AddedDistance * size);
            });
            if (stopped || cancel())
                return null;
            var pieces = new MeshConnectedComponents(result) { FilterF = t => added[t] };
            pieces.FindConnectedT();
            var areas = new List<double>();
            double all = 0;
            foreach (MeshConnectedComponents.Component piece in pieces.Components) {
                double area = 0;
                foreach (int t in piece.Indices)
                    area += result.GetTriArea(t);
                areas.Add(area);
                all += area;
            }
            FreeEdges free = null;
            DMeshAABBTree3 solidTree = null;
            for (int i = 0; i < areas.Count; ++i) {
                if (!(areas[i] * size > LeastVolume * solid))
                    continue;
                int[] piece = pieces.Components[i].Indices;
                free = free ?? new FreeEdges(given, file, size);
                if (free.Holds(result, piece))
                    continue;
                solidTree = solidTree ?? new DMeshAABBTree3(result, true);
                double volume = Divided(file, solidTree, size, piece, areas[i], Math.Max(LeastSamples, (int)(Samples * areas[i] / all)), each, out List<Vector3d> points);
                if (cancel())
                    return null;
                if (volume > 0) {
                    AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                    foreach (int t in piece)
                        box.Contain(result.GetTriBounds(t));
                    cuts.Add(new Cut { Box = box, Volume = volume, Points = points });
                }
            }
            return cuts;
        }

        static bool IsFar(DMeshAABBTree3 file, Vector3d p, double distance) { return file.FindNearestTriangle(p, distance) == DMesh3.InvalidID; }

        // The smaller part of the space on both sides of a piece, 0 where it is not closed. From below: only what is seen from the piece along one direction, up to the next surface of the file or of the
        // result, so nothing counts twice where the piece is bent
        static double Divided(DMeshAABBTree3 file, DMeshAABBTree3 solid, double size, int[] piece, double total, int count, Action<int, Action<int>> each, out List<Vector3d> points)
        {
            points = new List<Vector3d>();
            DMesh3 result = solid.Mesh;
            Vector3d mean = Vector3d.Zero;
            foreach (int t in piece)
                mean += result.GetTriArea(t) * result.GetTriNormal(t);
            // (a piece that is closed itself has no mean: any direction does. Not Normalized, which gives zero below 2e-16: an area of a face 1e-8 long is less)
            double length = mean.Length;
            Vector3d along = length > 1e-3 * total ? mean * (1 / length) : WayOf(0);
            // points at equal steps of the area
            var at = new List<(Vector3d p, Vector3d n)>();
            double passed = 0;
            foreach (int t in piece) {
                double area = result.GetTriArea(t);
                int k = (int)(Math.Floor((passed + area) / total * count + 0.5) - Math.Floor(passed / total * count + 0.5));
                passed += area;
                Index3i v = result.GetTriangle(t);
                Vector3d a = result.GetVertex(v.a), ab = result.GetVertex(v.b) - a, ac = result.GetVertex(v.c) - a;
                for (int j = 0; j < k; ++j) {
                    // (a sequence that fills a square evenly, folded into the triangle; its first point is the middle of the third side, so from the second on)
                    double x = (0.5 + 0.7548776662466927 * (j + 1)) % 1, y = (0.5 + 0.5698402909980532 * (j + 1)) % 1;
                    if (x + y > 1) {
                        x = 1 - x;
                        y = 1 - y;
                    }
                    at.Add((a + x * ab + y * ac, result.GetTriNormal(t)));
                    points.Add(at[at.Count - 1].p);
                }
            }
            if (at.Count == 0)
                return 0;
            // (the two rays along the direction first: where nothing is seen on one side of the piece the smaller part is 0, whatever the many ways say)
            var depths = new Vector2d[at.Count];
            each(at.Count, i => {
                (Vector3d p, Vector3d n) = at[i];
                double slope = n.Dot(along);
                Vector3d way = slope < 0 ? -along : along;
                double seen(Vector3d d)
                {
                    double depth = Depth(file, p, d);
                    var on = new Ray3d(p + 1e-7 * size * d, d, true);       // (not the triangle of the point itself)
                    int next = solid.FindNearestHitTriangle(on);
                    if (next != DMesh3.InvalidID) {
                        // (outside, and the next surface is left there: the result is solid on this side too, eg two bodies that touch where each of them was closed)
                        if (d.Dot(n) > 0 && result.GetTriNormal(next).Dot(d) > 0)
                            return 0;
                        depth = Math.Min(depth, MeshQueries.TriangleIntersection(result, next, on).RayParameter);
                    }
                    return double.IsInfinity(depth) ? 0 : depth * Math.Abs(slope);
                }
                depths[i] = new Vector2d(seen(way), seen(-way));
            });
            Vector2d sum = Vector2d.Zero;
            foreach (Vector2d d in depths)
                sum += d;
            if (!(Math.Min(sum.x, sum.y) > 0))
                return 0;
            var closed = new bool[at.Count];
            each(at.Count, i => {
                for (int j = 0, open = 0; j < Ways; ++j)
                    if (file.HitsAnyTriangle(new Ray3d(at[i].p, WayOf(j * WayStep % Ways), true)) == false && ++open > 1)
                        return;
                closed[i] = true;
            });
            // (deep in a space with one side open nearly every way ends at the file too, so the piece is asked as a whole)
            int inside = 0;
            foreach (bool c in closed)
                inside += c ? 1 : 0;
            if (inside < Closed * at.Count)
                return 0;
            sum = Vector2d.Zero;
            for (int i = 0; i < closed.Length; ++i)
                if (closed[i])
                    sum += depths[i];
            return Math.Min(sum.x, sum.y) * total / at.Count;
        }

        // the way to the file, infinite where there is nothing
        static double Depth(DMeshAABBTree3 file, Vector3d p, Vector3d way)
        {
            var ray = new Ray3d(p, way, true);
            int hit = file.FindNearestHitTriangle(ray);
            return hit == DMesh3.InvalidID ? double.PositiveInfinity : MeshQueries.TriangleIntersection(file.Mesh, hit, ray).RayParameter;
        }

        // ways spread evenly over the sphere, none along an axis
        static Vector3d WayOf(int j)
        {
            double z = 1 - (2 * j + 1.0) / Ways, r = Math.Sqrt(1 - z * z), a = 2.399963229728653 * j + 0.37;
            return new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
        }

        // The free edges of the file, as points at most half of AtEdge apart: edges of one triangle where no other triangle goes on. Another one that touches the edge is none (the edge of a sheet that
        // lies on the edge of a block, with other vertices, or loose triangles), but a copy of the same triangle, on the same side of the edge, does not count
        sealed class FreeEdges
        {
            readonly PointHashGrid3d<int> grid;
            readonly List<Vector3d> points = new List<Vector3d>();
            readonly double near;

            public FreeEdges(DMesh3 given, DMeshAABBTree3 file, double size)
            {
                near = AtEdge * size;
                grid = new PointHashGrid3d<int>(near, -1);
                foreach (int e in given.BoundaryEdgeIndices()) {
                    Vector3d a = given.GetEdgePoint(e, 0), b = given.GetEdgePoint(e, 1);
                    if (GoesOn(given, file, given.GetEdgeT(e).a, a, b, 1e-6 * size + 1e-15 * a.Length, SeamGap * size))
                        continue;
                    int n = 1 + (int)(a.Distance(b) / (0.5 * near));
                    for (int i = 0; i < n; ++i) {
                        Vector3d p = Vector3d.Lerp(a, b, (i + 0.5) / n);
                        grid.InsertPoint(points.Count, p);
                        points.Add(p);
                    }
                }
            }

            // gap: another triangle this near touches the edge. seam: so near one that goes another way closes it too (a lid a hair above its notch)
            static bool GoesOn(DMesh3 given, DMeshAABBTree3 file, int own, Vector3d a, Vector3d b, double gap, double seam)
            {
                Vector3d m = 0.5 * (a + b), into = Into(given, own, a, b);
                bool found = false;
                var at = new AxisAlignedBox3d(m, seam);
                file.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (box, depth) => found == false && box.Intersects(at),
                    NextTriangleF = t => {
                        if (found || t == own)
                            return;
                        double d2 = MeshQueries.TriDistanceSqr(given, t, m);
                        if (d2 <= seam * seam)
                            found = Into(given, t, a, b).Dot(into) < (d2 <= gap * gap ? 0.999 : 0.5);
                    }
                });
                return found;
            }

            // from an edge into a triangle that touches it
            static Vector3d Into(DMesh3 mesh, int t, Vector3d a, Vector3d b)
            {
                Vector3d along = (b - a).Normalized, way = mesh.GetTriCentroid(t) - a;
                return (way - way.Dot(along) * along).Normalized;
            }

            // whether most of the rim of these triangles runs along free edges
            public bool Holds(DMesh3 mesh, int[] piece)
            {
                if (points.Count == 0)
                    return false;
                var inside = new HashSet<int>(piece);
                double rim = 0, open = 0;
                foreach (int t in piece) {
                    Index3i e = mesh.GetTriEdges(t), other = mesh.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j) {
                        if (inside.Contains(other[j]))
                            continue;
                        Vector3d a = mesh.GetEdgePoint(e[j], 0), b = mesh.GetEdgePoint(e[j], 1), m = 0.5 * (a + b);
                        double length = a.Distance(b);
                        rim += length;
                        if (grid.FindNearestInRadius(m, near, p => points[p].Distance(m)).Key != -1)
                            open += length;
                    }
                }
                return open > OpenRim * rim;
            }
        }
    }
}
