using System;
using g3;
using System.Collections.Generic;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        internal sealed partial class CopyDifference
        {
            // The space that a piece shuts off, whatever its rim is like: beside it nearly every way ends at the copy or at another piece that is left out (a tunnel with two lids), and on its other side
            // some way leads into the open. Between hollow cells no way does. reach grows by that space. file: the winding number of the input as given, null if the result is not checked by points.
            // pieces: the tree of mesh, count: how many pieces there are
            const int ShutSamples = 16, MostWays = 8, FlatWays = 6;      // (at most ShutSamples^2 points in a triangle, 4 ShutSamples^2 triangles of a piece; 8 of 9 steep ways and 6 of 9 flat ones)
            const int ManyPieces = 8;                      // (from so many on the pieces are shared among the threads, not the points of each: a solid that fell into loose triangles has hundreds)
            const double ShutDust = 1e-5;                  // (all pieces that are too small to be asked shut off less than this share of the cube of the size)
            static double ShutOff(DMesh3 mesh, List<int> patch, int count, ResultCheck.WindingNumber file, DMeshAABBTree3 copy, ResultCheck.WindingNumber solid, DMeshAABBTree3 pieces, bool serial, ref AxisAlignedBox3d reach)
            {
                if (copy == null)
                    return 0;
                double total = 0, size = copy.Mesh.CachedBounds.DiagonalLength, step = FoldStep * size;
                foreach (int t in patch)
                    total += mesh.GetTriArea(t);
                if (total * count <= ShutDust * size * size)
                    return 0;
                // (many pieces: fewer points in each)
                int most = Math.Max(4, Math.Min(ShutSamples, (int)Math.Sqrt(64.0 * ShutSamples * ShutSamples / count)));
                var asked = new List<(Vector3d at, int tid, double area)>();
                double passed = 0;
                foreach (int t in patch) {
                    double area = mesh.GetTriArea(t);
                    if (HasDirections(mesh, t) == false)
                        continue;
                    int triangles = 4 * most * most;
                    if (patch.Count > triangles) {
                        // (a finely divided piece: triangles at equal steps of the area, each for one step)
                        double steps = Math.Floor((passed + area) / total * triangles) - Math.Floor(passed / total * triangles);
                        passed += area;
                        if (steps == 0)
                            continue;
                        area = steps * total / triangles;
                    }
                    int k = Math.Max(1, Math.Min(most, (int)Math.Ceiling(most * Math.Sqrt(area / total))));
                    var samples = new Vector3d[k * k];
                    Index3i v = mesh.GetTriangle(t);
                    MeshRobustRepairLostArea.Samples(mesh.GetVertex(v.a), mesh.GetVertex(v.b), mesh.GetVertex(v.c), k, samples, 0);
                    foreach (Vector3d c in samples)
                        asked.Add((c, t, area / samples.Length));
                }
                // how far the rim is from the copy, on average over its length
                double gap = 0, length = 0;
                foreach (var e in RimOf(mesh, patch, out _)) {
                    double l = e.edge.Item1.Distance(e.edge.Item2);
                    Vector3d at = 0.5 * (e.edge.Item1 + e.edge.Item2);
                    int near = copy.FindNearestTriangle(at);
                    gap += l * Math.Sqrt(MeshQueries.TriDistanceSqr(copy.Mesh, near, at));
                    length += l;
                }
                gap = length > 0 ? gap / length : 0;
                var depths = new double[2 * asked.Count];
                var layers = new int[depths.Length];
                void ask(int i) {
                    var a = asked[i / 2];
                    double depth = ShutDepth(a.at, (i % 2 == 0 ? -1 : 1) * mesh.GetTriNormal(a.tid), (mesh.GetTriVertex(a.tid, 1) - mesh.GetTriVertex(a.tid, 0)).Normalized, step, file, copy, solid, pieces, gap);
                    depths[i] = depth;
                    if (depth > 0)
                        layers[i] = LayersAt(pieces, a.at, mesh.GetTriNormal(a.tid), 2 * step);
                }
                if (serial)
                    for (int i = 0; i < depths.Length; ++i)
                        ask(i);
                else
                    gParallel.ForEach(Interval1i.Range(depths.Length), ask);
                double sum = 0;
                for (int i = 0; i < depths.Length; ++i)
                    if (depths[i] > 0) {
                        sum += asked[i / 2].area * depths[i] / layers[i];
                        reach.Contain(asked[i / 2].at + (i % 2 == 0 ? -1 : 1) * depths[i] * mesh.GetTriNormal(asked[i / 2].tid));
                    }
                // (each wall of a closed piece looks into the same space)
                return Math.Min(sum, reach.Volume);
            }

            // false for a triangle without area, or so small that its normal or its first edge comes out as zero: no ray can start from it
            static bool HasDirections(DMesh3 mesh, int t)
            {
                return mesh.GetTriArea(t) > 0 && mesh.GetTriNormal(t).IsNormalized && (mesh.GetTriVertex(t, 1) - mesh.GetTriVertex(t, 0)).Normalized.IsNormalized;
            }

            // how far it is from c along n to the end of the space on that side that the piece at c shuts off, 0 if it shuts off none. x: a direction in the piece
            static double ShutDepth(Vector3d c, Vector3d n, Vector3d x, double step, ResultCheck.WindingNumber file, DMeshAABBTree3 copy, ResultCheck.WindingNumber solid, DMeshAABBTree3 pieces, double gap)
            {
                Vector3d from = c + step * n, back = c - step * n, y = n.Cross(x);
                double depth = DistanceTo(copy, pieces, new Ray3d(from, n, true));
                if (double.IsInfinity(depth) || Math.Abs(solid.At(from)) >= 0.5)
                    return 0;
                // (a space that is clearly solid in the file is for the check of the result by points. Two lids of a tunnel make numbers near one half there, which prove nothing. Asked before
                // the ways below, which take most of the time: a solid that fell into loose triangles would send dozens of rays from each of them)
                double inside = file == null ? 0 : Math.Abs(file.At(from + 0.5 * depth * n));
                if (inside >= 0.5 && Math.Abs(inside - Math.Round(inside)) <= ResultCheck.WindingNumber.ClearDistance)
                    return 0;
                // (no round angles: in a regular grid such ways run through edges)
                Vector3d way(int j, double rise, double turn) => (rise * n + Math.Cos(Math.PI * j / 4 + turn) * x + Math.Sin(Math.PI * j / 4 + turn) * y).Normalized;
                bool leadsOut(Vector3d w) => copy.HitsAnyTriangle(new Ray3d(back, -w, true)) == false;
                bool ends(Vector3d p, Vector3d w) { var ray = new Ray3d(p, w, true); return copy.HitsAnyTriangle(ray) || pieces.HitsAnyTriangle(ray); }
                // (it ends where it meets something that has the piece or the copy above it. Beside a sheet that hovers over a face
                // it does not. The flat ways fall by a quarter of their length, and 6 of 9 are enough: a lid may stand off a narrow slot)
                bool isShut(Vector3d w) {
                    if (depth > 2 * gap)      // (much deeper than its rim is high: no sheet over a face)
                        return ends(from, w);
                    double far = DistanceTo(copy, pieces, new Ray3d(from, w, true));
                    return double.IsInfinity(far) == false && ends(from + 0.98 * far * w, -n);
                }
                int open = leadsOut(n) ? 1 : 0;
                bool manyShut(double rise, int needed) {
                    int slip = 9 - needed;      // (so many of the 8 ways may lead out)
                    for (int j = 0; j < 8; ++j)
                        if (isShut(way(j, rise, 0.37)) == false && --slip < 0)
                            return false;
                    return true;
                }
                if (manyShut(1.07, MostWays) == false || depth <= 2 * gap && manyShut(0.25, FlatWays) == false)      // (a single way can slip through an edge)
                    return 0;
                foreach (double rise in new[] { 1.07, 0.4, 0.15, 0.05 })      // (under a roof only flat ways lead out)
                    for (int j = 0; j < 8 && open < 2; ++j)
                        if (leadsOut(way(j, rise, 0.37 + rise)))
                            ++open;
                if (open < 2)
                    return 0;
                return depth;
            }

            // the pieces that lie on each other at a point count as one
            static int LayersAt(DMeshAABBTree3 pieces, Vector3d c, Vector3d n, double gap)
            {
                int count = 0;
                var at = new AxisAlignedBox3d(c, gap);
                pieces.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (box, depth) => box.Intersects(at),
                    NextTriangleF = t => {
                        if (Math.Abs(pieces.Mesh.GetTriNormal(t).Dot(n)) > 0.5 && MeshQueries.TriDistanceSqr(pieces.Mesh, t, c) <= gap * gap)
                            ++count;
                    }
                });
                return Math.Max(1, count);
            }

            // from the start of the ray to the nearer of the two meshes
            static double DistanceTo(DMeshAABBTree3 one, DMeshAABBTree3 other, Ray3d ray)
            {
                double nearest = double.PositiveInfinity;
                foreach (DMeshAABBTree3 tree in new[] { one, other }) {
                    int hit = tree.FindNearestHitTriangle(ray);
                    if (hit != DMesh3.InvalidID)
                        nearest = Math.Min(nearest, MeshQueries.TriangleIntersection(tree.Mesh, hit, ray).RayParameter);
                }
                return nearest;
            }
        }
    }
}
