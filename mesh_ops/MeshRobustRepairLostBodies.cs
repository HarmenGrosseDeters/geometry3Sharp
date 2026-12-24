using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Closed bodies of the input that the grid of <see cref="MeshRobustRepair"/> has lost or damaged (#3513): a wall thinner than a cell goes, so a small hollow body is left with holes in
    /// its walls or as single plates, or vanishes. The final lost-part check (<see cref="MeshRobustRepairLostParts"/>) judges only parts whose boxes lie apart and only asks whether anything
    /// is there, so for a body in the hollow space of another, or between other parts, nothing said so. A body is a closed component of the oriented input. It is damaged if the result lacks
    /// more than MaxLost of the points sampled in its solid. PutBack puts the body of the input, with the walls of its own hollow spaces, in the place of what the result has there, if it is
    /// clean and crosses nothing. Deterministic (fixed seed per component, no parallel loop)
    /// </summary>
    internal static class MeshRobustRepairLostBodies
    {
        internal const int MaxBodies = 1000;
        /// <summary> the share of a body's solid that the result may lack </summary>
        internal const double MaxLost = 0.05;
        /// <summary> a body that lacks more than this and cannot be put back counts as missing </summary>
        internal const double MostLost = 0.5;
        const int Points = 200, MinPoints = 20, Tries = 2000;
        const int MaxTries = 24;
        // how far from the box of a body what the grid made of it can reach, of its diagonal
        const double MostOff = 0.25;

        sealed class Body
        {
            public int[] Triangles;
            public AxisAlignedBox3d Box;
            public DMeshAABBTree3 Tree;
            public bool Outward;
            public double Lost;         // the share of its solid that the result lacks
        }

        // a body with the walls of its hollow spaces, and their triangles in the input
        sealed class Whole
        {
            public DMesh3 Mesh;
            public HashSet<int> Triangles;
        }

        /// <summary>
        /// result with the damaged bodies put back; null if there are none or none fits. input: oriented (outward around solid, inward around hollow spaces).
        /// back, missing: the damaged bodies that the returned mesh has as the input has them, and those of the others that lack more than MostLost
        /// </summary>
        public static DMesh3 PutBack(DMesh3 input, DMesh3 result, Func<bool> cancelF, out int back, out int missing)
        {
            back = missing = 0;
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return null;
            List<Body> bodies = closed_components(input);
            if (bodies.Exists(b => b.Outward) == false)
                return null;
            var tree = new DMeshAABBTree3(input, true);
            List<Body> lost = damaged_bodies(input, tree, bodies, result, cancelF);
            if (lost.Count == 0 || cancelF())
                return null;
            var whole = new Dictionary<Body, Whole>();
            foreach (Body b in lost) {
                Whole w = with_hollows(input, bodies, b);
                if (MeshRobustRepair.NotCleanReason(w.Mesh, true) == "")
                    whole[b] = w;
            }
            var comps = new MeshConnectedComponents(result);
            comps.FindConnectedT();
            List<int[]> parts = comps.Components.Select(c => c.Indices).ToList();
            // (one alone may not fit, eg one that crosses another part: the others do not wait for it)
            DMesh3 all = null;
            var put = new List<Body>();
            int tries = MaxTries;
            Action<List<Body>> add = null;
            add = (group) => {
                if (group.Count == 0 || tries-- <= 0 || cancelF())
                    return;
                DMesh3 with = replaced(result, parts, tree, put.Concat(group).Select(b => whole[b]).ToList());
                if (MeshRobustRepair.NotCleanReason(with, true) == "") {
                    all = with;
                    put.AddRange(group);
                } else if (group.Count > 1) {
                    add(group.GetRange(0, group.Count / 2));
                    add(group.GetRange(group.Count / 2, group.Count - group.Count / 2));
                }
            };
            add(lost.FindAll(whole.ContainsKey));
            back = put.Count;
            missing = lost.Count(b => put.Contains(b) == false && b.Lost > MostLost);
            return all;
        }

        // result with these bodies in the place of what it has of them: its components that are nearest to a triangle of such a body almost everywhere, near its box
        static DMesh3 replaced(DMesh3 result, List<int[]> parts, DMeshAABBTree3 inputTree, List<Whole> bodies)
        {
            var with = new DMesh3(result);
            foreach (Whole body in bodies) {
                AxisAlignedBox3d space = body.Mesh.CachedBounds;
                space.Expand(MostOff * MeshRobustRepairLostParts.diagonal(space));
                foreach (int[] part in parts) {
                    int n = Math.Min(64, part.Length), of = 0;
                    if (with.IsTriangle(part[0]) == false || part.All(t => space.Contains(result.GetTriCentroid(t))) == false)
                        continue;
                    for (int i = 0; i < n; ++i)
                        if (body.Triangles.Contains(inputTree.FindNearestTriangle(result.GetTriCentroid(part[(int)((long)i * part.Length / n)]))))
                            ++of;
                    if (10 * of >= 9 * n)
                        foreach (int t in part)
                            with.RemoveTriangle(t);
                }
            }
            foreach (Whole body in bodies)
                MeshEditor.Append(with, body.Mesh);
            return new DMesh3(with, true);
        }

        // the largest boxes first, at most MaxBodies
        static List<Body> closed_components(DMesh3 input)
        {
            var comps = new MeshConnectedComponents(input);
            comps.FindConnectedT();
            var bodies = new List<Body>();
            foreach (var comp in comps.Components) {
                if (comp.Indices.Length < MeshRobustRepairLostParts.MinTriangles || comp.Indices.Any(t => has_boundary(input, t)))
                    continue;
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in comp.Indices)
                    box.Contain(input.GetTriBounds(t));
                bodies.Add(new Body { Triangles = comp.Indices, Box = box });
            }
            // (a stable sort: equal boxes stay in the order of their first triangle)
            bodies = bodies.OrderByDescending(b => MeshRobustRepairLostParts.diagonal(b.Box)).Take(MaxBodies).ToList();
            foreach (Body b in bodies)
                b.Outward = MeshMeasurements.VolumeArea(input, b.Triangles, input.GetVertex).x > 0;
            return bodies;
        }

        static bool has_boundary(DMesh3 m, int t)
        {
            Index3i e = m.GetTriEdges(t);
            return m.IsBoundaryEdge(e.a) || m.IsBoundaryEdge(e.b) || m.IsBoundaryEdge(e.c);
        }

        static List<Body> damaged_bodies(DMesh3 input, DMeshAABBTree3 tree, List<Body> bodies, DMesh3 result, Func<bool> cancelF)
        {
            var damaged = new List<Body>();
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            for (int k = 0; k < bodies.Count && cancelF() == false; ++k) {
                if (bodies[k].Outward == false)
                    continue;
                bodies[k].Lost = lost_share(input, bodies[k], tree, solid, new Random(1 + 7919 * k));
                if (bodies[k].Lost > MaxLost)
                    damaged.Add(bodies[k]);
            }
            return damaged;
        }

        // the share of the body's solid that the result lacks, 0 if the points do not tell
        static double lost_share(DMesh3 input, Body body, DMeshAABBTree3 tree, Func<Vector3d, bool> solid, Random rnd)
        {
            tree_of(input, body);
            foreach (IEnumerable<Vector3d> points in new[] { random_points(body, rnd), points_below(input, body) }) {
                int decided = 0, lost = 0;
                foreach (Vector3d p in points) {
                    // (solid in the input, not in a hollow space of the body)
                    if (body.Tree.FastWindingNumber(p) < 0.75 || tree.FastWindingNumber(p) < 0.75)
                        continue;
                    ++decided;
                    if (solid(p) == false)
                        ++lost;
                    if (decided == Points)
                        break;
                }
                if (decided >= MinPoints)
                    return (double)lost / decided;
            }
            return 0;
        }

        static DMeshAABBTree3 tree_of(DMesh3 input, Body body)
        {
            return body.Tree = body.Tree ?? new DMeshAABBTree3(new DSubmesh3(input, body.Triangles).SubMesh, true);
        }

        static IEnumerable<Vector3d> random_points(Body body, Random rnd)
        {
            AxisAlignedBox3d box = body.Box;
            for (int i = 0; i < Tries; ++i)
                yield return box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
        }

        // points a little below the surface: a wall too thin for random points of the box
        static IEnumerable<Vector3d> points_below(DMesh3 input, Body body)
        {
            int[] triangles = body.Triangles;
            int count = Math.Min(Points, triangles.Length);
            double size = MeshRobustRepairLostParts.diagonal(body.Box);
            foreach (double depth in new[] { 1e-3, 1e-4, 1e-5 })
                for (int i = 0; i < count; ++i) {
                    int t = triangles[(int)((long)i * triangles.Length / count)];
                    yield return input.GetTriCentroid(t) - depth * size * input.GetTriNormal(t);
                }
        }

        // the body with the walls of the hollow spaces that lie in it directly: not those of another body in such a space
        static Whole with_hollows(DMesh3 input, List<Body> bodies, Body body)
        {
            var triangles = new List<int>(body.Triangles);
            foreach (Body wall in bodies) {
                if (wall.Outward || body.Box.Contains(wall.Box) == false || lies_in(input, wall, body) == false)
                    continue;
                if (bodies.Exists(b => b.Outward && b != body && body.Box.Contains(b.Box) && b.Box.Contains(wall.Box) && lies_in(input, wall, b)) == false)
                    triangles.AddRange(wall.Triangles);
            }
            return new Whole { Mesh = new DSubmesh3(input, triangles).SubMesh, Triangles = new HashSet<int>(triangles) };
        }

        static bool lies_in(DMesh3 input, Body inner, Body outer)
        {
            DMeshAABBTree3 tree = tree_of(input, outer);
            int n = Math.Min(16, inner.Triangles.Length), inside = 0;
            for (int i = 0; i < n; ++i)
                if (tree.FastWindingNumber(input.GetTriCentroid(inner.Triangles[(int)((long)i * inner.Triangles.Length / n)])) > 0.5)
                    ++inside;
            return 2 * inside > n;
        }
    }
}
