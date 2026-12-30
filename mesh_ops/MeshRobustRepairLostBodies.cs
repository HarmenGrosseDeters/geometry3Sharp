using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Closed bodies of the input that the grid of <see cref="MeshRobustRepair"/> has lost or damaged: a wall thinner than a cell goes, so a small hollow body is left with holes in
    /// its walls or as single plates, or vanishes. The final lost-part check (<see cref="MeshRobustRepairLostParts"/>) judges only parts whose boxes lie apart and only asks whether anything
    /// is there, so for a body in the hollow space of another, or between other parts, nothing said so. A body is a closed outward component of the oriented input with the walls of the
    /// hollow spaces directly in it (a body stored more than once counts once). It is damaged if the result lacks more than MaxLost of the points sampled in its solid. PutBack puts the body
    /// of the input in the place of what the result has of it, together with every body that the grid has joined to it. Deterministic (fixed seed per component, no parallel loop)
    /// </summary>
    internal static class MeshRobustRepairLostBodies
    {
        /// <summary> so many bodies are judged, the largest first </summary>
        internal const int MaxBodies = 1000;
        /// <summary> the share of a body's solid that the result may lack </summary>
        internal const double MaxLost = 0.05;
        /// <summary> a body that lacks more than this and cannot be put back counts as missing </summary>
        internal const double MostLost = 0.5;
        const int Points = 200, FewPoints = 50, MinPoints = 20, Tries = 2000;
        const int MaxTries = 8;
        // a component of the result has a part of a body if the triangles nearest to that body have this share of the body's own surface
        const double PartShare = 0.05;

        sealed class Body
        {
            public int[] Triangles;     // without the walls of its hollow spaces
            public List<int> Whole;     // with them (outward bodies only)
            public AxisAlignedBox3d Box;
            public DMeshAABBTree3 Tree;
            public bool Outward;
            public double Lost;         // the share of its solid that the result lacks
            public bool Overlaps;       // some of what it lacks is solid twice in the input: it does not stand alone, and cannot be put back alone
        }

        // bodies that go back together, and the components of the result whose place they take
        sealed class Group
        {
            public List<int> Bodies = new List<int>();
            public HashSet<int> Remains = new HashSet<int>();
            public DMesh3 Mesh;
            public DMeshAABBTree3 Tree;
            public HashSet<int> Crosses = new HashSet<int>();   // other components of the result that Mesh crosses
        }

        /// <summary>
        /// result with the damaged bodies put back; null if there are none or none fits. input: oriented (outward around solid, inward around hollow spaces).
        /// back, missing: the damaged bodies that the returned mesh has as the input has them, and those of the others that lack more than MostLost
        /// </summary>
        public static DMesh3 PutBack(DMesh3 input, DMesh3 result, Func<bool> cancelF, out int back, out int missing)
        {
            return PutBack(input, result, cancelF, default(System.Threading.CancellationToken), out back, out missing, out _);
        }

        public static DMesh3 PutBack(DMesh3 input, DMesh3 result, Func<bool> cancelF, System.Threading.CancellationToken cancellation, out int back, out int missing)
        {
            return PutBack(input, result, cancelF, cancellation, out back, out missing, out _);
        }

        public static DMesh3 PutBack(DMesh3 input, DMesh3 result, Func<bool> cancelF, System.Threading.CancellationToken cancellation, out int back, out int missing, out bool cancelled)
        {
            back = missing = 0;
            cancelled = false;
            int cancelHit = 0;
            Func<bool> latched = (cancelF == null && cancellation.CanBeCanceled == false) ? (Func<bool>)(() => false) : () => {
                if (System.Threading.Volatile.Read(ref cancelHit) != 0)
                    return true;
                if (cancellation.IsCancellationRequested || (cancelF != null && cancelF())) {
                    System.Threading.Volatile.Write(ref cancelHit, 1);
                    return true;
                }
                return false;
            };
            bool didCancel() => System.Threading.Volatile.Read(ref cancelHit) != 0;
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return null;
            if (latched()) { cancelled = true; return null; }
            var parts = new MeshConnectedComponents(input);
            parts.FindConnectedT();
            if (latched()) { cancelled = true; return null; }
            List<Body> bodies = closed_components(input, parts, out HashSet<int> twins);
            if (bodies.Exists(b => b.Outward) == false)
                return null;
            if (latched()) { cancelled = true; return null; }
            if (twins.Count > 0) {
                // (a copy without the second ones: the winding number is then that of one body)
                input = new DMesh3(input);
                foreach (int t in twins)
                    input.RemoveTriangle(t);
            }
            var tree = new DMeshAABBTree3(input, true);
            for (int b = 0; b < bodies.Count; ++b) {
                if (latched()) { cancelled = true; return null; }
                if (bodies[b].Outward)
                    bodies[b].Whole = with_hollows(input, bodies, b, latched, cancellation);
            }
            if (latched()) { cancelled = true; return null; }
            DMeshAABBTree3 rest = tree_of_rest(input, bodies);
            List<int> damaged = damaged_bodies(input, rest, bodies, result, latched, cancellation);
            if (didCancel() || latched()) { cancelled = true; return null; }
            if (damaged.Count == 0)
                return null;
            var put = new HashSet<int>();
            DMesh3 with = put_back(input, tree, parts, twins, bodies, damaged, result, latched, cancellation, put);
            if (didCancel() || latched()) { cancelled = true; return null; }
            List<int> left = damaged.FindAll(b => put.Contains(b) == false && bodies[b].Lost > MostLost);
            if (with != null && left.Count > 0) {
                // (one that lies in the solid of a body that is back is there with it)
                Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(with);
                foreach (int b in left) {
                    if (latched()) { cancelled = true; return null; }
                    measure(input, bodies[b], bodies, rest, solid, new Random(1 + 7919 * b), latched, cancellation);
                    if (didCancel()) { cancelled = true; return null; }
                }
            }
            if (didCancel() || latched()) { cancelled = true; return null; }
            back = damaged.Count(put.Contains);
            missing = left.Count(b => bodies[b].Lost > MostLost);
            return with;
        }

        static bool is_cancelled(Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            return cancellation.IsCancellationRequested || (cancelF != null && cancelF());
        }

        static DMesh3 put_back(DMesh3 input, DMeshAABBTree3 inputTree, MeshConnectedComponents parts, HashSet<int> twins, List<Body> bodies, List<int> damaged, DMesh3 result, Func<bool> cancelF, System.Threading.CancellationToken cancellation, HashSet<int> put)
        {
            // which body each triangle of the input belongs to. The parts of no body (open ones, walls of no body) follow after the bodies
            var owner = new Dictionary<int, int>();
            int nBodies = bodies.Count;
            var areaOfPart = new double[nBodies + parts.Count];
            for (int b = 0; b < nBodies; ++b)
                if (bodies[b].Outward)
                    foreach (int t in bodies[b].Whole) {
                        owner[t] = b;
                        areaOfPart[b] += input.GetTriArea(t);
                    }
            for (int k = 0; k < parts.Count; ++k) {
                if (owner.ContainsKey(parts[k].Indices[0]) || twins.Contains(parts[k].Indices[0]))
                    continue;
                foreach (int t in parts[k].Indices) {
                    owner[t] = nBodies + k;
                    areaOfPart[nBodies + k] += input.GetTriArea(t);
                }
            }
            if (is_cancelled(cancelF, cancellation))
                return null;
            // the area of each component of the result by the body that is nearest
            var comps = new MeshConnectedComponents(result);
            comps.FindConnectedT();
            var componentOf = new int[result.MaxTriangleID];
            var area = new double[comps.Count];
            var areaOf = new Dictionary<int, double>[comps.Count];
            int checkedTris = 0;
            for (int c = 0; c < comps.Count; ++c) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                areaOf[c] = new Dictionary<int, double>();
                foreach (int t in comps[c].Indices) {
                    if ((++checkedTris & 31) == 0 && is_cancelled(cancelF, cancellation))
                        return null;
                    componentOf[t] = c;
                    int b = owner[inputTree.FindNearestTriangle(result.GetTriCentroid(t))];
                    double a = result.GetTriArea(t);
                    area[c] += a;
                    areaOf[c].TryGetValue(b, out double sum);
                    areaOf[c][b] = sum + a;
                }
            }
            if (is_cancelled(cancelF, cancellation))
                return null;
            var componentsOf = new Dictionary<int, List<int>>();
            for (int c = 0; c < comps.Count; ++c)
                foreach (var kv in areaOf[c])
                    if (kv.Key < nBodies && kv.Value > PartShare * areaOfPart[kv.Key]) {
                        if (componentsOf.TryGetValue(kv.Key, out List<int> list) == false)
                            componentsOf[kv.Key] = list = new List<int>();
                        list.Add(c);
                    }

            // the bodies that the grid has joined go back together. (Not a component that has more than a little of an open part, or a good part of a small one: that would be lost)
            var groups = new List<Group>();
            var grouped = new HashSet<int>();
            foreach (int first in damaged) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                if (grouped.Add(first) == false)
                    continue;
                var group = new Group();
                var todo = new Queue<int>();
                todo.Enqueue(first);
                bool fits = true;
                while (todo.Count > 0) {
                    int b = todo.Dequeue();
                    group.Bodies.Add(b);
                    fits &= bodies[b].Overlaps == false;
                    if (componentsOf.TryGetValue(b, out List<int> remains) == false)
                        continue;
                    foreach (int c in remains) {
                        if (group.Remains.Add(c) == false)
                            continue;
                        foreach (int other in areaOf[c].Keys.OrderBy(k => k))
                            if (other >= nBodies)
                                fits &= areaOf[c][other] <= PartShare * Math.Min(area[c], areaOfPart[other]);
                            else if (areaOf[c][other] > PartShare * areaOfPart[other] && grouped.Add(other))
                                todo.Enqueue(other);
                    }
                }
                if (fits == false)
                    continue;
                group.Mesh = mesh_of(input, group.Bodies.SelectMany(b => bodies[b].Whole));
                if (MeshRobustRepair.NotCleanReasonCancellable(group.Mesh, true, cancelF, cancellation) != "") {
                    if (is_cancelled(cancelF, cancellation))
                        return null;
                    continue;
                }
                if (is_cancelled(cancelF, cancellation))
                    return null;
                group.Tree = new DMeshAABBTree3(group.Mesh, true);
                groups.Add(group);
                if (is_cancelled(cancelF, cancellation))
                    return null;
            }
            // small pieces near these groups, and near nothing else, go with each group they are near
            var inGroups = new HashSet<int>(groups.SelectMany(g => g.Bodies));
            for (int c = 0; c < comps.Count; ++c)
                if (areaOf[c].Sum(kv => inGroups.Contains(kv.Key) ? kv.Value : 0) >= 0.9 * area[c])
                    foreach (Group group in groups)
                        if (group.Bodies.Exists(areaOf[c].ContainsKey))
                            group.Remains.Add(c);

            if (is_cancelled(cancelF, cancellation))
                return null;
            // a group that crosses a component that stays, or a group before it, does not go back; its own remains then stay, and can be in the way of another
            var resultTree = new DMeshAABBTree3(result, true);
            foreach (Group group in groups) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                var hits = resultTree.FindAllIntersections(group.Tree);
                foreach (var hit in hits.Points)
                    group.Crosses.Add(componentOf[hit.t0]);
                foreach (var hit in hits.Segments)
                    group.Crosses.Add(componentOf[hit.t0]);
                group.Crosses.ExceptWith(group.Remains);
                if (is_cancelled(cancelF, cancellation))
                    return null;
            }
            for (int i = 0; i < groups.Count; ++i) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                for (int j = groups.Count - 1; j > i; --j) {
                    if (is_cancelled(cancelF, cancellation))
                        return null;
                    if (groups[i].Mesh.CachedBounds.Intersects(groups[j].Mesh.CachedBounds) && groups[i].Tree.TestIntersection(groups[j].Tree))
                        groups.RemoveAt(j);
                }
            }
            for (bool changed = true; changed; ) {
                var gone = new HashSet<int>(groups.SelectMany(g => g.Remains));
                changed = groups.RemoveAll(g => g.Crosses.IsSubsetOf(gone) == false) > 0;
            }

            // (what these tests do not see, eg faces that touch: the whole mesh is checked, all groups at once, else in halves)
            DMesh3 all = null;
            var kept = new List<Group>();
            int tries = MaxTries;
            Action<List<Group>> add = null;
            add = (some) => {
                if (some.Count == 0 || tries-- <= 0 || is_cancelled(cancelF, cancellation))
                    return;
                DMesh3 with = replaced(result, comps, kept.Concat(some).ToList());
                if (is_cancelled(cancelF, cancellation))
                    return;
                if (MeshRobustRepair.NotCleanReasonCancellable(with, true, cancelF, cancellation) == "") {
                    if (is_cancelled(cancelF, cancellation))
                        return;
                    all = with;
                    kept.AddRange(some);
                } else if (is_cancelled(cancelF, cancellation)) {
                    return;
                } else if (some.Count > 1) {
                    add(some.GetRange(0, some.Count / 2));
                    add(some.GetRange(some.Count / 2, some.Count - some.Count / 2));
                }
            };
            add(groups);
            if (is_cancelled(cancelF, cancellation))
                return null;
            foreach (Group group in kept)
                put.UnionWith(group.Bodies);
            return all;
        }

        static DMesh3 replaced(DMesh3 result, MeshConnectedComponents comps, List<Group> groups)
        {
            var with = new DMesh3(result);
            foreach (int c in groups.SelectMany(g => g.Remains).Distinct())
                foreach (int t in comps[c].Indices)
                    with.RemoveTriangle(t);
            foreach (Group group in groups)
                MeshEditor.AppendKeepingNormals(with, group.Mesh);
            return new DMesh3(with, true);
        }

        // the largest boxes first. twins: the triangles of components that are there already, vertex for vertex and with the same orientation
        static List<Body> closed_components(DMesh3 input, MeshConnectedComponents parts, out HashSet<int> twins)
        {
            var bodies = new List<Body>();
            foreach (var part in parts.Components) {
                if (part.Indices.Length < MeshRobustRepairLostParts.MinTriangles || part.Indices.Any(t => has_boundary(input, t)))
                    continue;
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in part.Indices)
                    box.Contain(input.GetTriBounds(t));
                bodies.Add(new Body { Triangles = part.Indices, Box = box });
            }
            twins = new HashSet<int>();
            var once = new List<Body>();
            foreach (var same in bodies.GroupBy(b => (b.Box.Min, b.Box.Max, b.Triangles.Length))) {
                var different = new List<(HashSet<(Vector3d, Vector3d, Vector3d)> triangles, Body body)>();
                foreach (Body b in same) {
                    if (different.Count > 0 && different.Exists(d => b.Triangles.All(t => d.triangles.Contains(corners(input, t))))) {
                        twins.UnionWith(b.Triangles);
                        continue;
                    }
                    different.Add((new HashSet<(Vector3d, Vector3d, Vector3d)>(b.Triangles.Select(t => corners(input, t))), b));
                    once.Add(b);
                }
            }
            // (a stable sort: equal boxes stay in the order of their first triangle)
            bodies = once.OrderByDescending(b => MeshRobustRepairLostParts.diagonal(b.Box)).ToList();
            foreach (Body b in bodies)
                b.Outward = MeshMeasurements.VolumeArea(input, b.Triangles, input.GetVertex).x > 0;
            return bodies;
        }

        // the corners of a triangle in their order, the smallest first
        static (Vector3d, Vector3d, Vector3d) corners(DMesh3 m, int t)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(t, ref a, ref b, ref c);
            return a.CompareTo(b) <= 0 && a.CompareTo(c) <= 0 ? (a, b, c) : b.CompareTo(c) <= 0 ? (b, c, a) : (c, a, b);
        }

        static bool has_boundary(DMesh3 m, int t)
        {
            Index3i e = m.GetTriEdges(t);
            return m.IsBoundaryEdge(e.a) || m.IsBoundaryEdge(e.b) || m.IsBoundaryEdge(e.c);
        }

        // the triangles of the input that are in none of the bodies (open parts, the smallest ones); null if there are none
        static DMeshAABBTree3 tree_of_rest(DMesh3 input, List<Body> bodies)
        {
            var inBodies = new HashSet<int>(bodies.SelectMany(b => b.Triangles));
            var rest = input.TriangleIndices().Where(t => inBodies.Contains(t) == false).ToList();
            return rest.Count > 0 ? new DMeshAABBTree3(mesh_of(input, rest), true) : null;
        }

        static List<int> damaged_bodies(DMesh3 input, DMeshAABBTree3 rest, List<Body> bodies, DMesh3 result, Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            var damaged = new List<int>();
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            int judged = 0;
            for (int k = 0; k < bodies.Count && judged < MaxBodies && is_cancelled(cancelF, cancellation) == false; ++k) {
                if (bodies[k].Outward == false)
                    continue;
                ++judged;
                measure(input, bodies[k], bodies, rest, solid, new Random(1 + 7919 * k), cancelF, cancellation);
                if (is_cancelled(cancelF, cancellation))
                    return damaged;
                if (bodies[k].Lost > MaxLost)
                    damaged.Add(k);
            }
            return damaged;
        }

        // the share of the body's solid that the result lacks, 0 if the points do not tell
        static void measure(DMesh3 input, Body body, List<Body> bodies, DMeshAABBTree3 rest, Func<Vector3d, bool> solid, Random rnd, Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            var bodyTree = body.Whole.Count == body.Triangles.Length ? tree_of(input, body) : new DMeshAABBTree3(mesh_of(input, body.Whole), true);
            // the winding number of the input. (A closed component adds nothing outside its box: with many bodies this takes a fraction of the time that one tree of the whole input takes)
            List<Body> near = bodies.FindAll(b => b.Box.Intersects(body.Box));
            Func<Vector3d, double> winding = (p) => {
                double w = rest != null ? rest.FastWindingNumber(p) : 0;
                foreach (Body b in near) {
                    if (is_cancelled(cancelF, cancellation))
                        return w;
                    if (b.Box.Contains(p))
                        w += tree_of(input, b).FastWindingNumber(p);
                }
                return w;
            };
            foreach (IEnumerable<Vector3d> points in new[] { random_points(body, rnd), points_below(input, body) }) {
                int decided = 0, lost = 0, twice = 0;
                foreach (Vector3d p in points) {
                    if (is_cancelled(cancelF, cancellation))
                        return;
                    // (in the wall of the body, by its own small tree, and solid in the input)
                    if (bodyTree.FastWindingNumber(p) < 0.75)
                        continue;
                    // (that of the input costs most: asked only where the result is empty)
                    if (solid(p) == false) {
                        double w = winding(p);
                        if (is_cancelled(cancelF, cancellation))
                            return;
                        if (w < 0.75)
                            continue;
                        if (w > 1.5)
                            ++twice;
                        ++lost;
                    }
                    ++decided;
                    // (most of it is gone: more points would not change that)
                    if (decided == Points || decided == FewPoints && lost > 0.8 * decided)
                        break;
                }
                if (decided >= MinPoints) {
                    body.Lost = (double)lost / decided;
                    body.Overlaps = 20 * twice > lost;
                    return;
                }
            }
        }

        // whole components of the input as a mesh. (DSubmesh3 takes tables of the size of the input each time: with 1000 bodies most of the time went there)
        static DMesh3 mesh_of(DMesh3 input, IEnumerable<int> triangles)
        {
            var mesh = DMesh3.WithoutNormals();
            var vertices = new Dictionary<int, int>();
            foreach (int t in triangles) {
                Index3i tri = input.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    if (vertices.TryGetValue(tri[j], out int v) == false)
                        vertices[tri[j]] = v = mesh.AppendVertex(input.GetVertex(tri[j]));
                    tri[j] = v;
                }
                mesh.AppendTriangle(tri);
            }
            return mesh;
        }

        static DMeshAABBTree3 tree_of(DMesh3 input, Body body)
        {
            return body.Tree = body.Tree ?? new DMeshAABBTree3(mesh_of(input, body.Triangles), true);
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
        static List<int> with_hollows(DMesh3 input, List<Body> bodies, int k, Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            Body body = bodies[k];
            var triangles = new List<int>(body.Triangles);
            foreach (Body wall in bodies) {
                if (is_cancelled(cancelF, cancellation))
                    return triangles;
                if (wall.Outward || body.Box.Contains(wall.Box) == false || lies_in(input, wall, body) == false)
                    continue;
                if (bodies.Exists(b => b.Outward && b != body && body.Box.Contains(b.Box) && b.Box.Contains(wall.Box) && lies_in(input, wall, b)) == false)
                    triangles.AddRange(wall.Triangles);
            }
            return triangles;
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
