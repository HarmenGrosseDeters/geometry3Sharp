using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The hollow-space report of <see cref="MeshRobustRepair"/> (#3248): the shells of the input that lie inside its solid and whose inside the result fills.
    /// A shell (a connected component, closed or with holes) is judged at sampled points of its box that it encloses and that lie in the solid without it. Where the
    /// shell runs against the solid the winding number of all is 0: a hollow space. Where it runs the same way it is 2: a wall with the wrong orientation, or a body
    /// modelled inside another, which the input does not say. Points where a winding number does not decide (between 1/4 and 3/4 off a whole number of shells, near a
    /// hole of the input) do not count. A gap too thin for random points of its box is judged at points halfway between its two sides. A shell of which more than a
    /// fifth lies outside the others is a part that overlaps them, not one inside. WithWalls puts the walls of the filled ones back. Deterministic (fixed seed per shell, no sum across threads).
    /// </summary>
    internal static class MeshRobustRepairHollows
    {
        internal const int MaxShells = 1000;
        const int Points = 32, MinPoints = 8, Tries = 2048;

        /// <summary> false if no component of mesh lies in the box of another: Count is then 0 and 0. Cheap (components and boxes) </summary>
        public static bool HasInnerShell(DMesh3 mesh)
        {
            return mesh.TriangleCount > 0 && inner_shells(mesh, out _, out _).Count > 0;
        }

        static List<int> inner_shells(DMesh3 mesh, out MeshConnectedComponents comps, out AxisAlignedBox3d[] boxes)
        {
            comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            boxes = new AxisAlignedBox3d[comps.Count];
            for (int i = 0; i < boxes.Length; ++i) {
                boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in comps[i].Indices)
                    boxes[i].Contain(mesh.GetTriBounds(t));
            }
            return inside_another(boxes);
        }

        /// <summary> filled: hollow spaces of the input that result fills, by its reading (welded and oriented) or as it is given (given; the reading can turn the wall of
        /// a hollow space in a body with large holes the wrong way); unclear: filled shells that run the same way as the solid around them </summary>
        public static void Count(DMesh3 reading, DMesh3 given, DMesh3 result, out int filled, out int unclear, bool parallel = true)
        {
            filled = unclear = 0;
            foreach (Shell shell in judge(reading, given, result, parallel)) {
                if (shell.Kind == Kinds.HollowFilled) ++filled;
                if (shell.Kind == Kinds.SameFilled) ++unclear;
            }
        }

        // HollowKept: a hollow space that the result has. Apart: most of the shell's inside is solid by the shell alone, eg a body in a hollow space
        enum Kinds { None, HollowKept, HollowFilled, SameFilled, Apart }
        struct Shell
        {
            public int[] Triangles;
            public AxisAlignedBox3d Box;
            public Kinds Kind;
        }

        static Shell[] judge(DMesh3 reading, DMesh3 given, DMesh3 result, bool parallel)
        {
            if (reading.TriangleCount == 0 || result.TriangleCount == 0)
                return new Shell[0];
            List<int> inner = inner_shells(reading, out MeshConnectedComponents comps, out AxisAlignedBox3d[] boxes);
            var shells = new Shell[inner.Count];
            if (inner.Count == 0)
                return shells;
            // (the winding numbers are built here: the queries below run in parallel)
            var tree = new DMeshAABBTree3(reading, true);
            tree.FastWindingNumber(Vector3d.Zero);
            DMeshAABBTree3 givenTree = tree;
            if (ReferenceEquals(given, reading) == false) {
                givenTree = new DMeshAABBTree3(given, true);
                givenTree.FastWindingNumber(Vector3d.Zero);
            }
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            Action<int> judge = (k) => {
                shells[k] = new Shell { Triangles = comps[inner[k]].Indices, Box = boxes[inner[k]] };
                var own = new DMeshAABBTree3(new DSubmesh3(reading, shells[k].Triangles).SubMesh, true);
                AxisAlignedBox3d box = shells[k].Box;
                var rnd = new Random(1 + 7919 * k);
                int hollow = 0, hollowFilled = 0, same = 0, sameFilled = 0, outside = 0;
                Action<Vector3d> look = (p) => {
                    double w = own.FastWindingNumber(p);
                    if (Math.Abs(w) < 0.75)
                        return;
                    double all = tree.FastWindingNumber(p), rest = all - w;
                    bool emptyAsGiven = Math.Abs(givenTree.FastWindingNumber(p)) <= 0.25;
                    if (Math.Abs(rest) < (emptyAsGiven ? 0.5 : 0.75)) {
                        ++outside;
                        return;
                    }
                    if (Math.Abs(all) <= 0.25 || emptyAsGiven) {
                        ++hollow;
                        if (solid(p)) ++hollowFilled;
                    } else if (w * rest > 0) {
                        ++same;
                        if (solid(p)) ++sameFilled;
                    }
                };
                for (int i = 0; i < Tries && hollow < Points && same < Points && (i < 512 || hollow + same > 0); ++i)
                    look(box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth));
                // (a gap much thinner than its box: random points miss it)
                if (hollow < MinPoints && same < MinPoints && outside < MinPoints) {
                    hollow = hollowFilled = same = sameFilled = outside = 0;
                    foreach (Vector3d p in halfway(own))
                        look(p);
                }
                if (hollow >= MinPoints && 4 * outside <= hollow)
                    shells[k].Kind = 2 * hollowFilled > hollow ? Kinds.HollowFilled : Kinds.HollowKept;
                else if (same >= MinPoints && 4 * outside <= same && 2 * sameFilled > same)
                    shells[k].Kind = Kinds.SameFilled;
                else if (outside >= MinPoints && hollow + same < outside)
                    shells[k].Kind = Kinds.Apart;
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(inner.Count), judge);
            else
                gParallel.ForEach_Sequential(Interval1i.Range(inner.Count), judge);
            // (serial: the filter is a state of the tree)
            var component = new int[reading.MaxTriangleID];
            for (int i = 0; i < comps.Count; ++i)
                foreach (int t in comps[i].Indices)
                    component[t] = i;
            for (int k = 0; k < shells.Length; ++k)
                if ((shells[k].Kind == Kinds.HollowFilled || shells[k].Kind == Kinds.HollowKept) && lies_on_others(tree, component, shells[k]))
                    shells[k].Kind = Kinds.None;
            return shells;
        }

        // does the shell lie on the surface of the other components, at 9 of 10 of its triangles by area? It is then the other side of a body stored with two sides,
        // and nothing is between the two. (component: the component of each triangle of mesh)
        static bool lies_on_others(DMeshAABBTree3 tree, int[] component, Shell shell)
        {
            int own = component[shell.Triangles[0]], n = Math.Min(256, shell.Triangles.Length);
            double near = 1e-6 * MeshRobustRepairLostParts.diagonal(shell.Box), all = 0, on = 0;
            tree.TriangleFilterF = t => component[t] != own;
            for (int i = 0; i < n; ++i) {
                int t = shell.Triangles[(int)((long)i * shell.Triangles.Length / n)];
                double area = tree.Mesh.GetTriArea(t);
                all += area;
                if (tree.FindNearestTriangle(tree.Mesh.GetTriCentroid(t), near) != DMesh3.InvalidID)
                    on += area;
            }
            tree.TriangleFilterF = null;
            return on > 0.9 * all;
        }

        // points halfway between a triangle of the shell and the surface of the shell opposite it, to either side, from up to 2 * Points triangles
        static List<Vector3d> halfway(DMeshAABBTree3 shell)
        {
            var points = new List<Vector3d>();
            DMesh3 m = shell.Mesh;
            int n = Math.Min(2 * Points, m.TriangleCount);
            for (int i = 0; i < n; ++i) {
                int tid = (int)((long)i * m.TriangleCount / n);      // (a submesh: its ids have no gaps)
                Vector3d c = m.GetTriCentroid(tid), normal = m.GetTriNormal(tid);
                if (normal.LengthSquared < 0.5)
                    continue;
                shell.TriangleFilterF = (t) => t != tid;
                for (int side = -1; side <= 1; side += 2) {
                    var ray = new Ray3d(c, side * normal);
                    int hit = shell.FindNearestHitTriangle(ray);
                    if (hit != DMesh3.InvalidID)
                        points.Add(c + 0.5 * MeshQueries.TriangleIntersection(m, hit, ray).RayParameter * ray.Direction);
                }
            }
            shell.TriangleFilterF = null;
            return points;
        }

        /// <summary>
        /// result with the walls of the hollow spaces of reading that it fills put back, as the input has them (a wall that is open or not clean: repaired by itself), with
        /// the bodies in them; what result has in such a hollow space goes. null if there is none, or none can be put back: a wall must lie in the solid of result and
        /// cross nothing, and the whole must be clean. Some may stay filled: see Count
        /// </summary>
        public static DMesh3 WithWalls(DMesh3 reading, DMesh3 given, DMesh3 result, bool checkSelfIntersections, Func<bool> cancelF)
        {
            Shell[] shells = judge(reading, given, result, true);
            var filled = new List<Shell>();
            foreach (Shell s in shells)
                if (s.Kind == Kinds.HollowFilled)
                    filled.Add(s);
            if (filled.Count == 0)
                return null;
            var walls = new List<DMesh3>();
            var wallOf = new Dictionary<DMesh3, int[]>();
            foreach (Shell s in filled) {
                DMesh3 wall = cancelF() ? null : closed_outward(reading, s.Triangles, cancelF);
                if (wall == null)
                    continue;
                walls.Add(wall);
                wallOf[wall] = s.Triangles;
            }
            // (a wall that a solid part of the input goes through, eg a pillar from floor to ceiling: the result without the wall's solid has lost the part)
            Dictionary<DMesh3, List<int[]>> through = parts_through(reading, walls, wallOf);
            // (all at once, else in halves: one that does not fit does not cost the others)
            DMesh3 all = null;
            var left = new List<DMesh3>();
            int tries = MaxTries;
            Action<List<DMesh3>, Func<List<DMesh3>, DMesh3>> put = null;
            put = (group, with) => {
                DMesh3 next = group.Count > 0 && tries-- > 0 ? with(group) : null;
                if (next != null) {
                    all = next;
                } else if (group.Count > 1) {
                    put(group.GetRange(0, group.Count / 2), with);
                    put(group.GetRange(group.Count / 2, group.Count - group.Count / 2), with);
                } else {
                    left.AddRange(group);
                }
            };
            Func<List<DMesh3>, DMesh3> fitted = (group) => put_back(reading, shells, all ?? result, group, checkSelfIntersections, cancelF);
            put(walls.FindAll(wall => through.ContainsKey(wall) == false), fitted);
            // (a wall that meets the surface around it in the input too, eg the bottom of a dent in the plane of the face: cut out exactly)
            if (left.Count > 0 && cancelF() == false) {
                var meets = new HashSet<int>();
                foreach (Index2i pair in MeshRepairMetrics.SelfIntersectionPairs(reading)) {
                    meets.Add(pair.a);
                    meets.Add(pair.b);
                }
                put(left.FindAll(wall => Array.Exists(wallOf[wall], meets.Contains)),
                    (group) => cut_out(reading, shells, all ?? result, group, new List<int[]>(), checkSelfIntersections, cancelF));
            }
            // (those with parts through them, if the wall alone fits: each cut out with the parts put in as solids)
            foreach (var wall in through)
                if (tries-- > 0 && fitted(new List<DMesh3> { wall.Key }) != null)
                    all = cut_out(reading, shells, all ?? result, new List<DMesh3> { wall.Key }, wall.Value, checkSelfIntersections, cancelF) ?? all;
            return cancelF() ? null : all;
        }
        const int MaxTries = 128;

        // per wall the components of m that are solid in its space (outward) and reach out of it, except a body around it. wallOf: the walls' own triangles
        static Dictionary<DMesh3, List<int[]>> parts_through(DMesh3 m, List<DMesh3> walls, Dictionary<DMesh3, int[]> wallOf)
        {
            var found = new Dictionary<DMesh3, List<int[]>>();
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var boxes = new AxisAlignedBox3d[comps.Count];
            for (int i = 0; i < boxes.Length; ++i) {
                boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in comps[i].Indices)
                    boxes[i].Contain(m.GetTriBounds(t));
            }
            var whole = new DMeshAABBTree3(m, true);
            foreach (DMesh3 wall in walls) {
                AxisAlignedBox3d box = wall.CachedBounds;
                int[] wallTriangles = System.Linq.Enumerable.ToArray(wall.TriangleIndices());
                DMeshAABBTree3 space = null;
                for (int i = 0; i < boxes.Length; ++i) {
                    if (boxes[i].Intersects(box) == false || comps[i].Indices[0] == wallOf[wall][0])
                        continue;
                    space ??= new DMeshAABBTree3(wall, true);
                    if (lies_in(space, m, comps[i].Indices))
                        continue;
                    var part = new DMeshAABBTree3(new DSubmesh3(m, comps[i].Indices).SubMesh, true);
                    // (the body around the space, which would fill it: the space is empty of it only by the wall, and the wall of m can have holes)
                    if (lies_in(part, wall, wallTriangles))
                        continue;
                    AxisAlignedBox3d common = boxes[i].Intersect(box);
                    var rnd = new Random(1);
                    List<Vector3d> points = halfway(part);
                    for (int k = 0; k < 512; ++k)
                        points.Add(common.Min + new Vector3d(rnd.NextDouble() * common.Width, rnd.NextDouble() * common.Height, rnd.NextDouble() * common.Depth));
                    // (by the majority: at a common face of the two a winding number is decided by the rounding)
                    int filled = 0, empty = 0;
                    foreach (Vector3d p in points)
                        if (common.Contains(p) && part.FastWindingNumber(p) >= 0.75 && space.FastWindingNumber(p) >= 0.75) {
                            double w = whole.FastWindingNumber(p);
                            if (w >= 0.75) ++filled;
                            if (w <= 0.25) ++empty;
                        }
                    if (filled > empty) {
                        if (found.TryGetValue(wall, out List<int[]> parts) == false)
                            found[wall] = parts = new List<int[]>();
                        parts.Add(comps[i].Indices);
                    }
                }
            }
            return found;
        }

        // the component of m as a clean closed mesh that faces outward; null if it has none
        static DMesh3 closed_outward(DMesh3 m, int[] triangles, Func<bool> cancelF)
        {
            DMesh3 part = new DSubmesh3(m, triangles).SubMesh;
            if (MeshMeasurements.VolumeArea(part, part.TriangleIndices(), part.GetVertex).x < 0)
                part.ReverseOrientation();
            if (part.IsClosed() && MeshRobustRepair.NotCleanReason(part) == "")
                return part;
            // (with its loose pieces: they are the wall where the component has a hole, which would be closed by a guess)
            return repaired(with_loose_pieces(m, triangles), cancelF);
        }

        static DMesh3 repaired(DMesh3 part, Func<bool> cancelF)
        {
            // (no wrap: it lies outside the wall. A solidify keeps it within a cell, better than no hollow space. The volume of an open wall is not known within 1 %: how
            // its holes are closed is a guess, and the result is asked again whether the space is empty)
            var repair = new MeshRobustRepair(part) { AlphaWrapFallback = false, SolidifyResolution = 48, MinVolumeIoU = 0.9, CancelF = cancelF };
            return part.TriangleCount > 0 && repair.Apply() ? repair.Mesh : null;
        }

        // the component of m and the pieces that have an edge with it, or with another such piece, in common, as loose triangles, each once: a triangle
        // modelled twice takes the place of its neighbour in the welded input, which then lies there as a piece of its own
        static DMesh3 with_loose_pieces(DMesh3 m, int[] triangles)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var pieces = new List<int[]>();
            foreach (var comp in comps.Components)
                if (comp.Indices[0] != triangles[0])
                    pieces.Add(comp.Indices);
            var soup = new DMesh3();
            var edges = new HashSet<(Vector3d, Vector3d)>();
            var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            Action<int[]> add = (tris) => {
                foreach (int t in tris) {
                    Index3i tv = m.GetTriangle(t);
                    var v = new[] { m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c) };
                    var sorted = (Vector3d[])v.Clone();
                    Array.Sort(sorted, compare);
                    if (seen.Add((sorted[0], sorted[1], sorted[2])))
                        soup.AppendTriangle(soup.AppendVertex(v[0]), soup.AppendVertex(v[1]), soup.AppendVertex(v[2]));
                    for (int i = 0; i < 3; ++i)
                        edges.Add(edge(v[i], v[(i + 1) % 3]));
                }
            };
            add(triangles);
            for (int left = -1; left != pieces.Count;) {
                left = pieces.Count;
                pieces.RemoveAll(piece => {
                    bool joins = Array.Exists(piece, t => {
                        Index3i tv = m.GetTriangle(t);
                        return edges.Contains(edge(m.GetVertex(tv.a), m.GetVertex(tv.b))) || edges.Contains(edge(m.GetVertex(tv.b), m.GetVertex(tv.c)))
                            || edges.Contains(edge(m.GetVertex(tv.c), m.GetVertex(tv.a)));
                    });
                    if (joins)
                        add(piece);
                    return joins;
                });
            }
            return soup;
        }
        static (Vector3d, Vector3d) edge(Vector3d a, Vector3d b)
        {
            return compare(a, b) <= 0 ? (a, b) : (b, a);
        }
        static int compare(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c == 0) c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        static DMesh3 put_back(DMesh3 reading, Shell[] shells, DMesh3 result, List<DMesh3> walls, bool checkSelfIntersections, Func<bool> cancelF)
        {
            if (walls.Count == 0 || cancelF())
                return null;
            DMesh3 inner = joined(walls);
            var tree = new DMeshAABBTree3(inner, true);
            tree.FastWindingNumber(Vector3d.Zero);
            var outer = new DMesh3(result);
            var comps = new MeshConnectedComponents(outer);
            comps.FindConnectedT();
            foreach (var comp in comps.Components)
                if (lies_in(tree, outer, comp.Indices))
                    foreach (int t in comp.Indices)
                        outer.RemoveTriangle(t);
            List<DMesh3> bodies = contents(tree, reading, shells, Kinds.Apart, cancelF), hollows = contents(tree, reading, shells, Kinds.HollowKept, cancelF);
            if (bodies == null || hollows == null)
                return null;
            // (a wall that is not in the solid of outer is an inside-out part, or crosses it: not clean)
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            foreach (DMesh3 body in bodies)
                MeshEditor.Append(outer, body);
            foreach (DMesh3 hollow in hollows) {
                hollow.ReverseOrientation();
                MeshEditor.Append(outer, hollow);
            }
            var whole = new DMesh3(outer, true);
            return MeshRobustRepair.NotCleanReason(whole, checkSelfIntersections) == "" ? whole : null;
        }

        // result without the solids of the walls, but with the bodies in them and the parts (components of reading) that go through them, by an exact boolean; null
        // if that is not clean
        static DMesh3 cut_out(DMesh3 reading, Shell[] shells, DMesh3 result, List<DMesh3> walls, List<int[]> parts, bool checkSelfIntersections, Func<bool> cancelF)
        {
            if (walls.Count == 0 || cancelF())
                return null;
            DMesh3 inner = joined(walls);
            var tree = new DMeshAABBTree3(inner, true);
            tree.FastWindingNumber(Vector3d.Zero);
            List<DMesh3> bodies = contents(tree, reading, shells, Kinds.Apart, cancelF), hollows = contents(tree, reading, shells, Kinds.HollowKept, cancelF);
            if (bodies == null || hollows == null)
                return null;
            foreach (int[] part in parts) {
                DMesh3 body = closed_outward(reading, part, cancelF);
                if (body == null)
                    return null;
                bodies.Add(body);
            }
            var cut = new ExactMeshBoolean(new[] { result, inner, joined(bodies), joined(hollows) }, w => ((w[0] > 0 && w[1] <= 0) || w[2] > 0) && w[3] <= 0) { SafeRounding = true };
            return cut.Compute() && cut.Result.TriangleCount > 0 && MeshRobustRepair.NotCleanReason(cut.Result, checkSelfIntersections) == "" ? cut.Result : null;
        }

        static DMesh3 joined(List<DMesh3> parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 part in parts)
                MeshEditor.Append(m, part);
            return m;
        }

        // the shells of the kind in the walls (tree): the bodies (Apart), or the walls of the hollow spaces that the result had and that went with it (HollowKept),
        // outward; null if one cannot be closed
        static List<DMesh3> contents(DMeshAABBTree3 tree, DMesh3 reading, Shell[] shells, Kinds kind, Func<bool> cancelF)
        {
            var bodies = new List<DMesh3>();
            foreach (Shell s in shells) {
                if (s.Kind != kind || lies_in(tree, reading, s.Triangles) == false)
                    continue;
                DMesh3 body = closed_outward(reading, s.Triangles, cancelF);
                if (body == null)
                    return null;
                bodies.Add(body);
            }
            return bodies;
        }

        // do the triangles lie in the solid of tree, or on its surface? At up to 256 of their centres, all of them: a part that reaches out is none of its contents
        static bool lies_in(DMeshAABBTree3 tree, DMesh3 m, int[] triangles)
        {
            int n = Math.Min(256, triangles.Length);
            double near = 1e-6 * MeshRobustRepairLostParts.diagonal(tree.Bounds);
            for (int i = 0; i < n; ++i) {
                Vector3d c = m.GetTriCentroid(triangles[(int)((long)i * triangles.Length / n)]);
                if (Math.Abs(tree.FastWindingNumber(c)) >= 0.75)
                    continue;
                tree.FindNearestTriangle(c, out double dsq);
                if (Math.Sqrt(dsq) > near)
                    return false;
            }
            return true;
        }

        // the components whose box lies in that of another (of the larger diagonal first, at most MaxShells); a sweep along x over the boxes by their minimum
        static List<int> inside_another(AxisAlignedBox3d[] boxes)
        {
            int n = boxes.Length;
            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            // (at equal minimum the wider box first, so that every box that may contain another comes before it, or shares its minimum and maximum)
            Array.Sort(order, (a, b) => {
                int c = boxes[a].Min.x.CompareTo(boxes[b].Min.x);
                if (c == 0) c = boxes[b].Max.x.CompareTo(boxes[a].Max.x);
                return c != 0 ? c : a.CompareTo(b);
            });
            var found = new List<int>();
            var active = new List<int>();
            for (int i = 0; i < n; ++i) {
                AxisAlignedBox3d b = boxes[order[i]];
                active.RemoveAll(o => boxes[o].Max.x < b.Min.x);
                if (b.Volume > 0 && active.Exists(o => boxes[o].Contains(b)))
                    found.Add(order[i]);
                active.Add(order[i]);
            }
            found.Sort((a, b) => {
                int c = MeshRobustRepairLostParts.diagonal(boxes[b]).CompareTo(MeshRobustRepairLostParts.diagonal(boxes[a]));
                return c != 0 ? c : a.CompareTo(b);
            });
            if (found.Count > MaxShells)
                found.RemoveRange(MaxShells, found.Count - MaxShells);
            return found;
        }
    }
}
