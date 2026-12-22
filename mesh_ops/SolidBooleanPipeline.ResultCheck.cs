using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// The check of a result against the inputs as given, by sample points (#1786): which share of the solid that the operation on the inputs should give is on the wrong
        /// side in the result. It decides the mark of RepairOnRefusal, because a repair that reads its input wrongly cannot see that in its own volume comparison.
        /// </summary>
        internal sealed class ResultCheck
        {
            /// <summary> the points in the solid that the operation should give, and the points where the result differs from it (missing and added) </summary>
            public int Solid, Wrong;
            /// <summary> the operation gives nothing because the boxes of the inputs have no common volume: no point is needed to know that </summary>
            public bool NothingByBoxes;
            /// <summary>
            /// Wrong / Solid; 1 if points differ and none is in the solid that should be. NaN (not measured) if no point is in either: the solid is empty or too thin for
            /// the samples, and the two cannot be told apart
            /// </summary>
            public double Share { get { return Solid > 0 ? (double)Wrong / Solid : Wrong > 0 ? 1 : NothingByBoxes ? 0 : double.NaN; } }

            // the samples of the first round (each further round doubles their number) and the most in all; the limit of the interval of the share (Wilson, 3 sigma)
            internal const int FirstSamples = 4096, MaxSamples = 1 << 16;
            const double Z = 3;

            /// <summary> whether an error above maxShare was found or cannot be excluded although points differ </summary>
            public bool Exceeds(double maxShare)
            {
                return Wrong > 0 && (Share > maxShare || Upper() > maxShare);
            }

            /// <summary>
            /// whether the points say anything: an error was seen, or enough points are in the solid to exclude one above maxShare. Not where the solid is empty or so thin that
            /// it got too few of them
            /// </summary>
            public bool Decides(double maxShare)
            {
                return Wrong > 0 || NothingByBoxes || Upper() <= maxShare;
            }

            // the ends of the Wilson interval of the share
            double Upper() { return Bound(1); }
            double Lower() { return Bound(-1); }
            double Bound(int sign)
            {
                if (Solid == 0)
                    return 1;
                double n = Solid, p = Math.Min(1, Wrong / n), z2 = Z * Z;
                return (p + z2 / (2 * n) + sign * Z * Math.Sqrt(p * (1 - p) / n + z2 / (4 * n * n))) / (1 + z2 / n);
            }

            /// <summary> null if it was cancelled or if the inputs have no triangle </summary>
            /// <summary> the parts of the inputs as given that the result lost: a solid that is missing, or a hollow space that is filled, however small it is (see LostPartsOf) </summary>
            public int LostParts;

            public static ResultCheck Run(List<DMesh3> given, ExactMeshBoolean.Operations op, DMesh3 result, double maxShare, CancellationToken cancel, bool serial = false)
            {
                var check = new ResultCheck();
                var inputs = new List<Func<Vector3d, bool>>();
                var read = new List<DMesh3>();
                var windings = new List<Func<Vector3d, double>>();
                var boxes = new List<AxisAlignedBox3d>();
                for (int i = 0; i < given.Count; ++i) {
                    DMesh3 m = Reading(given[i]);
                    Func<Vector3d, double> w = Winding(m);
                    read.Add(m);
                    windings.Add(w);
                    inputs.Add(p => Math.Abs(w(p)) >= 0.5);
                    // (a tool of a Difference has no part of the solid outside the first input)
                    if (op != ExactMeshBoolean.Operations.Difference || i == 0)
                        AddBoxes(m, boxes);
                }
                if (op == ExactMeshBoolean.Operations.Intersection) {
                    // (the solid lies in the box of every input)
                    AxisAlignedBox3d common = MeshRepairMetrics.TriangleBounds(given[0]);
                    for (int i = 1; i < given.Count; ++i)
                        common = common.Intersect(MeshRepairMetrics.TriangleBounds(given[i]));
                    boxes.Clear();
                    if (common.Volume > 0)
                        boxes.Add(common);
                    else
                        check.NothingByBoxes = true;
                }
                if (result.TriangleCount > 0)
                    AddBoxes(result, boxes);
                if (boxes.Count == 0)
                    return check;
                Func<Vector3d, bool> resultInside = Inside(result);
                Func<Vector3d, bool> expected = p => Expected(inputs, op, p);
                var region = new MeshRepairMetrics.SampleRegion(boxes, true);
                var rnd = new Random(1);
                for (int done = 0, count = FirstSamples; done < MaxSamples; done += count, count = done) {
                    if (cancel.IsCancellationRequested)
                        return null;
                    var pts = new Vector3d[count];
                    for (int k = 0; k < count; ++k)
                        pts[k] = region.Next(rnd);
                    var cls = new byte[count];
                    gParallel.BlockStartEnd(0, count - 1, (start, end) => {
                        for (int k = start; k <= end; ++k)
                            cls[k] = (byte)((expected(pts[k]) ? 1 : 0) | (resultInside(pts[k]) ? 2 : 0));
                    }, 256, serial);
                    foreach (byte c in cls) {
                        check.Solid += c & 1;
                        check.Wrong += c == 1 || c == 2 ? 1 : 0;
                    }
                    // (no point in the solid yet says nothing, unless the result has points there: then all of it is wrong)
                    if (check.Solid + check.Wrong > 0 && (check.Upper() <= maxShare || check.Lower() > maxShare))
                        break;
                }
                check.LostParts = LostPartsOf(read, windings, inputs, op, resultInside, cancel, serial);
                return check.LostParts < 0 ? null : check;
            }

            static bool Expected(List<Func<Vector3d, bool>> inputs, ExactMeshBoolean.Operations op, Vector3d p)
            {
                bool first = inputs[0](p);
                if (op == ExactMeshBoolean.Operations.Union) {
                    for (int i = 1; i < inputs.Count && !first; ++i)
                        first = inputs[i](p);
                    return first;
                }
                for (int i = 1; i < inputs.Count && first; ++i)
                    first = inputs[i](p) == (op == ExactMeshBoolean.Operations.Intersection);
                return first;
            }

            // The share of the whole solid does not show a small part that is gone or a small hollow space that is filled, and a cut opens it. So every part of the inputs is looked at by itself:
            // of the points where the part decides whether the operation gives solid (with it and without it the answer differs), more than half are wrong in the result. A part inside other
            // solid material, or cut away, decides nothing. Dust, a part of which the rounding may move all vertices to one point, is left out. Returns -1 if it was cancelled
            internal const int PartSamples = 64, PartSampleBudget = 1 << 18;
            static int LostPartsOf(List<DMesh3> read, List<Func<Vector3d, double>> windings, List<Func<Vector3d, bool>> inputs, ExactMeshBoolean.Operations op, Func<Vector3d, bool> resultInside,
                CancellationToken cancel, bool serial)
            {
                var parts = new List<(int input, Group group)>();
                double dust = 2 * PartDust * ExtentOf(read);
                for (int i = 0; i < read.Count; ++i)
                    foreach (Group g in Groups(read[i], true))
                        if (g.Box.DiagonalLength > dust)
                            parts.Add((i, g));
                if (parts.Count == 0)
                    return 0;
                int samples = Math.Max(8, Math.Min(PartSamples, PartSampleBudget / parts.Count));
                var lost = new bool[parts.Count];
                gParallel.BlockStartEnd(0, parts.Count - 1, (start, end) => {
                    for (int k = start; k <= end && !cancel.IsCancellationRequested; ++k)
                        lost[k] = IsLost(read[parts[k].input], parts[k].input, parts[k].group, k, samples, windings, inputs, op, resultInside);
                }, 1, serial);
                if (cancel.IsCancellationRequested)
                    return -1;
                // (a group whose own parts are lost is not counted once more)
                var seen = new HashSet<List<int>>();
                int count = 0;
                for (int pass = 0; pass < 2; ++pass)
                    for (int k = 0; k < lost.Length; ++k)
                        if (lost[k] && pass == (parts[k].group.Parts.Count == 1 ? 0 : 1) && !parts[k].group.Parts.Exists(p => seen.Contains(p))) {
                            count++;
                            seen.UnionWith(parts[k].group.Parts);
                        }
                return count;
            }

            // (a part's diagonal that is dust, as a share of the inputs' extent: the default bound of the rounding)
            const double PartDust = 1e-5;

            static bool IsLost(DMesh3 m, int input, Group g, int seed, int samples, List<Func<Vector3d, double>> windings, List<Func<Vector3d, bool>> inputs, ExactMeshBoolean.Operations op,
                Func<Vector3d, bool> resultInside)
            {
                var tris = new List<int>();
                foreach (List<int> p in g.Parts)
                    tris.AddRange(p);
                var rnd = new Random(seed);
                var pts = new Vector3d[samples];
                var bad = new bool[samples];
                bool any = false;
                for (int k = 0; k < samples; ++k) {
                    // (half of them between two points of its surface: a thin part across its box gets points inside too)
                    if ((k & 1) == 0) {
                        Vector3d a = surfacePoint(m, tris, rnd), b = surfacePoint(m, tris, rnd);
                        pts[k] = a + rnd.NextDouble() * (b - a);
                    } else {
                        Vector3d d = g.Box.Diagonal;
                        pts[k] = g.Box.Min + new Vector3d(d.x * rnd.NextDouble(), d.y * rnd.NextDouble(), d.z * rnd.NextDouble());
                    }
                    bad[k] = Expected(inputs, op, pts[k]) != resultInside(pts[k]);
                    any |= bad[k];
                }
                if (!any)
                    return false;
                Func<Vector3d, double> own = Winding(tris.Count == m.TriangleCount ? m : new DSubmesh3(m, tris).SubMesh);
                var without = new List<Func<Vector3d, bool>>(inputs);
                without[input] = p => Math.Abs(windings[input](p) - own(p)) >= 0.5;
                int body = 0, decides = 0, wrong = 0;
                // (in it: where its winding number is close to a whole number. Near an opening, and at an open sheet, nobody can say)
                Func<double, bool> inside = w => Math.Abs(w) >= 0.5 && Math.Abs(w - Math.Round(w)) <= 0.15;
                for (int k = 0; k < samples; ++k) {
                    if (!inside(own(pts[k])))
                        continue;
                    body++;
                    if (Expected(inputs, op, pts[k]) != Expected(without, op, pts[k])) {
                        decides++;
                        wrong += bad[k] ? 1 : 0;
                    }
                }
                // (one point alone: a part that is almost hidden, whose visible rest is as small as a repair may move a surface)
                // (and where open sheets meet or bend, a wedge between them looks like a body; the solid of a group whose parts are open by themselves fills more of it)
                return wrong >= 2 && 2 * wrong > decides && (g.Parts.Count == 1 ? 16 : 4) * body >= samples;
            }

            static Vector3d surfacePoint(DMesh3 m, List<int> tris, Random rnd)
            {
                Index3i v = m.GetTriangle(tris[rnd.Next(tris.Count)]);
                double a = rnd.NextDouble(), b = rnd.NextDouble();
                if (a + b > 1) {
                    a = 1 - a;
                    b = 1 - b;
                }
                Vector3d o = m.GetVertex(v.a);
                return o + a * (m.GetVertex(v.b) - o) + b * (m.GetVertex(v.c) - o);
            }

            // inside: a winding number that is not 0 (rounded), so an inside-out part counts as the solid it encloses, and a cavity inside a part with the other orientation is outside
            static Func<Vector3d, bool> Inside(DMesh3 m)
            {
                Func<Vector3d, double> w = Winding(m);
                return p => Math.Abs(w(p)) >= 0.5;
            }

            static Func<Vector3d, double> Winding(DMesh3 m)
            {
                if (m.TriangleCount == 0)
                    return p => 0;
                var tree = new DMeshAABBTree3(m, true);
                // (the sum over the open boundaries of the boxes, not the approximation of FastWindingNumber: it is exact and took a fifth of the time on real files)
                tree.WindingNumber(Vector3d.Zero);          // (builds its cache, before the parallel queries)
                return p => tree.WindingNumber(p);
            }

            // the boxes that the samples come from: one for each part, so that a small part far from the others gets its points too. The parts are taken by position. Parts
            // that are open by themselves (the pieces of a surface whose corners do not match) enclose something only together: those whose boxes meet share one box. Fewer
            // than four triangles enclose nothing and get no box, so loose triangles take no points from the solids. They look for each other a little farther (LooseReach of their size), because
            // the faces of one solid may not touch
            internal static void AddBoxes(DMesh3 m, List<AxisAlignedBox3d> boxes)
            {
                foreach (Group g in Groups(m, false))
                    boxes.Add(g.Box);
            }

            // singles: with the open parts of a group by themselves too (a leaf that is almost closed, among hundreds that meet)
            internal static List<Group> Groups(DMesh3 m, bool singles)
            {
                int[] vid = Weld(m);
                List<Group> open = new List<Group>(), groups = new List<Group>();
                foreach (List<int> part in Parts(m, vid)) {
                    var g = new Group { Box = AxisAlignedBox3d.Empty, Triangles = part.Count, Parts = new List<List<int>> { part } };
                    var odd = new HashSet<Index2i>();
                    foreach (int t in part) {
                        g.Box.Contain(m.GetTriBounds(t));
                        for (int e = 0; e < 3; ++e) {
                            Index2i k = edgeOf(m, vid, 3 * t + e);
                            if (k.a != k.b && !odd.Remove(k))
                                odd.Add(k);
                        }
                    }
                    double size = g.Box.DiagonalLength;
                    g.Box.Expand(0.01 * size);
                    g.Reach = g.Box;
                    if (g.Triangles < 4)
                        g.Reach.Expand(LooseReach * size);
                    if (odd.Count > 0)
                        open.Add(g);
                    else if (g.Triangles >= 4)
                        groups.Add(g);
                }
                if (singles)
                    foreach (Group g in open)
                        if (g.Triangles >= 4)
                            groups.Add(new Group { Box = g.Box, Triangles = g.Triangles, Parts = g.Parts });
                foreach (Group g in Merged(open, MaxBoxTests))
                    if (g.Triangles >= 4 && !(singles && g.Parts.Count == 1))
                        groups.Add(g);
                return groups;
            }

            internal sealed class Group
            {
                public AxisAlignedBox3d Box, Reach;      // (Reach: meets others; Box: gets the samples)
                public int Triangles;
                public List<List<int>> Parts = new List<List<int>>();
            }

            // the boxes that meet joined into one. After maxTests tests the rest is taken as one group
            internal const double LooseReach = 0.25;
            internal const long MaxBoxTests = 20000000;
            internal static List<Group> Merged(List<Group> groups, long maxTests)
            {
                // (a pass can leave groups that meet: a box that has grown can meet one that was tested or done before)
                for (int before = int.MaxValue; groups.Count < before && maxTests > 0 || before == int.MaxValue; ) {
                    before = groups.Count;
                    groups = MergedOnce(groups, ref maxTests);
                }
                return groups;
            }

            // one pass along x: a group that ends before the next box begins is done
            static List<Group> MergedOnce(List<Group> groups, ref long maxTests)
            {
                var order = new List<Group>(groups);
                order.Sort((a, b) => a.Reach.Min.CompareTo(b.Reach.Min));
                var done = new List<Group>();
                var active = new List<Group>();
                foreach (Group next in order) {
                    var g = new Group { Box = next.Box, Reach = next.Reach, Triangles = next.Triangles, Parts = new List<List<int>>(next.Parts) };
                    int kept = 0;
                    for (int i = 0; i < active.Count; ++i) {
                        Group h = active[i];
                        if (maxTests-- <= 0 || h.Reach.Intersects(g.Reach)) {
                            g.Box.Contain(h.Box);
                            g.Reach.Contain(h.Reach);
                            g.Triangles += h.Triangles;
                            g.Parts.AddRange(h.Parts);
                        } else if (h.Reach.Max.x < next.Reach.Min.x)
                            done.Add(h);
                        else
                            active[kept++] = h;
                    }
                    active.RemoveRange(kept, active.Count - kept);
                    active.Add(g);
                }
                done.AddRange(active);
                return done;
            }

            static int find(int[] root, int i)
            {
                while (root[i] != i)
                    i = root[i] = root[root[i]];
                return i;
            }

            // for every vertex the number of its position (-0 is 0)
            static int[] Weld(DMesh3 m)
            {
                var id = new Dictionary<Vector3d, int>();
                var vid = new int[m.MaxVertexID];
                var zero = new Vector3d(0.0, 0.0, 0.0);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v) + zero;
                    int k;
                    if (!id.TryGetValue(p, out k))
                        id[p] = k = id.Count;
                    vid[v] = k;
                }
                return vid;
            }

            // the triangles connected over common edges, by position (so a triangle soup has the parts of the same mesh with shared vertices), in the order of their first triangle
            static List<List<int>> Parts(DMesh3 m, int[] vid)
            {
                var root = new int[m.MaxTriangleID];
                for (int t = 0; t < root.Length; ++t)
                    root[t] = t;
                var first = new Dictionary<Index2i, int>();
                foreach (int t in m.TriangleIndices())
                    for (int e = 0; e < 3; ++e) {
                        Index2i k = edgeOf(m, vid, 3 * t + e);
                        int u;
                        if (k.a == k.b)
                            continue;
                        if (!first.TryGetValue(k, out u))
                            first[k] = t;
                        else
                            root[find(root, t)] = find(root, u);
                    }
                var at = new Dictionary<int, int>();
                var parts = new List<List<int>>();
                foreach (int t in m.TriangleIndices()) {
                    int r = find(root, t), p;
                    if (!at.TryGetValue(r, out p)) {
                        at[r] = p = parts.Count;
                        parts.Add(new List<int>());
                    }
                    parts[p].Add(t);
                }
                return parts;
            }

            /// <summary> the parts of a mesh by position, oriented as Reading does: the box and the volume (without sign) of each </summary>
            internal static List<(AxisAlignedBox3d box, double volume, int triangles)> PartsOf(DMesh3 mesh)
            {
                DMesh3 m = Reading(mesh);
                var result = new List<(AxisAlignedBox3d, double, int)>();
                foreach (List<int> part in Parts(m, Weld(m))) {
                    var box = AxisAlignedBox3d.Empty;
                    foreach (int t in part)
                        box.Contain(m.GetTriBounds(t));
                    // (from the centre of the part, not from the origin: a small part far away, or one with a hole)
                    Vector3d c = box.Center;
                    double volume = 0;
                    foreach (int t in part) {
                        Index3i v = m.GetTriangle(t);
                        volume += (m.GetVertex(v.a) - c).Dot((m.GetVertex(v.b) - c).Cross(m.GetVertex(v.c) - c)) / 6;
                    }
                    result.Add((box, Math.Abs(volume), part.Count));
                }
                return result;
            }

            /// <summary>
            /// The input as it is read: the mesh itself, or a copy where a patch (triangles connected over edges with two triangles, by position, so a triangle soup too) runs such an edge twice in the
            /// same direction. The winding number of such a patch means nothing, so it is oriented consistently, in the orientation that most of its area has. All other patches keep the orientation
            /// that the file gives them. (Not the oriented copy of MeshRobustRepair: the check must not share the reading of the repair that it checks)
            /// </summary>
            internal static DMesh3 Reading(DMesh3 m)
            {
                int[] vid = Weld(m);
                // the sides (triangle * 3 + corner) at an edge; -1: more than two
                var at = new Dictionary<Index2i, Index2i>();
                foreach (int t in m.TriangleIndices())
                    for (int e = 0; e < 3; ++e) {
                        Index2i k = edgeOf(m, vid, 3 * t + e), sides;
                        if (k.a == k.b)
                            continue;
                        if (!at.TryGetValue(k, out sides))
                            at[k] = new Index2i(3 * t + e, -1);
                        else
                            at[k] = sides.a >= 0 && sides.b < 0 ? new Index2i(sides.a, 3 * t + e) : new Index2i(-1, -1);
                    }
                var flip = new bool[m.MaxTriangleID];
                var seen = new bool[m.MaxTriangleID];
                var patch = new List<int>();
                DMesh3 read = null;
                foreach (int t0 in m.TriangleIndices()) {
                    if (seen[t0])
                        continue;
                    patch.Clear();
                    patch.Add(t0);
                    seen[t0] = true;
                    double kept = 0, turned = 0;
                    for (int i = 0; i < patch.Count; ++i) {
                        int t = patch[i];
                        if (flip[t])
                            turned += m.GetTriArea(t);
                        else
                            kept += m.GetTriArea(t);
                        for (int e = 0; e < 3; ++e) {
                            Index2i k = edgeOf(m, vid, 3 * t + e), sides;
                            if (k.a == k.b || !at.TryGetValue(k, out sides) || sides.b < 0)
                                continue;
                            int other = sides.a == 3 * t + e ? sides.b : sides.a, u = other / 3;
                            if (seen[u])
                                continue;
                            seen[u] = true;
                            flip[u] = flip[t] ^ (startOf(m, vid, 3 * t + e) == startOf(m, vid, other));
                            patch.Add(u);
                        }
                    }
                    bool most = turned > kept;
                    foreach (int t in patch)
                        if (flip[t] != most) {
                            read = read ?? new DMesh3(m);
                            read.ReverseTriOrientation(t);
                        }
                }
                return read ?? m;
            }

            static int startOf(DMesh3 m, int[] vid, int side) { return vid[m.GetTriangle(side / 3)[side % 3]]; }

            static Index2i edgeOf(DMesh3 m, int[] vid, int side)
            {
                Index3i t = m.GetTriangle(side / 3);
                int a = vid[t[side % 3]], b = vid[t[(side % 3 + 1) % 3]];
                return new Index2i(Math.Min(a, b), Math.Max(a, b));
            }
        }
    }
}
