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
            public static ResultCheck Run(List<DMesh3> given, ExactMeshBoolean.Operations op, DMesh3 result, double maxShare, CancellationToken cancel, bool serial = false)
            {
                var check = new ResultCheck();
                var inputs = new List<Func<Vector3d, bool>>();
                var boxes = new List<AxisAlignedBox3d>();
                for (int i = 0; i < given.Count; ++i) {
                    DMesh3 m = Reading(given[i]);
                    inputs.Add(Inside(m));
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
                Func<Vector3d, bool> expected = p => {
                    bool first = inputs[0](p);
                    if (op == ExactMeshBoolean.Operations.Union) {
                        for (int i = 1; i < inputs.Count && !first; ++i)
                            first = inputs[i](p);
                        return first;
                    }
                    for (int i = 1; i < inputs.Count && first; ++i)
                        first = inputs[i](p) == (op == ExactMeshBoolean.Operations.Intersection);
                    return first;
                };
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
                    if ((OldBoxes || check.Solid + check.Wrong > 0) && (check.Upper() <= maxShare || check.Lower() > maxShare))
                        break;
                }
                return check;
            }

            // inside: a winding number that is not 0 (rounded), so an inside-out part counts as the solid it encloses, and a cavity inside a part with the other orientation is outside
            static Func<Vector3d, bool> Inside(DMesh3 m)
            {
                if (m.TriangleCount == 0)
                    return p => false;
                var tree = new DMeshAABBTree3(m, true);
                // (the sum over the open boundaries of the boxes, not the approximation of FastWindingNumber: it is exact and took a fifth of the time on real files)
                tree.WindingNumber(Vector3d.Zero);          // (builds its cache, before the parallel queries)
                return p => Math.Abs(tree.WindingNumber(p)) >= 0.5;
            }

            // the boxes that the samples come from: one for each part, so that a small part far from the others gets its points too. The parts are taken by position. Parts
            // that are open by themselves (the pieces of a surface whose corners do not match) enclose something only together: those whose boxes meet share one box
            // RUN BRANCH ONLY: the boxes and the stop of head b9a3053c, to count how often its fault occurs in real files
            [ThreadStatic] internal static bool OldBoxes;
            static void AddBoxes(DMesh3 m, List<AxisAlignedBox3d> boxes)
            {
                if (OldBoxes) {
                    foreach (List<int> comp in MeshRoundingRepair.connected_components(m)) {
                        var b = AxisAlignedBox3d.Empty;
                        foreach (int t in comp)
                            b.Contain(m.GetTriBounds(t));
                        b.Expand(0.01 * b.DiagonalLength);
                        boxes.Add(b);
                    }
                    return;
                }
                int[] vid = Weld(m);
                var open = new List<AxisAlignedBox3d>();
                foreach (List<int> part in Parts(m, vid)) {
                    var box = AxisAlignedBox3d.Empty;
                    var odd = new HashSet<Index2i>();
                    foreach (int t in part) {
                        box.Contain(m.GetTriBounds(t));
                        for (int e = 0; e < 3; ++e) {
                            Index2i k = edgeOf(m, vid, 3 * t + e);
                            if (k.a != k.b && !odd.Remove(k))
                                odd.Add(k);
                        }
                    }
                    box.Expand(0.01 * box.DiagonalLength);
                    (odd.Count == 0 ? boxes : open).Add(box);
                }
                boxes.AddRange(Merged(open));
            }

            // the boxes that meet joined into one, group by group; more than MaxOpenParts are taken as one group
            internal const int MaxOpenParts = 2048;
            static List<AxisAlignedBox3d> Merged(List<AxisAlignedBox3d> boxes)
            {
                var root = new int[boxes.Count];
                bool all = boxes.Count > MaxOpenParts;
                for (int i = 0; i < root.Length; ++i)
                    root[i] = all ? 0 : i;
                for (int i = 0; i < root.Length && !all; ++i)
                    for (int j = 0; j < i; ++j)
                        if (boxes[i].Intersects(boxes[j]))
                            root[find(root, i)] = find(root, j);
                var merged = new Dictionary<int, int>();
                var result = new List<AxisAlignedBox3d>();
                for (int i = 0; i < root.Length; ++i) {
                    int r = find(root, i), at;
                    if (!merged.TryGetValue(r, out at)) {
                        merged[r] = result.Count;
                        result.Add(boxes[i]);
                    } else {
                        AxisAlignedBox3d b = result[at];
                        b.Contain(boxes[i]);
                        result[at] = b;
                    }
                }
                return result;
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
