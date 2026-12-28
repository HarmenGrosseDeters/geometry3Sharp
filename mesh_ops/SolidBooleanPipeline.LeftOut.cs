using System;
using System.Linq;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary> A connected piece of surface of an input that the mesh used in its place does not have, neither as surface nor inside its solid (SolidBooleanReport.LeftOutParts) </summary>
    public sealed class SolidBooleanLeftOutPart
    {
        /// <summary> index of the input </summary>
        public int Index;
        /// <summary> the first of its triangles in the input as given (its id), and how many there are </summary>
        public int FirstTriangle, Triangles;
        /// <summary> the area of these triangles, and its share of the input's area. A sheet stored with both sides counts twice in both </summary>
        public double Area, AreaShare;
        /// <summary> the box around them </summary>
        public AxisAlignedBox3d Bounds;
    }

    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// What the mesh that the boolean used in place of an input lacks and what it added (#1786). A closed mesh can hold no open sheet, so a repair leaves it out, and a sheet stored with both
        /// sides cancels in every boolean. Whether that matters nobody can say from the sheet alone, but it can enclose no more than its convex hull, with the surface that it lies on no more than its area times its distance, and as a lid over a pit what lies between it and the bottom. Likewise the repair has to close
        /// an opening somehow, and the missing surface may have been flat or curved: a half ball over a round opening of area A and width d has the volume A d / 3. Where another input has no solid,
        /// neither can change an Intersection or what a tool cuts away.
        /// </summary>
        internal sealed partial class CopyDifference
        {
            /// <summary> a piece of space that the difference can be worth: at most Volume, inside Box </summary>
            internal struct Reach
            {
                public AxisAlignedBox3d Box;
                public double Volume;
                /// <summary> the pieces it is made of, each worth at most its Volume (null: not known) </summary>
                public List<Reach> Layers;
                /// <summary> Divided: points on the cut </summary>
                public List<Vector3d> Cut;
            }

            public readonly List<SolidBooleanLeftOutPart> Parts = new List<SolidBooleanLeftOutPart>();
            public readonly List<Reach> LeftOut = new List<Reach>(), Openings = new List<Reach>();
            /// <summary> closed spaces of the input that the copy divides, each worth the smaller part (MeshRobustRepair.Losses.DividedSpace) </summary>
            public readonly List<Reach> Divided = new List<Reach>();
            /// <summary> the share of the copy's area that is farther than AddedDistance from the input </summary>
            public double AddedShare;

            // surface farther than this from the copy is not in it, as a share of the input's diagonal: twice what the rounding may move a vertex. A grid or a wrap makes a new surface near the old one
            internal const double LostDistance = 2e-5, LostDistanceNewSurface = 0.02;
            // surface of the copy is added from here on (MeshRobustRepair.AddedSurfaceTolerance)
            const double AddedDistance = MeshRobustRepair.AddedSurfaceTolerance;
            // boxes grown by this share of their size that meet belong together: walls stored one by one can enclose a room
            const double Together = 1e-3;
            // a triangle with more than this share of its samples lost is looked at: a lid can lie on the rim of its pit with most of its area
            const double PartLost = 0.02;
            const long MaxPairs = 1 << 24;

            /// <summary> null if cancel. newSurface: the copy comes from a grid or a wrap. cancelled: it is the input without the triangles that cancel, of which folded (null: none) have no equal one,
            /// and without the bodies that are inside out in the open (insideOut). result: what is in it is not left out (null: not asked) </summary>
            public static CopyDifference Find(DMesh3 given, DMesh3 copy, bool newSurface, Func<bool> cancel, bool cancelled = false, List<int> folded = null, HashSet<int> insideOut = null, DMesh3 result = null)
            {
                var d = new CopyDifference();
                double size = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
                // (the added surface is measured against the copy as it is)
                DMesh3 whole = copy;
                if (cancelled == false)
                    copy = WithoutFolds(copy, size, cancel);
                if (copy == null)
                    return null;
                var lostAt = new Dictionary<int, Vector3d>();
                List<int> lost = FarFrom(given, copy, (newSurface ? LostDistanceNewSurface : LostDistance) * size, cancel, out _, PartLost, lostAt);
                if (lost == null)
                    return null;
                if (lost.Count > 0) {
                    var solid = copy.TriangleCount > 0 ? new ResultCheck.WindingNumber(copy) : null;
                    var outside = new bool[lost.Count];
                    var asked = new Vector3d[lost.Count];
                    double lostArea = lost.Sum(t => given.GetTriArea(t));
                    DMeshAABBTree3 surface = copy.TriangleCount > 0 ? new DMeshAABBTree3(copy, true) : null;
                    double far = (newSurface ? LostDistanceNewSurface : LostDistance) * size;
                    gParallel.ForEach(Interval1i.Range(lost.Count), k => {
                        if (cancel())
                            return;
                        asked[k] = lostAt[lost[k]];
                        outside[k] = solid == null || Math.Abs(solid.At(asked[k])) < 0.5;
                        if (outside[k])
                            return;
                        // (a lid can reach into the walls of its pit, so that one triangle has samples in the solid and others over the pit)
                        int dim = (int)Math.Ceiling(ShutSamples * Math.Sqrt(given.GetTriArea(lost[k]) / lostArea));
                        dim = Math.Min(Math.Max(dim, lost.Count <= 4096 ? 4 : 1), ShutSamples);
                        if (dim == 1)
                            return;      // (one of many: its neighbours are asked)
                        var samples = new Vector3d[dim * dim];
                        Index3i v = given.GetTriangle(lost[k]);
                        MeshRobustRepairLostArea.Samples(given.GetVertex(v.a), given.GetVertex(v.b), given.GetVertex(v.c), dim, samples, 0);
                        foreach (Vector3d c in samples) {
                            if (surface.FindNearestTriangle(c, far) != DMesh3.InvalidID || Math.Abs(solid.At(c)) >= 0.5)
                                continue;
                            asked[k] = c;
                            outside[k] = true;
                            return;
                        }
                    });
                    for (int k = 0; k < lost.Count; ++k)
                        lostAt[lost[k]] = asked[k];
                    if (cancel())
                        return null;
                    // (ByNesting can keep one of two copies, eg of a box. The other modes keep none, and the surface of the result can be that of another input)
                    // (a sheet of two layers in the result is no solid)
                    DMesh3 solids = result == null ? null : WithoutFolds(result, size, cancel);
                    List<int> notShown = solids == null || solids.TriangleCount == 0 ? null : FarFrom(given, solids, LostDistance * size, cancel, out _, PartLost);
                    if (cancel())
                        return null;
                    HashSet<int> missing = notShown == null ? null : new HashSet<int>(notShown);
                    var gone = new List<int>();
                    for (int k = 0; k < lost.Count; ++k)
                        if (outside[k] && (missing == null || missing.Contains(lost[k])))
                            gone.Add(lost[k]);
                    if (d.AddLeftOut(given, gone, lostAt, copy, cancelled, folded, insideOut, cancel) == false)
                        return null;
                }
                List<int> added = FarFrom(whole, given, AddedDistance * size, cancel, out d.AddedShare);
                if (added == null)
                    return null;
                foreach (List<int> patch in PatchesOf(whole, added, out DMesh3 mesh, out _)) {
                    AxisAlignedBox3d box = BoxOf(mesh, patch, out double area);
                    double width = Math.Min(box.DiagonalLength, WidthOf(mesh, patch, area));
                    box.Expand(width / 2);
                    d.Openings.Add(new Reach { Box = box, Volume = area * width / 3 });
                }
                if (d.Openings.Count > 0) {
                    double solidVolume = Math.Abs(MeshMeasurements.VolumeArea(copy, copy.TriangleIndices(), copy.GetVertex).x);
                    List<MeshRobustRepairDividedSpace.Cut> cuts = MeshRobustRepairDividedSpace.Find(given, copy, solidVolume, cancel);
                    if (cuts == null)
                        return null;
                    foreach (MeshRobustRepairDividedSpace.Cut c in cuts)
                        d.Divided.Add(new Reach { Box = c.Box, Volume = c.Volume, Cut = c.Points });
                }
                return d;
            }

            // 4 area / rim: the width of a disc, twice that of a long slit. Infinite without a rim
            static double WidthOf(DMesh3 mesh, List<int> patch, double area)
            {
                double rim = 0;
                foreach (int t in patch) {
                    Index3i e = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j)
                        if (mesh.IsBoundaryEdge(e[j]))
                            rim += mesh.GetEdgePoint(e[j], 0).Distance(mesh.GetEdgePoint(e[j], 1));
                }
                return rim > 0 ? 4 * area / rim : double.PositiveInfinity;
            }

            /// <summary>
            /// for an input that is used as given: the triangles that cancel each other and lie outside the solid of the others. null if cancelled. byArea: the boolean turns triangles first
            /// (Orientation = AreaMajority), so a sheet that is stored twice the same way round cancels as well, also where its copies have other triangles.
            /// byNesting: such a sheet cancels too (ByNesting accepts some of them), the other triangles are taken as given
            /// </summary>
            public static CopyDifference Cancelling(DMesh3 given, Func<bool> cancel, bool byArea = false, bool byNesting = false, DMesh3 result = null)
            {
                var d = new CopyDifference();
                DMesh3 used = given;
                double size = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
                var folded = new List<int>();
                if (byArea || byNesting) {
                    ExactMeshBoolean.PreparedInput p = ExactMeshBoolean.prepare_input(given, null, true);
                    if (p.Closed && p.Input != given) {
                        if (byArea)
                            used = p.Input;
                        AddFolded(given, p, folded);
                    }
                }
                if (byNesting) {
                    // (one that is sewn to the solid. Two sides stored as such are for the walls between hollow cells below)
                    List<int> folds = FoldsOf(given, size, cancel, true);
                    if (folds == null)
                        return null;
                    if (folds.Count > 0) {
                        Dictionary<Index3i, int> sides = NetSides(given, given, out Dictionary<int, Index3i> asGiven);
                        var known = new HashSet<int>(folded);
                        folded.AddRange(folds.FindAll(t => asGiven.TryGetValue(t, out Index3i key) && sides[key] != 0 && known.Contains(t) == false));
                    }
                }
                // (two layers with other triangles that cancel as given. As above, they can be a wall between hollow cells)
                List<int> layers = byNesting ? new List<int>() : FoldsOf(given, size, cancel);
                if (layers == null)
                    return null;
                layers = WithoutSlabs(given, layers, size);
                HashSet<int> insideOut = byNesting ? new HashSet<int>() : InsideOutInTheOpen(used, size);
                if (folded.Count == 0 && layers.Count == 0 && insideOut.Count == 0 && MeshRobustRepairRepeats.HasEqualKeys(given) == false)
                    return d;
                Dictionary<Index3i, int> net = NetSides(given, used, out Dictionary<int, Index3i> keys);
                var rest = new DMesh3(given);
                foreach (var k in keys)
                    if (net[k.Value] == 0)
                        rest.RemoveTriangle(k.Key);
                foreach (int t in folded.Concat(layers).Concat(insideOut))
                    if (rest.IsTriangle(t))
                        rest.RemoveTriangle(t);
                if (rest.TriangleCount == given.TriangleCount)
                    return d;
                CopyDifference found = Find(given, rest, false, cancel, true, folded, insideOut, byNesting ? result : null);
                if (found == null)
                    return null;
                d.Parts.AddRange(found.Parts);
                d.LeftOut.AddRange(found.LeftOut);
                return d;
            }

            // how often each triangle is there one way round less the other way, by the positions of its corners, with the orientation of used; keys: that of each triangle
            static Dictionary<Index3i, int> NetSides(DMesh3 given, DMesh3 used, out Dictionary<int, Index3i> keys)
            {
                int[] pos = ResultCheck.Weld(given);
                var net = new Dictionary<Index3i, int>();
                keys = new Dictionary<int, Index3i>();
                foreach (int tid in given.TriangleIndices()) {
                    Index3i t = used.GetTriangle(tid);      // (a turned triangle keeps its id)
                    int a = pos[t.a], b = pos[t.b], c = pos[t.c];
                    if (a == b || b == c || c == a)
                        continue;
                    Index3i key = MeshRobustRepairRepeats.Sorted(a, b, c, out bool even);
                    keys[tid] = key;
                    net.TryGetValue(key, out int n);
                    net[key] = n + (even ? 1 : -1);
                }
                return net;
            }

            // two layers of a fold are at most this far apart, and what they bound is asked this far beside them, as shares of the size. (Copies rounded to float are up to about 1e-7 apart)
            const double FoldGap = 2e-7, FoldStep = 1e-6;
            const int FoldSamples = 6;

            // A repair can close an open sheet by a second copy of it, the other way round, as a body of its own or sewn to the solid. The copy has the sheet then, but it bounds no solid, and the boolean
            // loses it. Returns the copy without such layers, copy itself if it has none, null if cancel
            static DMesh3 WithoutFolds(DMesh3 copy, double size, Func<bool> cancel)
            {
                List<int> folds = FoldsOf(copy, size, cancel);
                if (folds == null || folds.Count == 0)
                    return folds == null ? null : copy;
                var rest = new DMesh3(copy);
                foreach (int t in folds)
                    rest.RemoveTriangle(t);
                return rest;
            }

            // (not the centroid: with the other diagonal of a square it lies on an edge of both other triangles)
            static Vector3d Inside(DMesh3 mesh, int t) { return mesh.GetTriBaryPoint(t, 0.5, 0.3, 0.2); }

            // the triangles of a closed mesh that are such layers. byParity: of one that ByNesting orients by the parity of the crossings, which two layers do not change however they run. null if cancel
            static List<int> FoldsOf(DMesh3 copy, double size, Func<bool> cancel, bool byParity = false)
            {
                var folds = new List<int>();
                if (copy.TriangleCount == 0)
                    return folds;
                var tree = new DMeshAABBTree3(copy, true);
                var ids = new List<int>(copy.TriangleIndices());
                bool[] layer = new bool[ids.Count], near = new bool[ids.Count];
                gParallel.ForEach(Interval1i.Range(ids.Count), k => {
                    if (cancel())
                        return;
                    Vector3d c = Inside(copy, ids[k]), n = copy.GetTriNormal(ids[k]);
                    var at = new AxisAlignedBox3d(c, FoldGap * size);
                    int others = 0;
                    tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                        NextBoxDF = (box, depth) => (byParity || others == 0) && box.Intersects(at),
                        NextTriangleF = t => {
                            double turn = copy.GetTriNormal(t).Dot(n);
                            if (t != ids[k] && (byParity ? Math.Abs(turn) > 0.5 : turn < -0.5) && MeshQueries.TriDistanceSqr(copy, t, c) <= FoldGap * size * FoldGap * size)
                                ++others;
                        }
                    });
                    near[k] = others > 0;
                    layer[k] = byParity ? others % 2 == 1 : others > 0;
                });
                if (cancel())
                    return null;
                var solid = Array.IndexOf(near, true) < 0 ? null : new ResultCheck.WindingNumber(tree);
                double all = 0;
                for (int k = 0; k < layer.Length; ++k)
                    all += layer[k] ? copy.GetTriArea(ids[k]) : 0;
                gParallel.ForEach(Interval1i.Range(ids.Count), k => {
                    if (solid == null || near[k] == false || byParity && layer[k] || cancel())
                        return;
                    Vector3d c = Inside(copy, ids[k]), way = FoldStep * size * copy.GetTriNormal(ids[k]);
                    if (layer[k] && Math.Abs(solid.At(c + way)) < 0.5 && Math.Abs(solid.At(c - way)) < 0.5)
                        return;
                    // (a lid that lies on the solid around its pit: that point can be above the solid, others are above the pit. And with solid on both sides a small body can touch the face of
                    // a large one there, whose other parts bound the solid: without that face the copy would be open. Or a sheet runs through solid there and closes a narrow slit beside it:
                    // more points on a triangle that is large among the layers)
                    int dim = layer[k] == false ? FoldSamples : Math.Max(FoldSamples, Math.Min(LidSamples, (int)Math.Ceiling(LidSamples * Math.Sqrt(copy.GetTriArea(ids[k]) / all))));
                    var samples = new Vector3d[dim * dim];
                    Index3i v = copy.GetTriangle(ids[k]);
                    MeshRobustRepairLostArea.Samples(copy.GetVertex(v.a), copy.GetVertex(v.b), copy.GetVertex(v.c), dim, samples, 0);
                    layer[k] = Array.Exists(samples, p => Math.Abs(solid.At(p + way)) < 0.5 && Math.Abs(solid.At(p - way)) < 0.5);
                });
                if (cancel())
                    return null;
                for (int k = 0; k < layer.Length; ++k)
                    if (layer[k])
                        folds.Add(ids[k]);
                return folds;
            }

            // (the mean thickness is 2 volume / area; copies with inner vertices of their own, rounded to float, are up to about 1e-7 of the size apart)
            static bool IsFlat(DMesh3 mesh, List<int> part, double volume) { return Math.Abs(volume) <= 1e-7 * BoxOf(mesh, part, out double area).DiagonalLength * area; }

            // the closed components without a volume that are so only because some of their triangles were turned: a sheet with a second copy of it
            static void AddFolded(DMesh3 given, ExactMeshBoolean.PreparedInput p, List<int> folded)
            {
                for (int c = 0; c + 1 < p.ComponentStart.Length; ++c) {
                    var part = new List<int>();
                    bool turned = false;
                    double volume = 0;
                    Vector3d o = p.Input.GetVertex(p.Input.GetTriangle(p.ComponentTriangles[p.ComponentStart[c]]).a);
                    for (int k = p.ComponentStart[c]; k < p.ComponentStart[c + 1]; ++k) {
                        int t = p.ComponentTriangles[k];
                        part.Add(t);
                        Index3i v = p.Input.GetTriangle(t);
                        turned |= v != given.GetTriangle(t);
                        volume += (p.Input.GetVertex(v.a) - o).Dot((p.Input.GetVertex(v.b) - o).Cross(p.Input.GetVertex(v.c) - o)) / 6;
                    }
                    if (turned && IsFlat(given, part, volume))
                        folded.AddRange(part);
                }
            }

            // layers without the two faces of a body of its own that is thinner than FoldGap: it has sides, so it is no sheet, and its faces close nothing off
            static List<int> WithoutSlabs(DMesh3 given, List<int> layers, double size)
            {
                if (layers.Count == 0)
                    return layers;
                int[] body = BodiesOf(given, out double[] volumes, out double[] areas);
                var slabs = new HashSet<int>();
                var of = new HashSet<int>(layers.Select(t => body[t]));
                foreach (var part in given.TriangleIndices().Where(t => of.Contains(body[t])).GroupBy(t => body[t]))
                    if (Math.Abs(volumes[part.Key]) <= FoldGap * size * areas[part.Key] && RimOf(given, part.ToList(), out _).Count == 0)
                        slabs.Add(part.Key);
                return layers.FindAll(t => slabs.Contains(body[t]) == false);
            }

            // for each triangle its body (triangles that share a position are one), and the signed volume and the area of each body
            static int[] BodiesOf(DMesh3 given, out double[] volumes, out double[] areas)
            {
                int[] pos = ResultCheck.Weld(given);
                var to = new int[given.MaxVertexID];
                for (int i = 0; i < to.Length; ++i)
                    to[i] = i;
                int root(int i) { while (to[i] != i) i = to[i] = to[to[i]]; return i; }
                foreach (Index3i t in given.Triangles()) {
                    to[root(pos[t.a])] = root(pos[t.b]);
                    to[root(pos[t.b])] = root(pos[t.c]);
                }
                var body = new int[given.MaxTriangleID];
                volumes = new double[given.MaxVertexID];
                areas = new double[given.MaxVertexID];
                foreach (int t in given.TriangleIndices()) {
                    Index3i v = given.GetTriangle(t);
                    int b = body[t] = root(pos[v.a]);
                    Vector3d o = given.GetVertex(b);
                    areas[b] += given.GetTriArea(t);
                    volumes[b] += (given.GetVertex(v.a) - o).Dot((given.GetVertex(v.b) - o).Cross(given.GetVertex(v.c) - o)) / 6;
                }
                return body;
            }

            // the bodies that the boolean drops because they are inside out and in no solid, eg a thin plate over a pit. (Large ones are refused or turned before)
            static HashSet<int> InsideOutInTheOpen(DMesh3 used, double size)
            {
                var found = new HashSet<int>();
                int[] body = BodiesOf(used, out double[] volumes, out double[] areas);
                ResultCheck.WindingNumber solid = null;
                foreach (var whole in used.TriangleIndices().Where(t => volumes[body[t]] < ThinBody * size * areas[body[t]]).GroupBy(t => body[t])) {
                    // (two sheets with other triangles can enclose thin bodies of both signs that meet at edges)
                    foreach (List<int> part in PartsAtEdges(used, whole.ToList())) {
                        double volume = VolumeOf(used, part, out double area);
                        if (!(volume < 0) || IsClosed(used, part) == false)      // (a cutting surface has no volume of its own)
                            continue;
                        solid = solid ?? new ResultCheck.WindingNumber(used);
                        int largest = part[0];
                        foreach (int t in part)
                            if (used.GetTriArea(t) > used.GetTriArea(largest))
                                largest = t;
                        Vector3d c = Inside(used, largest), way = -1e-3 * volume / area * used.GetTriNormal(largest);
                        if (solid.At(c - way) < 0.5 && solid.At(c + way) < 0.5)
                            found.UnionWith(part);
                    }
                }
                return found;
            }
            const double ThinBody = 1e-3;      // (volume by area and size)

            // whether every edge runs as often one way as the other
            static bool IsClosed(DMesh3 mesh, List<int> part)
            {
                var net = new Dictionary<(Vector3d, Vector3d), int>();
                foreach (int t in part) {
                    Index3i v = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j) {
                        Vector3d p = mesh.GetVertex(v[j]), q = mesh.GetVertex(v[(j + 1) % 3]);
                        bool forward = Less(p, q);
                        var e = forward ? (p, q) : (q, p);
                        net.TryGetValue(e, out int n);
                        net[e] = n + (forward ? 1 : -1);
                    }
                }
                return net.Values.All(n => n == 0);
            }

            static double VolumeOf(DMesh3 mesh, List<int> part, out double area)
            {
                Vector3d o = mesh.GetTriVertex(part[0], 0);
                double volume = 0;
                area = 0;
                foreach (int t in part) {
                    Index3i v = mesh.GetTriangle(t);
                    volume += (mesh.GetVertex(v.a) - o).Dot((mesh.GetVertex(v.b) - o).Cross(mesh.GetVertex(v.c) - o)) / 6;
                    area += mesh.GetTriArea(t);
                }
                return volume;
            }

            // the parts of a body that hang together at edges of exactly two triangles
            static List<List<int>> PartsAtEdges(DMesh3 mesh, List<int> part)
            {
                var at = new Dictionary<(Vector3d, Vector3d), List<int>>();
                foreach (int t in part)
                    foreach (var e in EdgesOf(CornersOf(mesh, t))) {
                        if (at.TryGetValue(e, out List<int> l) == false)
                            at[e] = l = new List<int>(2);
                        l.Add(t);
                    }
                var parts = new List<List<int>>();
                var seen = new HashSet<int>();
                foreach (int first in part) {
                    if (seen.Add(first) == false)
                        continue;
                    var one = new List<int> { first };
                    for (int k = 0; k < one.Count; ++k)
                        foreach (var e in EdgesOf(CornersOf(mesh, one[k])))
                            if (at[e].Count == 2)
                                foreach (int t in at[e])
                                    if (seen.Add(t))
                                        one.Add(t);
                    parts.Add(one);
                }
                return parts;
            }

            // The rim of a piece: the edges where all its triangles lie on one side, with their number, however many copies of the sheet there are, whichever way round and with whichever triangles
            // (the two sides of one triangle count once). once: the triangles without such second sides. A closed piece with a volume has no rim
            static List<((Vector3d a, Vector3d b) edge, int copies)> RimOf(DMesh3 mesh, List<int> patch, out List<int> once)
            {
                once = new List<int>();
                var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                var sides = new Dictionary<(Vector3d, Vector3d), (Vector3d first, int count, bool rim)>();
                foreach (int t in patch) {
                    if (seen.Add(CornersOf(mesh, t)) == false)
                        continue;
                    once.Add(t);
                    Index3i v = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j) {
                        Vector3d p = mesh.GetVertex(v[j]), q = mesh.GetVertex(v[(j + 1) % 3]), into = mesh.GetVertex(v[(j + 2) % 3]) - p, along = (q - p).Normalized;
                        into = (into - into.Dot(along) * along).Normalized;
                        var e = Less(p, q) ? (p, q) : (q, p);
                        sides[e] = sides.TryGetValue(e, out var had) ? (had.first, had.count + 1, had.rim && into.Dot(had.first) > 0.7) : (into, 1, true);
                    }
                }
                var rim = new List<((Vector3d, Vector3d), int)>();
                foreach (var e in sides)
                    if (e.Value.rim)
                        rim.Add((e.Key, e.Value.count));
                return rim;
            }

            // Pieces without a free rim: every edge of the rim is an edge of the surface that stays, eg the wall between two hollow cells. What lies on
            // either side of such a wall the other walls of the file say, and DoubledParts has read them
            static bool HasFreeRim(DMesh3 mesh, List<int> patch, HashSet<(Vector3d, Vector3d)> kept) { return RimOf(mesh, patch, out _).Exists(e => kept.Contains(e.edge) == false); }

            // Whether one side of a piece stored with both sides looks into the open: a lid over a pit, eg the whole top face of a block, and no wall between hollow cells. Asked by five rays from each triangle,
            // straight and 45 degrees to four sides; more than half of those of one side have to miss the surface that stays
            static bool FacesTheOpen(DMesh3 mesh, List<int> patch, DMeshAABBTree3 kept)
            {
                if (kept == null)
                    return true;
                double open = 0, total = 0, step = FoldStep * MeshRepairMetrics.TriangleBounds(kept.Mesh).DiagonalLength;
                foreach (int t in patch) {
                    double area = mesh.GetTriArea(t);
                    if (HasDirections(mesh, t) == false)
                        continue;
                    total += area;
                    Vector3d n = mesh.GetTriNormal(t), from = Inside(mesh, t) + step * n, x = (mesh.GetTriVertex(t, 1) - mesh.GetTriVertex(t, 0)).Normalized, y = n.Cross(x);
                    foreach (Vector3d way in new[] { n, (n + x).Normalized, (n - x).Normalized, (n + y).Normalized, (n - y).Normalized })
                        if (kept.FindNearestHitTriangle(new Ray3d(from, way, true)) == DMesh3.InvalidID)
                            open += area / 5;
                }
                // (each side is half of the area)
                return open > total / 4;
            }

            static (Vector3d, Vector3d)[] EdgesOf((Vector3d a, Vector3d b, Vector3d c) t) { return new[] { (t.a, t.b), (t.b, t.c), (t.a, t.c) }; }

            bool AddLeftOut(DMesh3 given, List<int> gone, Dictionary<int, Vector3d> lostAt, DMesh3 copy, bool cancelled, List<int> folded, HashSet<int> insideOut, Func<bool> cancel)
            {
                List<List<int>> patches = PatchesOf(given, gone, out DMesh3 mesh, out int[] toGiven);
                if (patches.Count == 0)
                    return true;
                double total = 0;
                foreach (int t in given.TriangleIndices())
                    total += given.GetTriArea(t);
                var boxes = new List<AxisAlignedBox3d>();
                foreach (List<int> patch in patches) {
                    AxisAlignedBox3d box = BoxOf(mesh, patch, out double area);
                    int first = int.MaxValue;
                    foreach (int t in patch)
                        first = Math.Min(first, toGiven[t]);
                    boxes.Add(box);
                    Parts.Add(new SolidBooleanLeftOutPart { FirstTriangle = first, Triangles = patch.Count, Area = area, AreaShare = total > 0 ? area / total : 0, Bounds = box });
                }
                int[] group = MeshRobustRepairSolidifyGuard.group(boxes, Together, out int count, MaxPairs);
                if (group == null) {
                    group = new int[boxes.Count];
                    count = 1;
                }
                // (a layer that lies on the surface of the copy can enclose with it no more than its area times its distance)
                double[] away = DistancesOf(mesh, copy);
                var file = new ResultCheck.WindingNumber(given);
                bool[] counts = EnclosesNothing(given, file, mesh, t => lostAt[toGiven[t]]);
                DMeshAABBTree3 copyTree = copy.TriangleCount > 0 ? new DMeshAABBTree3(copy, true) : null;
                HashSet<(Vector3d, Vector3d)> kept = null;
                if (cancelled) {
                    kept = new HashSet<(Vector3d, Vector3d)>();
                    foreach (int t in copy.TriangleIndices())
                        kept.UnionWith(EdgesOf(CornersOf(copy, t)));
                }
                // (the two copies of a folded sheet have the same rim, so it looks like none)
                var twice = new HashSet<int>(folded ?? new List<int>());
                var pieces = new DMeshAABBTree3(mesh, true);
                ResultCheck.WindingNumber inCopy = copyTree != null ? new ResultCheck.WindingNumber(copyTree) : null;
                var layers = new List<Reach>[count];
                var points = new List<Vector3d>[count];
                var around = new AxisAlignedBox3d[count];
                var areas = new double[count];
                var covered = new double[count];
                double thin = LostDistance / 2 * MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
                for (int g = 0; g < count; ++g) {
                    points[g] = new List<Vector3d>();
                    layers[g] = new List<Reach>();
                    around[g] = AxisAlignedBox3d.Empty;
                }
                var shuts = new double[patches.Count];
                var behinds = boxes.ToArray();
                void shutBy(int i) { shuts[i] = ShutOff(mesh, patches[i], patches.Count, cancelled ? null : file, copyTree, inCopy, pieces, patches.Count >= ManyPieces, ref behinds[i]); }
                _ = copyTree?.Mesh.CachedBounds;      // (kept by the mesh from now on, before the threads ask for it)
                if (patches.Count >= ManyPieces)
                    gParallel.ForEach(Interval1i.Range(patches.Count), shutBy);
                else
                    for (int i = 0; i < patches.Count; ++i)
                        shutBy(i);
                for (int i = 0; i < patches.Count; ++i) {
                    around[group[i]].Contain(boxes[i]);
                    double farthest = 0;
                    bool foldedPatch = patches[i].Exists(t => twice.Contains(toGiven[t]));
                    AxisAlignedBox3d behind = behinds[i];
                    double shut = shuts[i];
                    if (kept != null && foldedPatch == false && shut == 0 && HasFreeRim(mesh, patches[i], kept) == false && FacesTheOpen(mesh, patches[i], copyTree) == false)
                        continue;
                    double area = 0;
                    foreach (int t in patches[i]) {
                        if (counts[t] == false || insideOut != null && insideOut.Contains(toGiven[t]))      // (of a small body that is inside out only the space it shuts off counts)
                            continue;
                        area += mesh.GetTriArea(t);
                        Index3i v = mesh.GetTriangle(t);
                        for (int j = 0; j < 3; ++j) {
                            points[group[i]].Add(mesh.GetVertex(v[j]));
                            farthest = Math.Max(farthest, away[v[j]]);
                        }
                    }
                    AxisAlignedBox3d near = boxes[i];
                    near.Expand(farthest);
                    AxisAlignedBox3d lid = boxes[i];
                    double under = Covered(mesh, patches[i], counts, away, boxes[i].DiagonalLength, copyTree, ref lid);
                    under = Math.Max(under, shut);
                    lid.Contain(behind);
                    near.Contain(lid);
                    around[group[i]].Contain(lid);
                    covered[group[i]] += under;
                    layers[group[i]].Add(new Reach { Box = near, Volume = Math.Max(area * farthest, under) });
                    areas[group[i]] += area;
                }
                for (int g = 0; g < count; ++g) {
                    if (cancel())
                        return false;
                    double hull = points[g].Count == 0 ? 0 : HullVolume(points[g], around[g]);
                    // (thinner than the rounding may move a vertex: flat but for the digits of the file. Without this an empty result would make it infinitely large)
                    LeftOut.Add(new Reach { Box = around[g], Volume = Math.Max(hull <= areas[g] * thin ? 0 : hull, Math.Min(covered[g], around[g].Volume)), Layers = layers[g] });
                }
                return true;
            }

            // does the piece go on at both sides of this edge?
            static bool InnerEdge(DMesh3 mesh, List<int> piece, (Vector3d p, Vector3d q) edge, double step, ref DMeshAABBTree3 tree)
            {
                if (tree == null) {
                    var own = new DMesh3();
                    foreach (int t in piece) {
                        Index3i v = mesh.GetTriangle(t);
                        own.AppendTriangle(own.AppendVertex(mesh.GetVertex(v.a)), own.AppendVertex(mesh.GetVertex(v.b)), own.AppendVertex(mesh.GetVertex(v.c)));
                    }
                    tree = new DMeshAABBTree3(own, true);
                }
                Vector3d mid = 0.5 * (edge.p + edge.q);
                int at = tree.FindNearestTriangle(mid);
                if (at == DMesh3.InvalidID)
                    return false;
                Vector3d aside = step * (edge.q - edge.p).Cross(tree.Mesh.GetTriNormal(at)).Normalized;
                foreach (Vector3d p in new[] { mid + aside, mid - aside })
                    if (tree.FindNearestTriangle(p, out double d2) == DMesh3.InvalidID || d2 > step * step / 4)
                        return false;
                return true;
            }

            // the volume that a piece whose rim ends near the surface of the copy closes off with it, eg a flat lid over a pit: the way from each triangle along its normal to that surface, on the
            // side where it is longer. Its hull and the distance of its corners say nothing about that. reach grows by the space it closes off
            const double RimNear = 0.05;
            const int LidSamples = 32;      // (a lid of two triangles gets about 1000 rays)
            static double Covered(DMesh3 mesh, List<int> patch, bool[] counts, double[] away, double width, DMeshAABBTree3 copy, ref AxisAlignedBox3d reach)
            {
                if (copy == null)
                    return 0;
                var awayOf = new Dictionary<Vector3d, double>();
                foreach (int t in patch) {
                    Index3i v = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j)
                        awayOf[mesh.GetVertex(v[j])] = away[v[j]];
                }
                List<((Vector3d a, Vector3d b) edge, int copies)> rim = RimOf(mesh, patch, out List<int> once);
                if (rim.Count == 0)
                    return 0;      // (closes nothing off with the copy)
                int copies = int.MaxValue;
                DMeshAABBTree3 pieceTree = null;
                bool ends = false;
                foreach (var e in rim) {
                    bool far = Math.Max(awayOf[e.edge.a], awayOf[e.edge.b]) > RimNear * width;
                    if (far && InnerEdge(mesh, once, e.edge, FoldStep * width, ref pieceTree))
                        continue;      // (a layer with other triangles that covers only a part of another one ends within it)
                    if (far)
                        return 0;
                    ends = true;
                    copies = Math.Min(copies, e.copies);
                }
                if (ends == false)
                    return 0;
                double total = 0;
                foreach (int t in once)
                    total += mesh.GetTriArea(t);
                double sum = 0;
                foreach (int t in once) {
                    if (counts[t] == false || HasDirections(mesh, t) == false)
                        continue;
                    // (a lid can be larger than its pit, and a pit can have a pillar: the middle of a large triangle says little)
                    double area = mesh.GetTriArea(t);
                    int k = Math.Max(1, Math.Min(LidSamples, (int)Math.Ceiling(LidSamples * Math.Sqrt(area / total))));
                    var samples = new Vector3d[k * k];
                    Index3i v = mesh.GetTriangle(t);
                    MeshRobustRepairLostArea.Samples(mesh.GetVertex(v.a), mesh.GetVertex(v.b), mesh.GetVertex(v.c), k, samples, 0);
                    Vector3d n = mesh.GetTriNormal(t);
                    foreach (Vector3d c in samples) {
                        double most = 0;
                        Vector3d way = Vector3d.Zero;
                        foreach (int side in new[] { -1, 1 }) {
                            var ray = new Ray3d(c, side * n);
                            int hit = copy.FindNearestHitTriangle(ray);
                            // (a surface that is met from behind: the way there was through the solid)
                            if (hit == DMesh3.InvalidID || copy.Mesh.GetTriNormal(hit).Dot(ray.Direction) >= 0)
                                continue;
                            double d = MeshQueries.TriangleIntersection(copy.Mesh, hit, ray).RayParameter;
                            if (d > most) {
                                most = d;
                                way = d * side * n;
                            }
                        }
                        sum += area / samples.Length * most;
                        reach.Contain(c + way);
                    }
                }
                return sum / copies;      // (copies with other triangles are one lid)
            }

            // for each triangle of the pieces whether it bounds no solid of the input: the winding number of the input says solid on both sides or on none. What bounds a solid the check of the result
            // by points has seen (ResultCheck)
            static bool[] EnclosesNothing(DMesh3 given, ResultCheck.WindingNumber file, DMesh3 pieces, Func<int, Vector3d> at)
            {
                double step = 1e-5 * MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
                var nothing = new bool[pieces.MaxTriangleID];
                gParallel.ForEach(pieces.TriangleIndices(), t => {
                    Vector3d c = at(t), n = pieces.GetTriNormal(t);
                    bool same(double away) => Math.Abs(file.At(c + away * n)) >= 0.5 == Math.Abs(file.At(c - away * n)) >= 0.5;
                    // (also a side of a plate that is thinner than that check sees, eg a lid of two layers without its narrow sides)
                    nothing[t] = same(step) || same(100 * step);
                });
                return nothing;
            }

            // the distance of every vertex to the other mesh
            static double[] DistancesOf(DMesh3 mesh, DMesh3 other)
            {
                var away = new double[mesh.MaxVertexID];
                DMeshAABBTree3 tree = other.TriangleCount > 0 ? new DMeshAABBTree3(other, true) : null;
                gParallel.ForEach(mesh.VertexIndices(), v => {
                    double d2 = double.PositiveInfinity;
                    if (tree != null)
                        tree.FindNearestTriangle(mesh.GetVertex(v), out d2);
                    away[v] = Math.Sqrt(d2);
                });
                return away;
            }

            // the volume of the convex hull; that of the box where there is no hull although the points are not flat
            internal static double HullVolume(List<Vector3d> points, AxisAlignedBox3d box)
            {
                var hull = new ConvexHull3(points) { BuildMesh = false, MergeCoplanarFaces = false };
                if (hull.Compute() == false)
                    return hull.Dimension >= 0 && hull.Dimension < 3 ? 0 : box.Volume;
                double sum = 0;
                Vector3d c = box.Center;
                foreach (Index3i t in hull.HullTriangles)
                    sum += (hull.HullVertices[t.a] - c).Dot((hull.HullVertices[t.b] - c).Cross(hull.HullVertices[t.c] - c)) / 6;
                return Math.Min(Math.Abs(sum), box.Volume);
            }

            // the triangles of mesh that have more than half (part) of their area farther than distance from the other mesh (those that both have need no look). share: of the area of mesh that is so far. null if cancelled
            static List<int> FarFrom(DMesh3 mesh, DMesh3 other, double distance, Func<bool> cancel, out double share, double part = 0.5, Dictionary<int, Vector3d> at = null)
            {
                share = 0;
                var there = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                foreach (int t in other.TriangleIndices())
                    there.Add(CornersOf(other, t));
                var look = new List<int>();
                double total = 0;
                foreach (int t in mesh.TriangleIndices()) {
                    total += mesh.GetTriArea(t);
                    if (there.Contains(CornersOf(mesh, t)) == false)
                        look.Add(t);
                }
                if (look.Count == 0 || !(total > 0))
                    return new List<int>();
                DSubmesh3 sub = PartOf(mesh, look);
                MeshRobustRepairLostArea.Report r = MeshRobustRepairLostArea.Measure(sub.SubMesh, other, distance, true, cancel, outsideArea: false, farthest: false, lostShare: part);
                if (r == null)
                    return null;
                share = r.LostArea / total;
                if (at != null)
                    for (int k = 0; k < r.LostTriangles.Count; ++k)
                        at[sub.MapTriangleToBaseMesh(r.LostTriangles[k])] = r.LostAt[k];
                return r.LostTriangles.ConvertAll(t => sub.MapTriangleToBaseMesh(t));
            }

            static DSubmesh3 PartOf(DMesh3 mesh, List<int> triangles)
            {
                var sub = new DSubmesh3(mesh) { ComputeTriMaps = true };
                sub.Compute(triangles);
                return sub;
            }

            // (sorted, so that the orientation does not count)
            static (Vector3d, Vector3d, Vector3d) CornersOf(DMesh3 m, int t)
            {
                Index3i v = m.GetTriangle(t);
                Vector3d a = m.GetVertex(v.a), b = m.GetVertex(v.b), c = m.GetVertex(v.c);
                if (Less(b, a)) (a, b) = (b, a);
                if (Less(c, b)) (b, c) = (c, b);
                if (Less(b, a)) (a, b) = (b, a);
                return (a, b, c);
            }
            static bool Less(Vector3d p, Vector3d q) { return p.x != q.x ? p.x < q.x : p.y != q.y ? p.y < q.y : p.z < q.z; }

            // the triangles connected at corners of the same position, as ids of mesh
            static List<List<int>> PatchesOf(DMesh3 whole, List<int> triangles, out DMesh3 mesh, out int[] toWhole)
            {
                toWhole = null;
                mesh = null;
                if (triangles.Count == 0)
                    return new List<List<int>>();
                DSubmesh3 sub = PartOf(whole, triangles);
                mesh = sub.SubMesh;
                toWhole = new int[mesh.MaxTriangleID];
                foreach (int t in mesh.TriangleIndices())
                    toWhole[t] = sub.MapTriangleToBaseMesh(t);
                return ResultCheck.Parts(mesh, ResultCheck.Weld(mesh));
            }

            static AxisAlignedBox3d BoxOf(DMesh3 m, List<int> triangles, out double area)
            {
                var box = AxisAlignedBox3d.Empty;
                area = 0;
                foreach (int t in triangles) {
                    area += m.GetTriArea(t);
                    box.Contain(m.GetTriBounds(t));
                }
                return box;
            }

            /// <summary> the volume that these can be worth in the region that counts (null: everywhere) and in every one of the solids </summary>
            public static double VolumeIn(List<Reach> reaches, AxisAlignedBox3d? region, List<Space> solids)
            {
                double sum = 0;
                foreach (Reach r in reaches) {
                    if ((region != null && r.Box.Intersects(region.Value) == false) || solids.Exists(s => s.IsOutside(r.Box)))
                        continue;
                    double most = region == null ? r.Volume : Math.Min(r.Volume, Math.Max(0, r.Box.Intersect(region.Value).Volume));
                    // (a flat piece has a box without volume, so each counts as a whole or not at all)
                    if (r.Layers != null) {
                        double layers = 0;
                        foreach (Reach l in r.Layers)
                            layers += region == null || (l.Box.Intersects(region.Value) && !solids.Exists(s => s.IsOutside(l.Box))) ? l.Volume : 0;
                        most = Math.Min(most, layers);
                    }
                    sum += most;
                }
                return sum;
            }
        }

        // the solid of an input: its mesh as given, and the one the boolean used in its place (null: none)
        internal sealed class Space
        {
            readonly List<(DMeshAABBTree3 tree, ResultCheck.WindingNumber winding)> meshes = new List<(DMeshAABBTree3, ResultCheck.WindingNumber)>();

            public Space(DMesh3 given, DMesh3 used, bool turned = false)
            {
                // (the winding number of a file with flipped triangles can be 0 inside: where the boolean turns them, ask that mesh too)
                DMesh3 oriented = turned && given != null && given.TriangleCount > 0 ? ExactMeshBoolean.prepare_input(given).Input : null;
                foreach (DMesh3 m in new[] { given, oriented == given ? null : oriented, used })
                    if (m != null && m.TriangleCount > 0)
                        meshes.Add((new DMeshAABBTree3(m, true), new ResultCheck.WindingNumber(m)));
            }

            // no triangle comes near the box, and its center is not in the solid: neither is any other point of it
            public bool IsOutside(AxisAlignedBox3d box)
            {
                box.Expand(1e-9 * box.DiagonalLength);      // (rounding)
                foreach (var m in meshes) {
                    // (a file with holes has fractions: half is what the check of the result takes for solid)
                    if (WindingNumberOctree.triangles_overlap(m.tree.Mesh, m.tree, box.Center, 0.5 * box.Diagonal) || Math.Abs(m.winding.At(box.Center)) >= 0.5)
                        return false;
                }
                return true;
            }
        }

        // the solids that a point has to lie in for input i to change the result there
        List<Space> solidsAround(List<DMesh3> given, int i, List<SolidBooleanInputRepair> repairs)
        {
            var solids = new List<Space>();
            if (Operation == ExactMeshBoolean.Operations.Union || (Operation == ExactMeshBoolean.Operations.Difference && i == 0))
                return solids;
            for (int k = 0; k < given.Count; ++k)
                if (k != i && (k == 0 || Operation == ExactMeshBoolean.Operations.Intersection))
                    solids.Add(new Space(given[k], repairs.FindLast(r => r.Index == k)?.Copy, Orientation != ExactMeshBoolean.OrientationModes.Refuse));
            return solids;
        }

        // where input i can change the result of the operation: null: everywhere
        AxisAlignedBox3d? regionOf(List<DMesh3> given, int i)
        {
            if (Operation == ExactMeshBoolean.Operations.Union || (Operation == ExactMeshBoolean.Operations.Difference && i == 0))
                return null;
            if (Operation == ExactMeshBoolean.Operations.Difference)
                return MeshRepairMetrics.TriangleBounds(given[0]);
            AxisAlignedBox3d? common = null;
            for (int k = 0; k < given.Count; ++k)
                if (k != i) {
                    AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given[k]);
                    common = common == null ? box : common.Value.Intersect(box);
                }
            return common;
        }

        // Report.LeftOutParts, LeftOutVolumeShare, ClosedOpeningVolumeShare and the marks that follow from them, for the result in Result. Counts every input once: called again it looks at those not looked at yet
        void reportDifference(List<DMesh3> given, int i, CopyDifference d, SolidBooleanInputRepair repair, List<SolidBooleanInputRepair> repairs)
        {
            if (d == null)
                return;
            foreach (SolidBooleanLeftOutPart p in d.Parts)
                Report.LeftOutParts.Add(new SolidBooleanLeftOutPart { Index = i, FirstTriangle = p.FirstTriangle, Triangles = p.Triangles, Area = p.Area, AreaShare = p.AreaShare, Bounds = p.Bounds });
            if (repair != null)
                repair.AddedSurfaceShare = d.AddedShare;
            // (ThickenOpenSheet asks for a solid from each open sheet: a repair on a refusal that leaves one out does not give that)
            Report.RepairVolumeNotConfirmed |= InputRepair == InputRepairModes.ThickenOpenSheet && repair != null && repair.Method == "MeshRobustRepair" && d.Parts.Count > 0;
            if (d.LeftOut.Count == 0 && d.Openings.Count == 0)
                return;
            AxisAlignedBox3d? region = regionOf(given, i);
            List<Space> solids = solidsAround(given, i, repairs);
            double solid = Result == null || Result.TriangleCount == 0 ? 0 : Math.Abs(MeshMeasurements.VolumeArea(Result, Result.TriangleIndices(), Result.GetVertex).x);
            Func<List<CopyDifference.Reach>, double> share = reaches => {
                double v = CopyDifference.VolumeIn(reaches, region, solids);
                return v > 0 ? (solid > 0 ? v / solid : double.PositiveInfinity) : 0;
            };
            Report.LeftOutVolumeShare += share(d.LeftOut);
            Report.ClosedOpeningVolumeShare += share(d.Openings);
            // (a cut that is not on the result has the same on both sides there: the other inputs cover the space, or cut it off)
            if (d.Divided.Count > 0 && Result != null && Result.TriangleCount > 0) {
                var surface = new DMeshAABBTree3(Result, true);
                double near = CopyDifference.LostDistance * MeshRepairMetrics.TriangleBounds(given[i]).DiagonalLength;
                Report.DividedSpaceVolumeShare += share(d.Divided.FindAll(c => c.Cut.Exists(q => surface.FindNearestTriangle(q, near) != DMesh3.InvalidID)));
            }
            Report.RepairVolumeNotConfirmed |= Report.LeftOutVolumeShare > RepairOnRefusalMaxResultError || Report.DividedSpaceVolumeShare > RepairOnRefusalMaxResultError;
            Report.ClosedOpeningNotConfirmed |= Report.ClosedOpeningVolumeShare > RepairOnRefusalMaxResultError;
        }

        // the inputs of a successful run that no repair of RepairOnRefusal stood in for (those are looked at before their result is taken)
        void reportOtherDifferences(List<DMesh3> given)
        {
            if (Result == null)
                return;
            Func<bool> cancel = () => Cancellation.IsCancellationRequested;
            for (int i = 0; i < given.Count; ++i) {
                if (given[i] == null || statedSheet(i))
                    continue;
                List<SolidBooleanInputRepair> repairs = Report.RepairedInputs.FindAll(r => r.Index == i);
                if (repairs.Exists(r => !double.IsNaN(r.AddedSurfaceShare)))
                    continue;
                SolidBooleanInputRepair last = repairs.Count > 0 ? repairs[repairs.Count - 1] : null;
                if (last == null)
                    reportDifference(given, i, CopyDifference.Cancelling(given[i], cancel, Orientation == ExactMeshBoolean.OrientationModes.AreaMajority,
                        Orientation == ExactMeshBoolean.OrientationModes.ByNesting, Result), null, Report.RepairedInputs);
                else if (last.Copy != null)
                    reportDifference(given, i, CopyDifference.Find(given[i], last.Copy, last.Method == "MeshRobustRepair", cancel), last, Report.RepairedInputs);
            }
        }
    }
}
