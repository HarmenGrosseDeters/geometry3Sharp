using System;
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
        internal sealed class CopyDifference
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

            /// <summary> null if cancel. newSurface: the copy comes from a grid or a wrap. cancelled: it is the input without the triangles that cancel, of which folded (null: none) have no equal one </summary>
            public static CopyDifference Find(DMesh3 given, DMesh3 copy, bool newSurface, Func<bool> cancel, bool cancelled = false, List<int> folded = null)
            {
                var d = new CopyDifference();
                double size = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
                var lostAt = new Dictionary<int, Vector3d>();
                List<int> lost = FarFrom(given, copy, (newSurface ? LostDistanceNewSurface : LostDistance) * size, cancel, out _, PartLost, lostAt);
                if (lost == null)
                    return null;
                if (lost.Count > 0) {
                    var solid = copy.TriangleCount > 0 ? new ResultCheck.WindingNumber(copy) : null;
                    var outside = new bool[lost.Count];
                    gParallel.ForEach(Interval1i.Range(lost.Count), k => {
                        if (cancel() == false)
                            outside[k] = solid == null || Math.Abs(solid.At(lostAt[lost[k]])) < 0.5;
                    });
                    if (cancel())
                        return null;
                    var gone = new List<int>();
                    for (int k = 0; k < lost.Count; ++k)
                        if (outside[k])
                            gone.Add(lost[k]);
                    if (d.AddLeftOut(given, gone, lostAt, copy, cancelled, folded, cancel) == false)
                        return null;
                }
                List<int> added = FarFrom(copy, given, AddedDistance * size, cancel, out d.AddedShare);
                if (added == null)
                    return null;
                foreach (List<int> patch in PatchesOf(copy, added, out DMesh3 mesh, out _)) {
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
            /// (Orientation = AreaMajority), so a sheet that is stored twice the same way round cancels as well, also where its copies have other triangles
            /// </summary>
            public static CopyDifference Cancelling(DMesh3 given, Func<bool> cancel, bool byArea = false)
            {
                var d = new CopyDifference();
                DMesh3 used = given;
                var folded = new List<int>();
                if (byArea) {
                    ExactMeshBoolean.PreparedInput p = ExactMeshBoolean.prepare_input(given, null, true);
                    if (p.Closed && p.Input != given) {
                        used = p.Input;
                        AddFolded(given, p, folded);
                    }
                }
                if (folded.Count == 0 && MeshRobustRepairRepeats.HasEqualKeys(given) == false)
                    return d;
                int[] pos = ResultCheck.Weld(given);
                var net = new Dictionary<Index3i, int>();
                var keys = new Dictionary<int, Index3i>();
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
                var rest = new DMesh3(given);
                foreach (var k in keys)
                    if (net[k.Value] == 0)
                        rest.RemoveTriangle(k.Key);
                foreach (int t in folded)
                    if (rest.IsTriangle(t))
                        rest.RemoveTriangle(t);
                if (rest.TriangleCount == given.TriangleCount)
                    return d;
                CopyDifference found = Find(given, rest, false, cancel, true, folded);
                if (found == null)
                    return null;
                d.Parts.AddRange(found.Parts);
                d.LeftOut.AddRange(found.LeftOut);
                return d;
            }

            // the closed components without a volume that are so only because some of their triangles were turned: a sheet with a second copy of it. (The mean thickness is 2 volume / area; copies with
            // inner vertices of their own, rounded to float, are up to about 1e-7 of the size apart)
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
                    if (turned && Math.Abs(volume) <= 1e-7 * BoxOf(given, part, out double area).DiagonalLength * area)
                        folded.AddRange(part);
                }
            }

            // Pieces without a free rim: every edge that has only one triangle of the piece (its two sides are one) is an edge of the surface that stays, eg the wall between two hollow cells. What lies on
            // either side of such a wall the other walls of the file say, and DoubledParts has read them
            static bool HasFreeRim(DMesh3 mesh, List<int> patch, HashSet<(Vector3d, Vector3d)> kept)
            {
                var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                var odd = new HashSet<(Vector3d, Vector3d)>();
                foreach (int t in patch) {
                    var c = CornersOf(mesh, t);
                    if (seen.Add(c) == false)
                        continue;
                    foreach (var e in EdgesOf(c))
                        if (odd.Remove(e) == false)
                            odd.Add(e);
                }
                foreach (var e in odd)
                    if (kept.Contains(e) == false)
                        return true;
                return false;
            }

            static (Vector3d, Vector3d)[] EdgesOf((Vector3d a, Vector3d b, Vector3d c) t) { return new[] { (t.a, t.b), (t.b, t.c), (t.a, t.c) }; }

            bool AddLeftOut(DMesh3 given, List<int> gone, Dictionary<int, Vector3d> lostAt, DMesh3 copy, bool cancelled, List<int> folded, Func<bool> cancel)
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
                bool[] counts = EnclosesNothing(given, mesh, t => lostAt[toGiven[t]]);
                DMeshAABBTree3 copyTree = copy.TriangleCount > 0 ? new DMeshAABBTree3(copy, true) : null;
                HashSet<(Vector3d, Vector3d)> kept = null;
                if (cancelled) {
                    kept = new HashSet<(Vector3d, Vector3d)>();
                    foreach (int t in copy.TriangleIndices())
                        kept.UnionWith(EdgesOf(CornersOf(copy, t)));
                }
                // (the two copies of a folded sheet have the same rim, so it looks like none)
                var twice = new HashSet<int>(folded ?? new List<int>());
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
                for (int i = 0; i < patches.Count; ++i) {
                    around[group[i]].Contain(boxes[i]);
                    double farthest = 0;
                    bool foldedPatch = patches[i].Exists(t => twice.Contains(toGiven[t]));
                    if (kept != null && foldedPatch == false && HasFreeRim(mesh, patches[i], kept) == false)
                        continue;
                    double area = 0;
                    foreach (int t in patches[i]) {
                        if (counts[t] == false)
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
                    double under = Covered(mesh, patches[i], counts, away, boxes[i].DiagonalLength, copyTree, foldedPatch, ref lid);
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
                    LeftOut.Add(new Reach { Box = around[g], Volume = Math.Max(hull <= areas[g] * thin ? 0 : hull, covered[g]), Layers = layers[g] });
                }
                return true;
            }

            // the volume that a piece whose rim ends near the surface of the copy closes off with it, eg a flat lid over a pit: the way from each triangle along its normal to that surface, on the
            // side where it is longer. Its hull and the distance of its corners say nothing about that. reach grows by the space it closes off
            const double RimNear = 0.05;
            const int LidSamples = 32;      // (a lid of two triangles gets about 1000 rays)
            static double Covered(DMesh3 mesh, List<int> patch, bool[] counts, double[] away, double width, DMeshAABBTree3 copy, bool twice, ref AxisAlignedBox3d reach)
            {
                if (copy == null)
                    return 0;
                var once = new List<int>();      // (a sheet stored with both sides is one lid)
                var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                var rim = new Dictionary<(Vector3d, Vector3d), (int count, int net, double away)>();
                foreach (int t in patch) {
                    if (seen.Add(CornersOf(mesh, t)) == false)
                        continue;
                    once.Add(t);
                    Index3i v = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j) {
                        int a = v[j], b = v[(j + 1) % 3];
                        Vector3d p = mesh.GetVertex(a), q = mesh.GetVertex(b);
                        bool forward = Less(p, q);
                        var e = forward ? (p, q) : (q, p);
                        rim.TryGetValue(e, out var had);
                        rim[e] = (had.count + 1, had.net + (forward ? 1 : -1), Math.Max(away[a], away[b]));
                    }
                }
                // (two copies the same way round run along their rim twice in one direction. A closed piece has no rim and closes nothing off with the copy)
                bool ends = false;
                foreach (var e in rim.Values)
                    if (twice ? e.net != 0 : e.count % 2 == 1) {
                        ends = true;
                        if (e.away > RimNear * width)
                            return 0;
                    }
                if (ends == false)
                    return 0;
                double total = 0;
                foreach (int t in once)
                    total += mesh.GetTriArea(t);
                double sum = 0;
                foreach (int t in once) {
                    if (counts[t] == false)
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
                return sum;
            }

            // for each triangle of the pieces whether it bounds no solid of the input: the winding number of the input says solid on both sides or on none. What bounds a solid the check of the result
            // by points has seen (ResultCheck)
            static bool[] EnclosesNothing(DMesh3 given, DMesh3 pieces, Func<int, Vector3d> at)
            {
                var file = new ResultCheck.WindingNumber(given);
                double step = 1e-5 * MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
                var nothing = new bool[pieces.MaxTriangleID];
                gParallel.ForEach(pieces.TriangleIndices(), t => {
                    Vector3d c = at(t), n = step * pieces.GetTriNormal(t);
                    nothing[t] = Math.Abs(file.At(c + n)) >= 0.5 == Math.Abs(file.At(c - n)) >= 0.5;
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
                    reportDifference(given, i, CopyDifference.Cancelling(given[i], cancel, Orientation == ExactMeshBoolean.OrientationModes.AreaMajority), null, Report.RepairedInputs);
                else if (last.Copy != null)
                    reportDifference(given, i, CopyDifference.Find(given[i], last.Copy, last.Method == "MeshRobustRepair", cancel), last, Report.RepairedInputs);
            }
        }
    }
}
