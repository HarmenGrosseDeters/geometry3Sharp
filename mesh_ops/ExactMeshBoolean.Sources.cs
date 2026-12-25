// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        /// <summary>
        /// Experimental. When true (default false), Compute() fills <see cref="Sources"/>. The result is the same mesh
        /// either way. Unlike <see cref="TrackFaceProvenance"/>, which keeps one source per triangle by not merging flat
        /// regions across input triangles, a merged triangle lists every input triangle that it covers.
        /// </summary>
        public bool TrackSources = false;

        /// <summary>
        /// Experimental. Per triangle of Result, the input triangles it comes from (see <see cref="SourceMap"/>), or null
        /// unless <see cref="TrackSources"/> is true and Compute() returned a Result. Every triangle is
        /// <see cref="SourceKind.On"/>, except where SafeRounding's repair replaced triangles: such a triangle is On only
        /// if it lies on the listed input triangle within the rounding bound, and <see cref="SourceKind.Carried"/> (or
        /// Unknown) otherwise.
        /// </summary>
        public SourceMap Sources { get; private set; }

        // The pieces of the arrangement that the triangles of the simplified result cover. Read only: nothing here changes the result
        sealed class SourceCover
        {
            // the pieces before the simplification (point ids, the arrangement triangle of each and whether it is turned round)
            public List<Index3i> Pieces;
            public List<int> Source;
            public List<bool> Flipped;
            // triangle t of the result covers the pieces Covered[Start[t] .. Start[t + 1]); null: triangle t is piece t
            public int[] Start;
            public List<int> Covered;
        }

        // A triangle after ExactPlanarSimplify covers, with positive area, exactly the pieces of its group (oriented plane,
        // and group key where groups are kept) whose interiors meet its interior: decided exactly. A triangle that the
        // simplification left alone is its piece (the fast path: no plane is normalized and no tree is built for it)
        SourceCover source_cover(ExactPlanarSimplify simplify, List<Index3i> pieces, List<int> source, List<bool> flipped, List<Index3i> triangles)
        {
            var cover = new SourceCover { Pieces = pieces, Source = source, Flipped = flipped };
            if (simplify == null)
                return cover;
            // the simplification starts with the pieces as its triangles. One that it still holds covers its piece and no
            // other, and no other triangle covers that piece: only the rest needs a search
            List<int> slots = simplify.ResultSlots();
            var own = new int[triangles.Count];
            var kept = new bool[pieces.Count];
            for (int t = 0; t < triangles.Count; ++t) {
                int i = slots[t];
                own[t] = -1;
                if (i < pieces.Count) {
                    Index3i a = from_smallest(triangles[t]), b = from_smallest(pieces[i]);
                    if (a.a == b.a && a.b == b.b && a.c == b.c)
                        own[t] = i;
                }
                if (own[t] >= 0)
                    kept[i] = true;
            }
            cover.Start = new int[triangles.Count + 1];
            cover.Covered = new List<int>(triangles.Count);
            TriangleBoxTree tree = null;
            var rest = new List<int>();
            var near = new List<int>();
            for (int t = 0; t < triangles.Count; ++t) {
                cover.Start[t] = cover.Covered.Count;
                if (own[t] >= 0) {
                    cover.Covered.Add(own[t]);
                    continue;
                }
                Index3i f = triangles[t];
                if (tree == null) {
                    var boxes = new List<AxisAlignedBox3d>();
                    for (int i = 0; i < pieces.Count; ++i) {
                        if (kept[i])
                            continue;
                        rest.Add(i);
                        boxes.Add(point_box(pieces[i]));
                    }
                    tree = new TriangleBoxTree(boxes);
                }
                // (only here: a plane is normalized for each triangle whose group is asked for)
                int group = simplify.group_of(slots[t]);
                near.Clear();
                tree.Query(point_box(f), near);
                foreach (int h in near) {
                    int i = rest[h];
                    if (simplify.GroupOfSource(source[i], flipped[i]) != group)
                        continue;
                    if (pieces_overlap(arr.Triangles[source[i]], f, pieces[i]))
                        cover.Covered.Add(i);
                }
            }
            cover.Start[triangles.Count] = cover.Covered.Count;
            return cover;
        }

        static Index3i from_smallest(Index3i t)
        {
            if (t.a <= t.b && t.a <= t.c)
                return t;
            return t.b <= t.c ? new Index3i(t.b, t.c, t.a) : new Index3i(t.c, t.a, t.b);
        }

        // a box that contains the exact triangle of the three points
        AxisAlignedBox3d point_box(Index3i t)
        {
            var box = AxisAlignedBox3d.Empty;
            for (int k = 0; k < 3; ++k) {
                Vector3d a = arr.Approx(t[k]);
                double e = arr.ApproxError(t[k]);
                double x0, x1, y0, y1, z0, z1;
                ExactPlanarSimplify.box_axis(a.x, e, out x0, out x1);
                ExactPlanarSimplify.box_axis(a.y, e, out y0, out y1);
                ExactPlanarSimplify.box_axis(a.z, e, out z0, out z1);
                box.Contain(new Vector3d(x0, y0, z0));
                box.Contain(new Vector3d(x1, y1, z1));
            }
            return box;
        }

        // whether two triangles of points in the plane of t share an area: no edge of one has the other on its outer side
        bool pieces_overlap(ExactMeshArrangement.InputTriangle t, Index3i a, Index3i b)
        {
            int sa = arr.Orient(t, a.a, a.b, a.c), sb = arr.Orient(t, b.a, b.b, b.c);
            if (sa == 0 || sb == 0)
                return false;
            return separated_by(t, a, sa, b) == false && separated_by(t, b, sb, a) == false;
        }

        bool separated_by(ExactMeshArrangement.InputTriangle t, Index3i a, int sa, Index3i b)
        {
            for (int e = 0; e < 3; ++e) {
                int u = a[e], v = a[(e + 1) % 3];
                if (sa * arr.Orient(t, u, v, b.a) <= 0 && sa * arr.Orient(t, u, v, b.b) <= 0 && sa * arr.Orient(t, u, v, b.c) <= 0)
                    return true;
            }
            return false;
        }

        // the same for triangles with a corner that is no point of the arrangement (the midpoint of a split edge), in one plane
        internal static bool exact_overlap(ExactPoint3[] a, ExactPoint3[] b)
        {
            for (int drop = 0; drop < 3; ++drop) {
                int sa = exact_orient(drop, a[0], a[1], a[2]);
                if (sa == 0)
                    continue;       // (the projection along this axis is a line)
                int sb = exact_orient(drop, b[0], b[1], b[2]);
                return sb != 0 && exact_separated(drop, a, sa, b) == false && exact_separated(drop, b, sb, a) == false;
            }
            return false;
        }

        static bool exact_separated(int drop, ExactPoint3[] a, int sa, ExactPoint3[] b)
        {
            for (int e = 0; e < 3; ++e) {
                ExactPoint3 u = a[e], v = a[(e + 1) % 3];
                if (sa * exact_orient(drop, u, v, b[0]) <= 0 && sa * exact_orient(drop, u, v, b[1]) <= 0 && sa * exact_orient(drop, u, v, b[2]) <= 0)
                    return true;
            }
            return false;
        }

        static int exact_orient(int drop, ExactPoint3 p, ExactPoint3 q, ExactPoint3 r)
        {
            BigInteger px = drop == 0 ? p.Y : p.X, py = drop == 2 ? p.Y : p.Z;
            BigInteger qx = drop == 0 ? q.Y : q.X, qy = drop == 2 ? q.Y : q.Z;
            BigInteger rx = drop == 0 ? r.Y : r.X, ry = drop == 2 ? r.Y : r.Z;
            BigInteger det = px * (qy * r.W - ry * q.W) - py * (qx * r.W - rx * q.W) + p.W * (qx * ry - rx * qy);
            return det.Sign * p.W.Sign * q.W.Sign * r.W.Sign;
        }

        // the rounding of exact points to double: 16 units in the last place of the largest coordinate of the inputs
        double source_slack(PreparedInput[] prepared)
        {
            double m = 0;
            for (int i = 0; i < prepared.Length; ++i) {
                DMesh3 mesh = prepared[i].Source;
                for (int vid = 0; vid < mesh.MaxVertexID; ++vid) {
                    if (mesh.IsVertex(vid) == false)
                        continue;
                    double a = max_abs_vec(mesh.GetVertex(vid));
                    if (a > m)
                        m = a;
                }
            }
            return ldexp_exact(m, -48);
        }

        // Sources of the assembled result. pieceOfTid: per triangle id of result, its triangle of the simplified list (-1: none);
        // splitTids: those that are a part of it (split at a new vertex on an edge)
        SourceMap build_sources(PreparedInput[] prepared, DMesh3 result, SourceCover cover, List<int> pieceOfTid, HashSet<int> splitTids,
            List<int> vertexPoint, List<Index2i> splitPoints)
        {
            var builder = new SourceMap.Builder(result.MaxTriangleID);
            var list = new List<TriangleProvenance>();
            var found = new List<TriangleProvenance>();
            for (int tid = 0; tid < result.MaxTriangleID; ++tid) {
                int t = pieceOfTid == null ? tid : (tid < pieceOfTid.Count ? pieceOfTid[tid] : -1);
                if (result.IsTriangle(tid) == false || t < 0)
                    continue;
                int from = cover.Start == null ? t : cover.Start[t], to = cover.Start == null ? t + 1 : cover.Start[t + 1];
                ExactPoint3[] part = null;
                if (splitTids != null && splitTids.Contains(tid) && to - from > 1) {
                    Index3i tv = result.GetTriangle(tid);
                    part = new[] { exact_of(vertexPoint[tv.a], splitPoints), exact_of(vertexPoint[tv.b], splitPoints), exact_of(vertexPoint[tv.c], splitPoints) };
                }
                found.Clear();
                for (int k = from; k < to; ++k) {
                    int piece = cover.Covered == null ? k : cover.Covered[k];
                    if (part != null) {
                        Index3i f = cover.Pieces[piece];
                        if (exact_overlap(part, new[] { arr.Exact(f.a), arr.Exact(f.b), arr.Exact(f.c) }) == false)
                            continue;
                    }
                    found.Add(provenance_of(prepared, cover.Source[piece], cover.Flipped[piece]));
                }
                // (sorted by input and triangle, each once: many pieces of a merged triangle have the same input triangle)
                if (found.Count > 1)
                    found.Sort(compare_prov);
                list.Clear();
                foreach (TriangleProvenance p in found)
                    if (list.Count == 0 || list[list.Count - 1] != p)
                        list.Add(p);
                builder.Add(tid, list.Count > 0 ? SourceKind.On : SourceKind.Unknown, list);
            }
            return builder.Build(source_slack(prepared));
        }

        // the exact point of a result vertex: an arrangement point, or the midpoint of the edge it was split on
        ExactPoint3 exact_of(int vertexPoint, List<Index2i> splitPoints)
        {
            if (vertexPoint >= 0)
                return arr.Exact(vertexPoint);
            Index2i uv = splitPoints[-2 - vertexPoint];
            ExactPoint3 pu = arr.Exact(uv.a), pv = arr.Exact(uv.b);
            return ExactPoint3.Create(pu.X * pv.W + pv.X * pu.W, pu.Y * pv.W + pv.Y * pu.W, pu.Z * pv.W + pv.Z * pu.W, 2 * pu.W * pv.W);
        }

        // the map and the geometry of the result before SafeRounding's repair
        sealed class SourceSnapshot
        {
            public SourceMap Map;
            public Index3i[] Triangles;      // per triangle id (-1: unused)
            public Vector3d[] Vertices;      // per vertex id
        }

        SourceSnapshot snapshot_sources()
        {
            int maxT = Result.MaxTriangleID;
            var s = new SourceSnapshot { Map = Sources, Triangles = new Index3i[maxT], Vertices = new Vector3d[Result.MaxVertexID] };
            for (int tid = 0; tid < maxT; ++tid)
                s.Triangles[tid] = Result.IsTriangle(tid) ? Result.GetTriangle(tid) : new Index3i(-1, -1, -1);
            for (int vid = 0; vid < s.Vertices.Length; ++vid)
                if (Result.IsVertex(vid))
                    s.Vertices[vid] = Result.GetVertex(vid);
            return s;
        }

        // The map after the repair. A triangle whose corners are within the rounding bound of the corners it had under the
        // same id lies within that distance of the triangle it was (the two are linear in the corners), so it keeps its
        // sources. Any other triangle is On only if one input triangle has all three corners within the bound (the distance
        // to a triangle is convex, so then all of it is); else it is Carried, with the nearest of the candidates
        SourceMap sources_after_rounding(PreparedInput[] prepared, SourceSnapshot before)
        {
            var sources = new DMesh3[prepared.Length];
            for (int i = 0; i < prepared.Length; ++i)
                sources[i] = prepared[i].Source;
            SourceMap old = before.Map;
            double slack = old.Tolerance;
            double length = Rounding != null ? Rounding.MaxLength : 0.0;
            double bound = (length > 0 && length <= double.MaxValue ? length : 0.0) + slack;
            double tolerance = slack;
            var builder = new SourceMap.Builder(Result.MaxTriangleID);
            var list = new List<TriangleProvenance>();
            var cands = new List<TriangleProvenance>();
            var corners = new Vector3d[3];
            // the triangles that keep their sources, and the vertices of the others
            var keeps = new bool[Result.MaxTriangleID];
            var searched = new HashSet<int>();
            for (int tid = 0; tid < Result.MaxTriangleID; ++tid) {
                if (Result.IsTriangle(tid) == false)
                    continue;
                Index3i tv = Result.GetTriangle(tid);
                if (tid < before.Triangles.Length && before.Triangles[tid].a >= 0 && old.Kind(tid) == SourceKind.On) {
                    Index3i was = before.Triangles[tid];
                    double moved = 0;
                    for (int k = 0; k < 3; ++k) {
                        double d = Result.GetVertex(tv[k]).Distance(before.Vertices[was[k]]);
                        if (!(d <= moved))
                            moved = d;
                    }
                    if (moved + slack <= bound) {
                        keeps[tid] = true;
                        if (moved + slack > tolerance)
                            tolerance = moved + slack;
                        continue;
                    }
                }
                for (int k = 0; k < 3; ++k)
                    searched.Add(tv[k]);
            }
            Dictionary<int, List<TriangleProvenance>> atVertex = sources_at_vertices(before, searched);
            List<TriangleProvenance> all = null;
            TriangleBoxTree tree = null;
            var hits = new List<int>();
            for (int tid = 0; tid < Result.MaxTriangleID; ++tid) {
                if (Result.IsTriangle(tid) == false)
                    continue;
                list.Clear();
                if (keeps[tid]) {
                    for (int i = 0; i < old.SourceCount(tid); ++i)
                        list.Add(old.Source(tid, i));
                    builder.Add(tid, SourceKind.On, list);
                    continue;
                }
                Result.GetTriVertices(tid, ref corners[0], ref corners[1], ref corners[2]);
                cands.Clear();
                Index3i tv = Result.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    List<TriangleProvenance> at;
                    if (atVertex.TryGetValue(tv[k], out at))
                        foreach (TriangleProvenance p in at)
                            add_unique_prov(cands, p);
                }
                for (int i = 0; i < old.SourceCount(tid); ++i)
                    add_unique_prov(cands, old.Source(tid, i));
                TriangleProvenance best;
                double distance;
                bool on = best_source(sources, cands, corners, bound, out best, out distance);
                if (!on) {
                    // (none at its vertices: every source near it)
                    if (tree == null) {
                        all = new List<TriangleProvenance>();
                        var unique = new HashSet<TriangleProvenance>();
                        var boxes = new List<AxisAlignedBox3d>();
                        for (int b = 0; b < old.MaxTriangleID; ++b)
                            for (int i = 0; i < old.SourceCount(b); ++i) {
                                TriangleProvenance p = old.Source(b, i);
                                if (unique.Add(p) == false)
                                    continue;
                                all.Add(p);
                                Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
                                sources[p.MeshIndex].GetTriVertices(p.SourceTriangle, ref va, ref vb, ref vc);
                                boxes.Add(label_box(va, vb, vc));
                            }
                        tree = new TriangleBoxTree(boxes);
                    }
                    AxisAlignedBox3d box = label_box(corners[0], corners[1], corners[2]);
                    hits.Clear();
                    tree.Query(new AxisAlignedBox3d(box.Min.x - bound, box.Min.y - bound, box.Min.z - bound, box.Max.x + bound, box.Max.y + bound, box.Max.z + bound), hits);
                    foreach (int h in hits)
                        add_unique_prov(cands, all[h]);
                    on = best_source(sources, cands, corners, bound, out best, out distance);
                }
                if (best.IsValid)
                    list.Add(best);
                if (on && distance + slack > tolerance)
                    tolerance = distance + slack;
                builder.Add(tid, on ? SourceKind.On : (best.IsValid ? SourceKind.Carried : SourceKind.Unknown), list);
            }
            return builder.Build(tolerance < bound ? tolerance : bound);
        }

        // for each of the vertices, the sources of the triangles that had it before the repair
        static Dictionary<int, List<TriangleProvenance>> sources_at_vertices(SourceSnapshot before, HashSet<int> vertices)
        {
            var atVertex = new Dictionary<int, List<TriangleProvenance>>();
            for (int b = 0; b < before.Triangles.Length; ++b) {
                if (before.Triangles[b].a < 0)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    int v = before.Triangles[b][k];
                    if (vertices.Contains(v) == false)
                        continue;
                    List<TriangleProvenance> list;
                    if (atVertex.TryGetValue(v, out list) == false)
                        atVertex[v] = list = new List<TriangleProvenance>();
                    for (int i = 0; i < before.Map.SourceCount(b); ++i)
                        add_unique_prov(list, before.Map.Source(b, i));
                }
            }
            return atVertex;
        }

        // the candidate to name for a triangle: true with one that holds all three corners within bound, else the nearest. Among
        // equals, one that faces the same way, then the lowest input (the rule of coplanar overlaps), then the nearest to the centroid
        static bool best_source(DMesh3[] sources, List<TriangleProvenance> cands, Vector3d[] corners, double bound, out TriangleProvenance best, out double distance)
        {
            best = TriangleProvenance.None;
            distance = double.PositiveInfinity;
            Vector3d p0 = corners[0];
            Vector3d e1 = new Vector3d(corners[1].x - p0.x, corners[1].y - p0.y, corners[1].z - p0.z);
            Vector3d e2 = new Vector3d(corners[2].x - p0.x, corners[2].y - p0.y, corners[2].z - p0.z);
            Vector3d centroid = new Vector3d((e1.x + e2.x) / 3.0, (e1.y + e2.y) / 3.0, (e1.z + e2.z) / 3.0);
            Vector3d normal = scaled_cross(e1, e2);
            bool bestOn = false, bestAligned = false;
            double bestCentroid = double.PositiveInfinity;
            foreach (TriangleProvenance c in cands) {
                double far = 0;
                for (int k = 0; k < 3; ++k) {
                    double d = prov_dist(sources, c, corners[k], Vector3d.Zero);
                    if (!(d <= far))
                        far = d;
                }
                bool on = far <= bound;
                Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
                sources[c.MeshIndex].GetTriVertices(c.SourceTriangle, ref va, ref vb, ref vc);
                Vector3d n = scaled_cross(new Vector3d(vb.x - va.x, vb.y - va.y, vb.z - va.z), new Vector3d(vc.x - va.x, vc.y - va.y, vc.z - va.z));
                if (c.Reversed)
                    n = new Vector3d(-n.x, -n.y, -n.z);
                bool aligned = faces_the_same_way(normal, n);
                double toCentroid = prov_dist(sources, c, p0, centroid);
                bool better;
                if (best.IsValid == false || on != bestOn)
                    better = best.IsValid == false || on;
                else if (aligned != bestAligned)
                    better = aligned;
                else if (on && c.MeshIndex != best.MeshIndex)
                    better = c.MeshIndex < best.MeshIndex;
                else if (toCentroid != bestCentroid)
                    better = toCentroid < bestCentroid;
                else
                    better = compare_prov(c, best) < 0;
                if (better) {
                    best = c;
                    bestOn = on;
                    bestAligned = aligned;
                    bestCentroid = toCentroid;
                    distance = far;
                }
            }
            return bestOn;
        }
    }
}
