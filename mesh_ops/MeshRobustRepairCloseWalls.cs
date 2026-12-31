using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// For the marks of MeshRobustRepair only: what a file of loose triangles holds where walls, or a wall and its copy, lie nearer to each other than the weld of the repair's own reading. That one makes them one wall: a hollow space
    /// between them is filled, and nothing shows it (#4680). No result depends on this reading
    /// </summary>
    internal static class MeshRobustRepairCloseWalls
    {
        // corners this near, as a share of the diagonal, are the same corner (MeshAutoRepair.RelativeRepairTolerance)
        const double SamePlace = 1e-8;
        const double WeldSteps = 100;
        const double BothWays = 1e-4;       // (of the hundredth)

        /// <summary>
        /// the input welded and oriented, with walls that lie nearer to each other than the weld distance kept apart, and without triangles stored a second time a little apart. null for an input that cannot be read
        /// </summary>
        internal static DMesh3 Read(DMesh3 input)
        {
            var open = new bool[input.MaxVertexID];
            bool any = false;
            foreach (int eid in input.BoundaryEdgeIndices()) {
                Index2i ev = input.GetEdgeV(eid);
                any = open[ev.a] = open[ev.b] = true;
            }
            double tol = weld_distance(input, out double[] shortest);
            if (!(tol > 0 && tol < double.PositiveInfinity))
                return null;
            // (corners that lie on each other first; then only what is still open there, farther and farther. At once, two walls nearer than that would be one)
            var rep = new int[input.MaxVertexID];
            foreach (int vid in input.VertexIndices())
                rep[vid] = vid;
            var copy = new bool[input.MaxTriangleID];
            if (any == false)
                find_copies(input, rep, tol, copy);     // (nothing to weld, but a wall can be stored twice)
            double limit = SamePlace * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            if (!(limit > 0 && limit < tol))
                limit = tol;
            for (bool first = true; any; first = false) {
                if (weld_vertices(input, open, shortest, limit, rep) == false)
                    return null;
                // (before the originals reach farther: closed ones do not, and their copies would stay behind as loose sheets)
                if (first)
                    find_copies(input, rep, tol, copy);
                if (limit >= tol || still_open(input, rep, copy, open) == false)
                    break;
                limit = Math.Min(WeldSteps * limit, tol);
            }
            var tris = new List<Index3i>(input.TriangleCount);
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                t = new Index3i(rep[t.a], rep[t.b], rep[t.c]);
                if (copy[tid] == false && t.a != t.b && t.b != t.c && t.a != t.c)
                    tris.Add(t);
            }
            DMesh3 m = MeshRobustRepair.welded_copy(input, rep, tris, null) ?? MeshRobustRepair.welded_copy(input, rep, without_repeats(input, tris), null, true);
            if (m.TriangleCount == 0)
                return null;
            new MeshRepairOrientation(m).OrientComponents();
            return WindingContouring.OrientedCopy(m);
        }

        // the farthest a corner is welded; shortest: the shortest edge at each vertex
        static double weld_distance(DMesh3 input, out double[] shortest)
        {
            // the shortest edge at each vertex: a vertex is welded to another only within a hundredth of it, and of the median of those (the weld
            // distance of MeshAutoRepair is 1e-8 of the diagonal, capped by a hundredth of the median edge; here the hundredth only, so that a soup with
            // noise on its corners is welded too, and local, so that a small part far from the others keeps its vertices)
            int maxV = input.MaxVertexID;
            shortest = new double[maxV];
            for (int i = 0; i < maxV; ++i)
                shortest[i] = double.PositiveInfinity;
            foreach (int eid in input.EdgeIndices()) {
                Index2i ev = input.GetEdgeV(eid);
                double len = input.GetVertex(ev.a).Distance(input.GetVertex(ev.b));
                if (len < shortest[ev.a]) shortest[ev.a] = len;
                if (len < shortest[ev.b]) shortest[ev.b] = len;
            }
            var finite = new List<double>();
            for (int i = 0; i < maxV; ++i)
                if (shortest[i] < double.PositiveInfinity)
                    finite.Add(shortest[i]);
            finite.Sort();
            return finite.Count > 0 ? 0.01 * finite[finite.Count / 2] : 0;
        }

        // each vertex of among that represents itself gets the first one within limit and a hundredth of the shortest edges at both, by the cells of limit. false: cells that a long cannot index, or a vertex that is not finite
        static bool weld_vertices(DMesh3 input, bool[] among, double[] shortest, double limit, int[] rep)
        {
            var cells = new Dictionary<Tuple<long, long, long>, List<int>>();
            foreach (int vid in input.VertexIndices()) {
                if (among[vid] == false || rep[vid] != vid)
                    continue;
                Vector3d p = input.GetVertex(vid);
                if (!(Math.Abs(p.x) < double.PositiveInfinity && Math.Abs(p.y) < double.PositiveInfinity && Math.Abs(p.z) < double.PositiveInfinity))
                    return false;
                if (Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) / limit > 1e18)
                    return false;
                long cx = (long)Math.Floor(p.x / limit), cy = (long)Math.Floor(p.y / limit), cz = (long)Math.Floor(p.z / limit);
                int found = -1;
                for (long dx = -1; dx <= 1 && found < 0; ++dx)
                    for (long dy = -1; dy <= 1 && found < 0; ++dy)
                        for (long dz = -1; dz <= 1 && found < 0; ++dz) {
                            List<int> list;
                            if (cells.TryGetValue(Tuple.Create(cx + dx, cy + dy, cz + dz), out list))
                                foreach (int r in list) {
                                    double d = input.GetVertex(r).Distance(p);
                                    if (d <= limit && d <= 0.01 * Math.Min(shortest[r], shortest[vid])) {
                                        found = r;
                                        break;
                                    }
                                }
                        }
                if (found >= 0) {
                    rep[vid] = found;
                } else {
                    List<int> list;
                    var key = Tuple.Create(cx, cy, cz);
                    if (cells.TryGetValue(key, out list) == false)
                        cells[key] = list = new List<int>();
                    list.Add(vid);
                }
            }
            // (a corner of a loose triangle knows only the edges of that one: without those of the others at its place, the two sides of a thin plate were welded at an opening in its rim)
            foreach (int vid in input.VertexIndices()) {
                rep[vid] = rep[rep[vid]];
                shortest[rep[vid]] = Math.Min(shortest[rep[vid]], shortest[vid]);
            }
            return true;
        }

        // open: the vertices at edges with one triangle once those of one representative are one, without the triangles in left out; false if there are none
        static bool still_open(DMesh3 input, int[] rep, bool[] leftOut, bool[] open)
        {
            Dictionary<Index2i, int> sides = sides_of(input, rep, leftOut, null);
            Array.Clear(open, 0, open.Length);
            bool any = false;
            foreach (KeyValuePair<Index2i, int> e in sides)
                if (e.Value >= 0)
                    any = open[e.Key.a] = open[e.Key.b] = true;
            return any;
        }

        // for each edge of the welded triangles the one triangle at it, or -1 if there are more. Those of equal corners count as one: a triangle and its copy do not close an edge. joined (triangle ids): the triangles at an edge become one piece
        static Dictionary<Index2i, int> sides_of(DMesh3 input, int[] rep, bool[] leftOut, int[] joined)
        {
            var sides = new Dictionary<Index2i, int>();
            var last = joined == null ? null : new Dictionary<Index2i, int>();
            var seen = new HashSet<Index3i>();
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                t = new Index3i(rep[t.a], rep[t.b], rep[t.c]);
                if (leftOut[tid] || t.a == t.b || t.b == t.c || t.a == t.c)
                    continue;
                int low = Math.Min(t.a, Math.Min(t.b, t.c)), high = Math.Max(t.a, Math.Max(t.b, t.c));
                bool one = seen.Add(new Index3i(low, (int)((long)t.a + t.b + t.c - low - high), high));
                for (int j = 0; j < 3; ++j) {
                    Index2i e = MeshRobustRepairPatches.Edge(t, j);
                    if (one)
                        sides[e] = sides.ContainsKey(e) ? -1 : tid;
                    if (last == null)
                        continue;
                    if (last.TryGetValue(e, out int other))
                        joined[root(joined, tid)] = root(joined, other);
                    else
                        last[e] = tid;
                }
            }
            return sides;
        }

        // how far the corners of two triangles that run the same way lie apart: the farthest pair, for the best of the three ways to pair them
        static double corner_distance(Vector3d a, Vector3d b, Vector3d c, Vector3d x, Vector3d y, Vector3d z)
        {
            return Math.Min(Math.Max(a.Distance(x), Math.Max(b.Distance(y), c.Distance(z))), Math.Min(Math.Max(a.Distance(y), Math.Max(b.Distance(z), c.Distance(x))),
                Math.Max(a.Distance(z), Math.Max(b.Distance(x), c.Distance(y)))));
        }

        // copy: the triangles of open pieces that lie within limit and a hundredth of their shortest edge of a triangle of a closed or larger piece and run the same way, and closed pieces all of whose triangles do so
        // beside an earlier closed one: the wall of a hollow space that is stored twice, eg, is none with both. The walls of a hollow space or a thin solid, which are
        // as near to each other, run against each other: such a triangle is a copy only within a millionth of its edge, where no wall is. Of several walls that close (a box in a box) every second one runs the same way again,
        // so a copy also has none that runs against it nearer than the one it repeats (on the other side there can be one, where the wall between has a hole), and no wall between the two, however that is cut into triangles
        static void find_copies(DMesh3 input, int[] rep, double limit, bool[] copy)
        {
            var piece = new int[copy.Length];
            var size = new int[copy.Length];
            var open = new bool[copy.Length];
            for (int i = 0; i < piece.Length; ++i)
                piece[i] = i;
            Dictionary<Index2i, int> sides = sides_of(input, rep, copy, piece);
            foreach (int tid in input.TriangleIndices())
                ++size[piece[tid] = root(piece, tid)];
            foreach (int tid in sides.Values)
                if (tid >= 0)
                    open[piece[tid]] = true;
            bool[] asked = closed_twins(input, piece, size, open, limit, out List<(int, int)> alike);
            foreach (int tid in input.TriangleIndices())
                asked[piece[tid]] |= open[piece[tid]];
            // (cells of the farthest distance asked for: with those of limit, all of a small model beside one far vertex would be in one)
            var near = new double[copy.Length];
            double farthest = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero, x = Vector3d.Zero, y = Vector3d.Zero, z = Vector3d.Zero;
            foreach (int tid in input.TriangleIndices()) {
                if (asked[piece[tid]] == false)
                    continue;
                input.GetTriVertices(tid, ref a, ref b, ref c);
                near[tid] = Math.Min(limit, 0.01 * Math.Min(a.Distance(b), Math.Min(b.Distance(c), c.Distance(a))));
                if (near[tid] > farthest)       // (not for NaN)
                    farthest = near[tid];
            }
            if (!(farthest > 0))
                return;
            var cells = new Dictionary<(long x, long y, long z), List<int>>();
            Func<Vector3d, (long x, long y, long z)> cell = p => ((long)Math.Floor(p.x / farthest), (long)Math.Floor(p.y / farthest), (long)Math.Floor(p.z / farthest));
            foreach (int tid in input.TriangleIndices()) {
                (long, long, long) at = cell(input.GetTriCentroid(tid));
                if (cells.TryGetValue(at, out List<int> list) == false)
                    cells[at] = list = new List<int>();
                list.Add(tid);
            }
            DMeshAABBTree3 tree = null;
            foreach (int tid in input.TriangleIndices()) {
                int of = piece[tid], like = -1;
                if (asked[of] == false)
                    continue;
                input.GetTriVertices(tid, ref a, ref b, ref c);
                (long x, long y, long z) at = cell(input.GetTriCentroid(tid));
                double same = double.PositiveInfinity, against = double.PositiveInfinity;
                for (int k = 0; k < 27 && copy[tid] == false; ++k) {
                    if (cells.TryGetValue((at.x + k % 3 - 1, at.y + k / 3 % 3 - 1, at.z + k / 9 - 1), out List<int> list) == false)
                        continue;
                    foreach (int other in list) {
                        int o = piece[other];
                        bool stays = o != of && (open[o] != open[of] ? open[of] : (open[of] && size[o] > size[of]) || (size[o] == size[of] && o < of));
                        input.GetTriVertices(other, ref x, ref y, ref z);
                        double equal = stays ? corner_distance(a, b, c, x, y, z) : double.PositiveInfinity, turned = corner_distance(a, b, c, x, z, y);
                        if (equal < same) {
                            same = equal;
                            like = other;
                        }
                        against = Math.Min(against, turned);
                        if (open[of] && stays && turned <= BothWays * near[tid]) {
                            copy[tid] = true;
                            break;
                        }
                    }
                }
                if (copy[tid] == false && same <= near[tid] && same <= against)
                    copy[tid] = wall_between(tree = tree ?? new DMeshAABBTree3(input, true), tid, like) == false;
            }
            // (without some of its triangles a closed piece would be open)
            var stay = new bool[copy.Length];
            foreach (int tid in input.TriangleIndices())
                stay[piece[tid]] |= copy[tid] == false && open[piece[tid]] == false;
            // (and the closed pieces all or none: where the outer wall of a hollow body is left out and the copy of its inner wall is cut into other triangles, the file would seem to hold less than one of the two bodies)
            bool all = alike.TrueForAll(p => stay[p.Item1] == false || stay[p.Item2] == false);
            foreach (int tid in input.TriangleIndices())
                copy[tid] &= stay[piece[tid]] == false && (all || open[piece[tid]]);
        }

        // the closed pieces that have as many triangles as another one and, up to limit, the same box: only they can be copies as a whole. alike: the pairs with the same box that run the same way, however many triangles they have
        static bool[] closed_twins(DMesh3 input, int[] piece, int[] size, bool[] open, double limit, out List<(int, int)> alike)
        {
            var twin = new bool[piece.Length];
            alike = new List<(int, int)>();
            var box = new Dictionary<int, AxisAlignedBox3d>();
            foreach (int tid in input.TriangleIndices()) {
                int of = piece[tid];
                if (open[of])
                    continue;
                if (box.TryGetValue(of, out AxisAlignedBox3d b) == false)
                    b = AxisAlignedBox3d.Empty;
                b.Contain(input.GetTriBounds(tid));
                box[of] = b;
            }
            // (in an oblique direction: many equal bodies often stand in rows along the axes. Fewer than four triangles close nothing)
            var along = new Vector3d(1, 0.618, 0.382);
            List<int> pieces = box.Keys.Where(i => size[i] > 3).OrderBy(i => box[i].Min.Dot(along)).ThenBy(i => i).ToList();
            for (int i = 0; i < pieces.Count; ++i)
                for (int j = i + 1; j < pieces.Count; ++j) {
                    AxisAlignedBox3d b = box[pieces[i]], c = box[pieces[j]];
                    if (!(c.Min.Dot(along) - b.Min.Dot(along) <= 2 * limit))
                        break;
                    if ((c.Min - b.Min).MaxAbs <= limit && (c.Max - b.Max).MaxAbs <= limit)
                        alike.Add((pieces[i], pieces[j]));
                }
            if (alike.Count == 0)
                return twin;
            var way = new Dictionary<int, double>();
            foreach ((int i, int j) in alike)
                way[i] = way[j] = 0;
            foreach (int tid in input.TriangleIndices()) {
                if (way.TryGetValue(piece[tid], out double sum) == false)
                    continue;
                Vector3d a = input.GetTriVertex(tid, 0) - box[piece[tid]].Min, b = input.GetTriVertex(tid, 1) - box[piece[tid]].Min, c = input.GetTriVertex(tid, 2) - box[piece[tid]].Min;
                way[piece[tid]] = sum + a.Dot(b.Cross(c));
            }
            alike.RemoveAll(p => !(way[p.Item1] * way[p.Item2] > 0));
            foreach ((int i, int j) in alike)
                if (size[i] == size[j])
                    twin[i] = twin[j] = true;
            return twin;
        }

        // does a triangle that runs against tid lie between it and like? Asked at its middle and near its corners: the wall can have a hole there too
        static bool wall_between(DMeshAABBTree3 tree, int tid, int like)
        {
            DMesh3 m = tree.Mesh;
            Vector3d way = m.GetTriCentroid(like) - m.GetTriCentroid(tid), n = m.GetTriNormal(tid);
            double far = way.Normalize();
            var hits = new List<int>();
            for (int i = 0; i < 4 && far > 0; ++i) {
                double u = i == 0 ? 0.8 : i == 3 ? 1.0 / 3 : 0.1, v = i == 1 ? 0.8 : i == 3 ? 1.0 / 3 : 0.1;
                Vector3d p = m.GetTriBaryPoint(tid, u, v, 1 - u - v);
                hits.Clear();
                tree.FindAllHitTriangles(new Ray3d(p, way, true), hits, far);
                foreach (int hit in hits) {
                    // (not one that lies on either of the two, eg the face of a second body that touches there)
                    Vector3d turned = m.GetTriNormal(hit);
                    double at = turned.Dot(m.GetTriCentroid(hit) - p) / turned.Dot(way);
                    if (turned.Dot(n) < -0.5 && at > 0.001 * far && at < 0.999 * far)
                        return true;
                }
            }
            return false;
        }

        // the welded triangles without those stored more than once, eg a rounding apart: a copy would take the place of another triangle at its edges
        static List<Index3i> without_repeats(DMesh3 input, List<Index3i> tris)
        {
            var loose = new DMesh3(false, false, false);
            foreach (Index3i t in tris)
                loose.AppendTriangle(loose.AppendVertex(input.GetVertex(t.a)), loose.AppendVertex(input.GetVertex(t.b)), loose.AppendVertex(input.GetVertex(t.c)));
            return MeshRobustRepairRepeats.Drop(loose) == 0 ? tris : tris.Where((t, i) => loose.IsTriangle(i)).ToList();
        }

        static int root(int[] joined, int i) { return MeshRobustRepairThickened.root(joined, i); }
    }
}
