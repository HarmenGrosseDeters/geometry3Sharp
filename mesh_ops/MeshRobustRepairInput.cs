// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: the input's solid, welded and oriented per component
namespace gs
{
    public partial class MeshRobustRepair
    {
        // (full: every triangle is kept, see apply_reported)
        internal static DMesh3 OrientedReference(DMesh3 input, bool full = false)
        {
            DMesh3 welded = WeldedOriented(input, null, full, false, out _);
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        // OrientedReference(input), and per triangle id of the result the id of the triangle of input it comes from (null with a null result)
        internal static DMesh3 OrientedReference(DMesh3 input, out int[] triangleIds)
        {
            var ids = new List<int>();
            DMesh3 welded = WeldedOriented(input, null, false, false, out _, ids);
            triangleIds = welded == null ? null : ids.ToArray();
            // (welded has no unused triangle ids, so its oriented, compacted copy keeps them)
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        DMesh3 oriented_reading(DMesh3 input)
        {
            DMesh3 welded = welded_reading(input, null, false, out _);
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        // the welded, per component consistently oriented mesh of OrientedReference (before the nesting and the global orientation), null for a welded,
        // consistently oriented input
        // touching: three or more triangles meet at an edge after the weld. repeats: triangles were stored twice; then open components that are inside out are turned too
        // triangleIds (not with full): gets per triangle id of the result the id of the input's triangle. keepCopies: see KeepCopiesForTests
        static DMesh3 WeldedOriented(DMesh3 input, Func<bool> cancelF, bool full, bool repeats, out bool touching, List<int> triangleIds = null, bool keepCopies = false)
        {
            touching = false;
            if (input.TriangleCount == 0)
                return null;
            int maxV = input.MaxVertexID;
            var onBoundary = new bool[maxV];
            bool conflict = false;
            foreach (int eid in input.EdgeIndices()) {
                Index2i et = input.GetEdgeT(eid);
                Index2i ev = input.GetEdgeV(eid);
                if (et.b == DMesh3.InvalidID) {
                    onBoundary[ev.a] = onBoundary[ev.b] = true;
                } else if (conflict == false) {
                    Index3i ta = input.GetTriangle(et.a), tb = input.GetTriangle(et.b);
                    conflict = (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                        == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID);
                }
            }
            // (a closed mesh has nothing to weld: the scan above is its gate)
            bool anyBoundary = false;
            foreach (bool b in onBoundary)
                anyBoundary |= b;
            if (anyBoundary == false && conflict == false)
                return null;
            double tol = weld_distance(input, out double[] shortest);
            if (!(tol > 0 && tol < double.PositiveInfinity))
                return null;
            // the vertices on boundary edges. First those that lie on each other (as MeshAutoRepair welds them); then only what is still open there, farther and farther up to the hundredth. At once, the two walls
            // of a hollow space or of a thin solid that are nearer than that became one wall in a file of loose triangles, and what the repair filled between them was not seen (#4680)
            var rep = new int[maxV];
            foreach (int vid in input.VertexIndices())
                rep[vid] = vid;
            bool welded = false, first = true;
            var copy = new bool[input.MaxTriangleID];
            double limit = first_distance(input, tol);
            do {
                limit = Math.Min(limit, tol);
                if (weld_vertices(input, onBoundary, shortest, limit, rep, ref welded) == false)
                    return null;
                limit *= WeldSteps;
                // (before the originals reach farther: closed ones do not, and their copies would stay behind as loose sheets)
                if (first && keepCopies == false)
                    find_copies(input, rep, tol, copy);
                first = false;
            } while (limit < WeldSteps * tol && still_open(input, rep, copy, onBoundary));
            if (welded == false && conflict == false && Array.IndexOf(copy, true) < 0)
                return null;
            var tris = new List<Index3i>(input.TriangleCount);
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                t = new Index3i(rep[t.a], rep[t.b], rep[t.c]);
                if (copy[tid] == false && t.a != t.b && t.b != t.c && t.a != t.c) {
                    tris.Add(t);
                    if (triangleIds != null) triangleIds.Add(tid);
                }
            }
            DMesh3 m = welded_copy(input, rep, tris, null);
            touching = m == null;
            if (touching && without_repeats(input, ref tris, triangleIds))
                m = welded_copy(input, rep, tris, null);
            if (m == null && full == false)
                m = welded_copy(input, rep, tris, null, true, triangleIds);
            else if (m == null) {
                // an edge of three or more triangles (eg solids that touch along a face or an edge): how many each edge has decides which of them share it
                var count = new Dictionary<Index2i, int>();
                foreach (Index3i t in tris)
                    for (int j = 0; j < 3; ++j) {
                        Index2i e = MeshRobustRepairPatches.Edge(t, j);
                        count.TryGetValue(e, out int n);
                        count[e] = n + 1;
                    }
                MeshRobustRepairPatches.Orient(input, tris, count, cancelF);
                m = welded_copy(input, rep, tris, count);
            }
            if (m.TriangleCount == 0)
                return null;
            new MeshRepairOrientation(m).OrientComponents();
            if (repeats)
                MeshRobustRepairPatches.TurnOpenInsideOut(m, cancelF);
            return m;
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

        // the triangles that the reading of the file leaves out as copies of others (find_copies), if they are its only fault (nothing is open without them, as for exact repeats), else null. The repaired mesh is better without them too: welded to the solid, a copy takes the edges
        // of its neighbours, and the repair needs the grid for a file that it repairs exactly without it. Not those that run the other way: they can be the other side of a sheet, or the face at which two solids touch
        static List<int> copies_of(DMesh3 input)
        {
            bool closed = input.IsClosed();
            if (closed && may_have_twins(input) == false)
                return null;
            double tol = weld_distance(input, out double[] shortest);
            if (!(tol > 0 && tol < double.PositiveInfinity))
                return null;
            var open = new bool[input.MaxVertexID];
            foreach (int eid in input.EdgeIndices())
                if (input.GetEdgeT(eid).b == DMesh3.InvalidID) {
                    Index2i ev = input.GetEdgeV(eid);
                    open[ev.a] = open[ev.b] = true;
                }
            var rep = new int[input.MaxVertexID];
            foreach (int vid in input.VertexIndices())
                rep[vid] = vid;
            var copy = new bool[input.MaxTriangleID];
            bool welded = false;
            double limit = first_distance(input, tol);
            if (weld_vertices(input, open, shortest, limit, rep, ref welded) == false)
                return null;
            find_copies(input, rep, tol, copy, false, closed);
            List<int> found = input.TriangleIndices().Where(tid => copy[tid]).ToList();
            if (found.Count == 0)
                return null;
            while (still_open(input, rep, copy, open)) {
                if (limit >= tol)
                    return null;
                limit = Math.Min(WeldSteps * limit, tol);
                if (weld_vertices(input, open, shortest, limit, rep, ref welded) == false)
                    return null;
            }
            return found;
        }

        // corners nearer than this are welded first
        static double first_distance(DMesh3 input, double tol)
        {
            double limit = SamePlace * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            return limit > 0 && limit < tol ? limit : tol;
        }

        // for WeldedOriented: the welded triangles that are stored more than once, eg a rounding apart, as MeshRobustRepairRepeats has them (which drops those of equal corners before). A copy would take the place of
        // another triangle at its edges
        static bool without_repeats(DMesh3 input, ref List<Index3i> tris, List<int> triangleIds)
        {
            var loose = new DMesh3(false, false, false);
            foreach (Index3i t in tris)
                loose.AppendTriangle(loose.AppendVertex(input.GetVertex(t.a)), loose.AppendVertex(input.GetVertex(t.b)), loose.AppendVertex(input.GetVertex(t.c)));
            if (MeshRobustRepairRepeats.Drop(loose) == 0)
                return false;
            var kept = new List<Index3i>(loose.TriangleCount);
            var ids = new List<int>(loose.TriangleCount);
            for (int i = 0; i < tris.Count; ++i)
                if (loose.IsTriangle(i)) {
                    kept.Add(tris[i]);
                    if (triangleIds != null) ids.Add(triangleIds[i]);
                }
            tris = kept;
            if (triangleIds != null) {
                triangleIds.Clear();
                triangleIds.AddRange(ids);
            }
            return true;
        }

        // for WeldedOriented: corners this near, as a share of the diagonal, are the same corner (MeshAutoRepair.RelativeRepairTolerance)
        const double SamePlace = 1e-8;
        const double WeldSteps = 100;

        // each vertex of among that represents itself gets the first one within limit and a hundredth of the shortest edges at both, by the cells of limit. false: cells that a long cannot index, or a vertex that is not finite
        static bool weld_vertices(DMesh3 input, bool[] among, double[] shortest, double limit, int[] rep, ref bool welded)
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
                    welded = true;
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

        const double BothWays = 1e-4;       // (of the hundredth)
        // how far the corners of two triangles that run the same way lie apart: the farthest pair, for the best of the three ways to pair them
        static double corner_distance(Vector3d a, Vector3d b, Vector3d c, Vector3d x, Vector3d y, Vector3d z)
        {
            return Math.Min(Math.Max(a.Distance(x), Math.Max(b.Distance(y), c.Distance(z))), Math.Min(Math.Max(a.Distance(y), Math.Max(b.Distance(z), c.Distance(x))),
                Math.Max(a.Distance(z), Math.Max(b.Distance(x), c.Distance(y)))));
        }

        internal static int root(int[] joined, int i)
        {
            while (joined[i] != i)
                i = joined[i] = joined[joined[i]];
            return i;
        }

        // copy: the triangles of open pieces that lie within limit and a hundredth of their shortest edge of a triangle of a closed or larger piece and run the same way, and closed pieces all of whose triangles do so
        // beside an earlier closed one: the wall of a hollow space that is stored twice, eg, is none with both. The walls of a hollow space or a thin solid, which are
        // as near to each other, run against each other: such a triangle is a copy only within a millionth of its edge, where no wall is. Of several walls that close (a box in a box) every second one runs the same way again,
        // so a copy also has none that runs against it nearer than the one it repeats (on the other side there can be one, where the wall between has a hole), and no wall between the two, however that is cut into triangles
        static void find_copies(DMesh3 input, int[] rep, double limit, bool[] copy, bool bothWays = true, bool wallsOnly = false)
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
            bool[] asked = closed_twins(input, piece, size, open, limit, wallsOnly);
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
                        double alike = stays ? corner_distance(a, b, c, x, y, z) : double.PositiveInfinity, turned = corner_distance(a, b, c, x, z, y);
                        if (alike < same) {
                            same = alike;
                            like = other;
                        }
                        against = Math.Min(against, turned);
                        if (bothWays && open[of] && stays && turned <= BothWays * near[tid]) {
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
            foreach (int tid in input.TriangleIndices())
                copy[tid] &= stay[piece[tid]] == false;
        }

        // for a mesh without open edges, ahead of the reading, which takes a quarter of the time of a clean file: can find_copies find something there? Only if two of its pieces run inward (or have a volume near zero, whose
        // sign depends on the order) and have as many triangles as each other, or if a piece has fewer than four (two triangles back to back, which count as open there)
        static bool may_have_twins(DMesh3 input)
        {
            var piece = new int[input.MaxTriangleID];
            var size = new int[piece.Length];
            var volume = new double[piece.Length];
            var all = new double[piece.Length];
            for (int i = 0; i < piece.Length; ++i)
                piece[i] = i;
            foreach (int eid in input.EdgeIndices()) {
                Index2i t = input.GetEdgeT(eid);
                piece[root(piece, t.a)] = root(piece, t.b);
            }
            foreach (int tid in input.TriangleIndices()) {
                int of = root(piece, tid);
                Vector3d from = input.GetTriVertex(of, 0);
                double v = (input.GetTriVertex(tid, 0) - from).Dot((input.GetTriVertex(tid, 1) - from).Cross(input.GetTriVertex(tid, 2) - from));
                ++size[of];
                volume[of] += v;
                all[of] += Math.Abs(v);
            }
            var sizes = new HashSet<int>();
            for (int i = 0; i < piece.Length; ++i)
                if (size[i] > 0 && (size[i] < 4 || (!(volume[i] > 1e-6 * all[i]) && sizes.Add(size[i]) == false)))
                    return true;
            return false;
        }

        // the closed pieces that have as many triangles as another one and, up to limit, the same box: only they can be copies as a whole. wallsOnly (a file with shared corners throughout): none if no wall of a
        // hollow space is among them. Of two bodies that nearly coincide the union is exact there, and one of them alone is not
        static bool[] closed_twins(DMesh3 input, int[] piece, int[] size, bool[] open, double limit, bool wallsOnly)
        {
            var twin = new bool[piece.Length];
            var box = new Dictionary<int, AxisAlignedBox3d>();
            var volume = new double[wallsOnly ? piece.Length : 0];      // (six times, from the first corner of each piece)
            foreach (int tid in input.TriangleIndices()) {
                int of = piece[tid];
                if (open[of])
                    continue;
                if (box.TryGetValue(of, out AxisAlignedBox3d b) == false)
                    b = AxisAlignedBox3d.Empty;
                b.Contain(input.GetTriBounds(tid));
                box[of] = b;
                if (wallsOnly) {
                    Vector3d from = input.GetTriVertex(of, 0);
                    volume[of] += (input.GetTriVertex(tid, 0) - from).Dot((input.GetTriVertex(tid, 1) - from).Cross(input.GetTriVertex(tid, 2) - from));
                }
            }
            // (in an oblique direction: many equal bodies often stand in rows along the axes. Fewer than four triangles close nothing)
            var along = new Vector3d(1, 0.618, 0.382);
            List<int> pieces = box.Keys.Where(i => size[i] > 3).OrderBy(i => size[i]).ThenBy(i => box[i].Min.Dot(along)).ThenBy(i => i).ToList();
            for (int i = 0; i < pieces.Count; ++i)
                for (int j = i + 1; j < pieces.Count && size[pieces[j]] == size[pieces[i]]; ++j) {
                    AxisAlignedBox3d b = box[pieces[i]], c = box[pieces[j]];
                    if (!(c.Min.Dot(along) - b.Min.Dot(along) <= 2 * limit))
                        break;
                    if ((c.Min - b.Min).MaxAbs <= limit && (c.Max - b.Max).MaxAbs <= limit)
                        twin[pieces[i]] = twin[pieces[j]] = true;
                }
            // (where one is, all go, eg if a whole hollow body is stored twice: with only its inner wall left out the space would lie in two bodies and one wall, and be filled)
            if (wallsOnly && pieces.Any(i => twin[i] && volume[i] < 0) == false)
                Array.Clear(twin, 0, twin.Length);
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

        // the mesh of tris, triangles of representatives (rep) of the input's vertices, for WeldedOriented. Without edgeCount: null if an edge would get
        // three triangles (leaveOut: such a triangle is left out). With it (the triangles per edge) every triangle is kept: at an edge of three or more only two that agree in orientation share
        // it, and a triangle that cannot be attached keeps corners of its own. Left out, the solid would have a hole there
        // ids (one per triangle of tris): the ids of those left out are removed
        static DMesh3 welded_copy(DMesh3 input, int[] rep, List<Index3i> tris, Dictionary<Index2i, int> edgeCount, bool leaveOut = false, List<int> ids = null)
        {
            var m = new DMesh3(false, false, false);
            var newId = new int[input.MaxVertexID];
            foreach (int vid in input.VertexIndices())
                if (rep[vid] == vid)
                    newId[vid] = m.AppendVertex(input.GetVertex(vid));
            int kept = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                int a = newId[t.a], b = newId[t.b], c = newId[t.c];
                bool attach = edgeCount == null
                    || (may_share(m, a, b) && may_share(m, b, c) && may_share(m, c, a));
                if (attach && m.AppendTriangle(a, b, c) >= 0) {
                    if (ids != null) ids[kept++] = ids[i];
                    continue;
                }
                if (leaveOut)
                    continue;
                if (edgeCount == null)
                    return null;
                m.AppendTriangle(m.AppendVertex(m.GetVertex(a)), m.AppendVertex(m.GetVertex(b)), m.AppendVertex(m.GetVertex(c)));
            }
            if (ids != null) ids.RemoveRange(kept, ids.Count - kept);
            return m;
        }

        // may a new triangle that runs from a to b share this edge: not with one that runs the same way
        static bool may_share(DMesh3 m, int a, int b)
        {
            int eid = m.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                return true;
            Index3i other = m.GetTriangle(m.GetEdgeT(eid).a);
            return IndexUtil.find_tri_ordered_edge(a, b, ref other) == DMesh3.InvalidID;
        }
    }
}
