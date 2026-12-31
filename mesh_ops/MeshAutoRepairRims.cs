// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // two rims that run along each other with different corners
    public partial class MeshAutoRepair
    {
        // Two parts of a surface can meet in a rim that each of them has with corners of its own, eg a circle once with 35 and once with 150 points: the chords of
        // the coarse one lie farther from the fine one than any weld reaches. A fill of each rim by itself is a lid across the opening, and two parts closed that way
        // are one solid where the file has a pocket (#4679). So two such rims are joined by a strip of triangles before the holes are filled. No corner moves.
        // (both as shares of the rim itself, so the rest of the model does not decide)
        const double RimGapOfEdge = 0.1;        // of the median edge of the coarser rim: the sagitta of a chord of a circle of n points is about 0.8/n of it
        const double RimGapOfSize = 0.01;       // of the diagonal of the box of the smaller rim: a rim of few long edges may stand well apart
        const double RimGapOfWidth = 0.25;      // of the mean width of the narrower rim (twice its area by its length; a circle: its radius)
        const int RimMinCorners = 4;        // (a square pocket, #1786; a loop of 3 corners is one missing triangle)
        const double RimSameWall = 1e-5;        // of the same: two surfaces this close along a rim are one surface stored twice, whichever way they face, and no thin wall
        const double RimSameCorner = 1e-6;      // of the diagonal of the box of a rim: corners this close are one corner stored twice

        // the number of pairs of rims joined; -1: cancelled
        int join_matching_rims()
        {
            if (ToleranceMode == ToleranceModes.Absolute)
                return 0;       // (the holes of 1.0.324)
            var rims = new List<Rim>();
            foreach (EdgeLoop loop in new MeshBoundaryLoops(Mesh)) {
                if (loop.VertexCount >= RimMinCorners)
                    rims.Add(new Rim(Mesh, loop.Vertices));
            }
            if (rims.Count < 2 || Cancelled())
                return Cancelled() ? -1 : 0;
            var boxes = new List<AxisAlignedBox3d>(rims.Count);
            foreach (Rim r in rims) {
                AxisAlignedBox3d box = r.Box;
                box.Expand(r.MaxGap);
                boxes.Add(box);
            }
            var tree = new TriangleBoxTree(new List<AxisAlignedBox3d>(boxes));
            var partner = new int[rims.Count];
            var partners = new int[rims.Count];
            var hits = new List<int>();
            for (int i = 0; i < rims.Count; ++i) {
                if (Cancelled())
                    return -1;
                hits.Clear();
                tree.Query(boxes[i], hits);
                hits.Sort();
                foreach (int k in hits) {
                    if (k <= i)
                        continue;
                    // (the gap of the coarser rim by its edges, of the smaller one by its size: the larger of two edge bounds, the smaller of two size bounds)
                    double gap = gap_of(rims[i], rims[k]);
                    if (rims[i].Along(rims[k], gap) == false || rims[k].Along(rims[i], gap) == false)
                        continue;
                    // (the same corners twice is one rim of a surface stored twice, not a second rim with corners of its own)
                    if (rims[i].SameCorners(rims[k]) || rims[i].SameSurface(rims[k]))
                        continue;
                    // (a plate that lacks a patch on both sides: each opening gets its own fill)
                    if (rims[i].Faces(rims[k])) {
                        ++partners[i];
                        ++partners[k];
                        continue;
                    }
                    // (a wall stands between them already: the two are a pair, and neither is joined to a third one)
                    if (wall_between(rims[i], rims[k], gap)) {
                        ++partners[i];
                        ++partners[k];
                        continue;
                    }
                    partner[i] = k;
                    partner[k] = i;
                    ++partners[i];
                    ++partners[k];
                }
            }
            int joined = 0;
            Surroundings around = null;
            for (int i = 0; i < rims.Count; ++i) {
                // (three or more rims at one place: which two belong together is a guess)
                int k = partner[i];
                if (partners[i] != 1 || partners[k] != 1 || k < i)
                    continue;
                // (loose sheets inside a solid: joined they would be a plate that is counted a second time, and no opening to the outside is there to keep)
                around = around ?? new Surroundings(Mesh);
                if (around.Inside(rims[i], rims[k]))
                    continue;
                if (join(rims[i], rims[k], gap_of(rims[i], rims[k])))
                    ++joined;
            }
            return joined;
        }

        // do the two rims lie inside a solid that the rest of the mesh makes, ie without the parts that they belong to?
        class Surroundings
        {
            readonly DMesh3 mesh;                       // as it was before the first strip
            readonly DMeshAABBTree3 all;
            readonly int[] part;                        // of each triangle
            readonly List<List<int>> parts = new List<List<int>>();
            readonly Dictionary<int, DMeshAABBTree3> trees = new Dictionary<int, DMeshAABBTree3>();

            public Surroundings(DMesh3 m)
            {
                mesh = new DMesh3(m);
                all = new DMeshAABBTree3(mesh, true);
                part = new int[mesh.MaxTriangleID];
                var todo = new Stack<int>();
                foreach (int start in mesh.TriangleIndices()) {
                    if (part[start] != 0)
                        continue;
                    var list = new List<int>();
                    parts.Add(list);
                    part[start] = parts.Count;
                    todo.Push(start);
                    while (todo.Count > 0) {
                        int t = todo.Pop();
                        list.Add(t);
                        Index3i n = mesh.GetTriNeighbourTris(t);
                        for (int k = 0; k < 3; ++k) {
                            if (n[k] != DMesh3.InvalidID && part[n[k]] == 0) {
                                part[n[k]] = parts.Count;
                                todo.Push(n[k]);
                            }
                        }
                    }
                }
            }

            DMeshAABBTree3 tree_of(int p)
            {
                if (trees.TryGetValue(p, out DMeshAABBTree3 tree) == false)
                    trees[p] = tree = new DMeshAABBTree3(new DSubmesh3(mesh, parts[p - 1]).SubMesh, true);
                return tree;
            }

            // at a few corners of both
            public bool Inside(Rim a, Rim b)
            {
                int pa = part[mesh.VtxTrianglesItr(a.Vertices[0]).First()], pb = part[mesh.VtxTrianglesItr(b.Vertices[0]).First()];
                foreach (Rim rim in new[] { a, b }) {
                    for (int i = 0; i < 4; ++i) {
                        Vector3d p = rim.Points[i * rim.Points.Length / 4];
                        double w = all.FastWindingNumber(p) - tree_of(pa).FastWindingNumber(p) - (pb != pa ? tree_of(pb).FastWindingNumber(p) : 0);
                        // (well inside: beside a torn body the number is between)
                        if (Math.Abs(w) < 0.75)
                            return false;
                    }
                }
                return true;
            }
        }

        static double gap_of(Rim a, Rim b)
        {
            double gap = Math.Min(RimGapOfEdge * Math.Max(a.MedianEdge, b.MedianEdge), RimGapOfSize * Math.Min(a.Box.DiagonalLength, b.Box.DiagonalLength));
            // (a slit: rims farther apart than they are wide are two openings side by side, not the two sides of one)
            return Math.Min(gap, RimGapOfWidth * Math.Min(a.Width, b.Width));
        }

        // does a narrow wall run from one rim to the other somewhere (the side wall of a thin plate whose faces are missing)? A strip would double that wall, and the plate is lost
        bool wall_between(Rim a, Rim b, double gap)
        {
            var others = new HashSet<int>(b.Vertices);
            var todo = new Stack<int>();
            var seen = new HashSet<int>();
            var narrow = new Dictionary<int, bool>();
            bool Narrow(int v)
            {
                if (narrow.TryGetValue(v, out bool near) == false)
                    narrow[v] = near = b.Near(Mesh.GetVertex(v), 2 * gap);
                return near;
            }
            foreach (int v in a.Vertices)
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (seen.Add(t))
                        todo.Push(t);
            while (todo.Count > 0) {
                int t = todo.Pop();
                Index3i tv = Mesh.GetTriangle(t), n = Mesh.GetTriNeighbourTris(t);
                if (Narrow(tv.a) == false || Narrow(tv.b) == false || Narrow(tv.c) == false)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    if (others.Contains(tv[k]))
                        return true;
                    if (n[k] != DMesh3.InvalidID && seen.Add(n[k]))
                        todo.Push(n[k]);
                }
            }
            return false;
        }

        // a strip from rim a to rim b. Each corner of b has its place along a, at the nearest point of a, and the strip takes the corners of both in the order of
        // these places: so no triangle reaches back over the one before
        bool join(Rim a, Rim b, double gap)
        {
            int n = a.Points.Length, m = b.Points.Length;
            var ids = new HashSet<int>(a.Vertices);
            foreach (int v in b.Vertices) {
                if (ids.Contains(v))
                    return false;       // (rims that touch in a corner: a strip would pinch there)
            }
            var atA = new double[n + 1];
            for (int i = 0; i < n; ++i)
                atA[i + 1] = atA[i] + a.Points[i].Distance(a.Points[(i + 1) % n]);
            // (which way round b runs beside a: the areas that the two rims span point the same way or opposite ways)
            int step = a.AreaVector().Dot(b.AreaVector()) < 0 ? -1 : 1;
            var atB = new double[m + 1];
            var order = new int[m];
            // (from the corner of b nearest to the first of a; a place is taken at the end of a that is near the one before, or it starts at the wrong end.
            // A corner whose place lies behind the one before needs nothing: the strip takes the corners of b in their order in any case)
            int b0 = 0;
            for (int j = 1; j < m; ++j) {
                if (a.Points[0].DistanceSquared(b.Points[j]) < a.Points[0].DistanceSquared(b.Points[b0]))
                    b0 = j;
            }
            double length = atA[n];
            for (int j = 0; j < m; ++j) {
                order[j] = ((b0 + step * j) % m + m) % m;
                double at = a.Place(b.Points[order[j]], atA);
                double before = j > 0 ? atB[j - 1] : 0;
                atB[j] = at + length * Math.Round((before - at) / length);
            }
            atB[m] = atB[0] + length;
            // (a rim that passes close to itself: the nearest point of a can lie on the other pass, and the strip would be a fan across the opening)
            for (int j = 0; j < m; ++j) {
                if (Math.Abs(atB[j + 1] - atB[j]) > 2 * b.Points[order[j]].Distance(b.Points[order[(j + 1) % m]]) + 4 * gap)
                    return false;
            }
            var added = new List<int>(n + m);
            int group = Mesh.AllocateTriangleGroup();
            // (each turn takes one corner more of a or of b: n + m triangles, then it ends)
            for (int i = 0, j = 0; i < n || j < m;) {
                int va = a.Vertices[i % n], vb = b.Vertices[order[j % m]];
                // (a is an edge of its triangle from corner to next corner, so the strip runs it the other way)
                Index3i t = j == m || (i < n && atA[i + 1] <= atB[j + 1])
                    ? new Index3i(a.Vertices[++i % n], va, vb)
                    : new Index3i(vb, b.Vertices[order[++j % m]], va);
                int tid = Mesh.AppendTriangle(t, group);
                if (tid < 0) {
                    foreach (int made in added)
                        Mesh.RemoveTriangle(made, false, false);
                    return false;
                }
                added.Add(tid);
            }
            note_fill(added.ToArray());
            return true;
        }

        // a boundary loop, its corners in the order in which the triangles beside it run
        class Rim
        {
            public readonly int[] Vertices;
            public readonly Vector3d[] Points;
            public readonly AxisAlignedBox3d Box = AxisAlignedBox3d.Empty;
            public readonly double MedianEdge, Length, MaxGap, Width;
            readonly Vector3d[] normal, inward;     // of the triangle beside each edge: its normal, and the way from the edge into it
            TriangleBoxTree edges;

            public Rim(DMesh3 mesh, int[] vertices)
            {
                Vertices = vertices;
                int n = vertices.Length;
                Points = new Vector3d[n];
                for (int i = 0; i < n; ++i)
                    Box.Contain(Points[i] = mesh.GetVertex(vertices[i]));
                normal = new Vector3d[n];
                inward = new Vector3d[n];
                for (int i = 0; i < n; ++i) {
                    int eid = mesh.FindEdge(vertices[i], vertices[(i + 1) % n]);
                    normal[i] = mesh.GetTriNormal(mesh.GetEdgeT(eid).a);
                    Vector3d along = (Points[(i + 1) % n] - Points[i]).Normalized, into = mesh.GetVertex(mesh.GetEdgeOpposingV(eid).a) - Points[i];
                    inward[i] = (into - along * into.Dot(along)).Normalized;
                }
                var lengths = new double[n];
                for (int i = 0; i < n; ++i)
                    Length += lengths[i] = Points[i].Distance(Points[(i + 1) % n]);
                Array.Sort(lengths);
                MedianEdge = lengths[n / 2];
                MaxGap = RimGapOfSize * Box.DiagonalLength;
                Width = Length > 0 ? AreaVector().Length / Length : 0;
            }

            // does every corner of this rim lie within gap of an edge of the other one
            public bool Along(Rim other, double gap)
            {
                if (other.edges == null) {
                    int n = other.Points.Length;
                    var boxes = new List<AxisAlignedBox3d>(n);
                    for (int i = 0; i < n; ++i) {
                        var box = new AxisAlignedBox3d(other.Points[i]);
                        box.Contain(other.Points[(i + 1) % n]);
                        boxes.Add(box);
                    }
                    other.edges = new TriangleBoxTree(boxes);
                }
                foreach (Vector3d p in Points) {
                    if (other.Near(p, gap) == false)
                        return false;
                }
                return true;
            }

            // are the two rims two openings in surfaces one behind the other, that a fill each would close? (a thin plate or shell, flat or curved, that lacks a patch on both sides; a window
            // without its side walls looks the same, and the two cannot be told apart. Two rims of one seam differ along their surface, not out of it, and at the mouth of a tube
            // or of a pocket the walls leave the opening upright)
            public bool Faces(Rim other)
            {
                return behind(other) && other.behind(this) || beside(other) && other.beside(this);
            }

            // does the surface go on beside this rim, much as the opening lies, and is the other rim always on the same side of it?
            // (a patch at the edge of a plate still has a face beside a quarter of its rim)
            bool behind(Rim other)
            {
                Vector3d n = AreaVector();
                if (n.Length == 0)
                    return false;
                n = n.Normalized;
                double along = 0, side = 0, off = 0, apart = 0;
                for (int i = 0; i < Points.Length; ++i) {
                    Vector3d mid = (Points[i] + Points[(i + 1) % Points.Length]) * 0.5;
                    double length = Points[i].Distance(Points[(i + 1) % Points.Length]);
                    // (a hole runs the other way round than the edge of a sheet: against its normal)
                    if (normal[i].Dot(n) > -0.6)
                        continue;
                    Vector3d d = other.nearest(mid) - mid;
                    along += length;
                    side += length * d.Dot(normal[i]);
                    off += length * Math.Abs(d.Dot(normal[i]));
                    apart += length * d.Length;
                }
                return along > 0.2 * Length && Math.Abs(side) > 0.8 * off && off > 0.1 * apart;
            }

            Vector3d nearest(Vector3d p)
            {
                Vector3d best = Points[0];
                for (int i = 0; i < Points.Length; ++i) {
                    Vector3d a = Points[i], d = Points[(i + 1) % Points.Length] - a;
                    double len = d.LengthSquared;
                    Vector3d q = a + d * (len > 0 ? MathUtil.Clamp((p - a).Dot(d) / len, 0, 1) : 0);
                    if (p.DistanceSquared(q) < p.DistanceSquared(best))
                        best = q;
                }
                return best;
            }

            // does the surface beside this rim go on around the opening, and that beside the other rim leave its own the same way? (the two sides of a seam leave it to opposite sides,
            // and the walls of a pocket or a tube do not go on around the mouth. A patch at the edge of a plate still has a face beside a quarter of its rim)
            bool beside(Rim other)
            {
                int n = Points.Length;
                Vector3d centre = Vector3d.Zero;
                foreach (Vector3d p in Points)
                    centre += p;
                centre /= n;
                double along = 0;
                for (int i = 0; i < n; ++i) {
                    Vector3d mid = (Points[i] + Points[(i + 1) % n]) * 0.5;
                    if (inward[i].Dot((mid - centre).Normalized) > 0.2 && inward[i].Dot(other.inward[other.nearest_edge(mid)]) > 0.8)
                        along += Points[i].Distance(Points[(i + 1) % n]);
                }
                return along > 0.2 * Length;
            }

            int nearest_edge(Vector3d p)
            {
                double best = double.MaxValue;
                int k = 0;
                for (int i = 0; i < Points.Length; ++i) {
                    double distance = segment_distance(p, Points[i], Points[(i + 1) % Points.Length]);
                    if (distance < best) {
                        best = distance;
                        k = i;
                    }
                }
                return k;
            }

            // (Along has built the tree)
            public bool Near(Vector3d p, double gap)
            {
                var query = new AxisAlignedBox3d(p);
                query.Expand(gap);
                var hits = new List<int>();
                edges.Query(query, hits);
                foreach (int h in hits) {
                    if (segment_distance(p, Points[h], Points[(h + 1) % Points.Length]) <= gap)
                        return true;
                }
                return false;
            }

            // has each corner a corner of the other rim at its place, and the other none more
            public bool SameCorners(Rim other)
            {
                if (other.Points.Length != Points.Length)
                    return false;
                double near = RimSameCorner * Box.DiagonalLength;
                foreach (Vector3d p in Points) {
                    bool found = false;
                    for (int i = 0; i < other.Points.Length && found == false; ++i)
                        found = p.DistanceSquared(other.Points[i]) <= near * near;
                    if (found == false)
                        return false;
                }
                return true;
            }

            // do the triangles beside the two rims lie on each other and face the same way, along most of this rim? Then the other surface is a copy of this one with other corners
            // (the two walls of a thin part face opposite ways, and two parts that meet leave the rim to different sides).
            public bool SameSurface(Rim other)
            {
                double copy = 0, near = RimSameWall * Box.DiagonalLength;
                int n = Points.Length;
                for (int i = 0; i < n; ++i) {
                    Vector3d mid = (Points[i] + Points[(i + 1) % n]) * 0.5;
                    double best = double.MaxValue;
                    int k = 0;
                    for (int j = 0; j < other.Points.Length; ++j) {
                        Vector3d a = other.Points[j], d = other.Points[(j + 1) % other.Points.Length] - a;
                        double len = d.LengthSquared, t = len > 0 ? MathUtil.Clamp((mid - a).Dot(d) / len, 0, 1) : 0;
                        Vector3d q = a + d * t;
                        if (mid.DistanceSquared(q) < best) {
                            best = mid.DistanceSquared(q);
                            k = j;
                        }
                    }
                    if (inward[i].Dot(other.inward[k]) > 0.8 && (best <= near * near || normal[i].Dot(other.normal[k]) > 0.8))
                        copy += Points[i].Distance(Points[(i + 1) % n]);
                }
                return copy > 0.5 * Length;
            }

            static double segment_distance(Vector3d p, Vector3d a, Vector3d b)
            {
                Vector3d d = b - a;
                double len = d.LengthSquared;
                double t = len > 0 ? MathUtil.Clamp((p - a).Dot(d) / len, 0, 1) : 0;
                return p.Distance(a + d * t);
            }

            // the arc length at the point of this rim nearest to p (at: the arc length at each corner)
            public double Place(Vector3d p, double[] at)
            {
                double best = double.MaxValue, place = 0;
                int n = Points.Length;
                for (int i = 0; i < n; ++i) {
                    Vector3d a = Points[i], d = Points[(i + 1) % n] - a;
                    double len = d.LengthSquared;
                    double t = len > 0 ? MathUtil.Clamp((p - a).Dot(d) / len, 0, 1) : 0;
                    double distance = p.DistanceSquared(a + d * t);
                    if (distance < best) {
                        best = distance;
                        place = at[i] + t * (at[i + 1] - at[i]);
                    }
                }
                return place;
            }

            public Vector3d AreaVector()
            {
                Vector3d sum = Vector3d.Zero;
                for (int i = 1; i + 1 < Points.Length; ++i)
                    sum += (Points[i] - Points[0]).Cross(Points[i + 1] - Points[0]);
                return sum;
            }
        }
    }
}
