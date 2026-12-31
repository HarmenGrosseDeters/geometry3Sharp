// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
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
        const int RimMinCorners = 8;
        const double RimSameCorner = 1e-6;      // of the diagonal of the box of a rim: corners this close are one corner stored twice

        // the number of pairs of rims joined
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
                return 0;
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
                    return 0;
                hits.Clear();
                tree.Query(boxes[i], hits);
                hits.Sort();
                foreach (int k in hits) {
                    if (k <= i)
                        continue;
                    // (the gap of the coarser rim by its edges, of the smaller one by its size: the larger of two edge bounds, the smaller of two size bounds)
                    double gap = Math.Min(RimGapOfEdge * Math.Max(rims[i].MedianEdge, rims[k].MedianEdge), RimGapOfSize * Math.Min(rims[i].Box.DiagonalLength, rims[k].Box.DiagonalLength));
                    if (rims[i].Along(rims[k], gap) == false || rims[k].Along(rims[i], gap) == false)
                        continue;
                    // (the same corners twice is one rim of a surface stored twice, not a second rim with corners of its own)
                    if (rims[i].SameCorners(rims[k]))
                        continue;
                    partner[i] = k;
                    partner[k] = i;
                    ++partners[i];
                    ++partners[k];
                }
            }
            int joined = 0;
            for (int i = 0; i < rims.Count; ++i) {
                // (three or more rims at one place: which two belong together is a guess)
                int k = partner[i];
                if (partners[i] != 1 || partners[k] != 1 || k < i)
                    continue;
                if (join(rims[i], rims[k]))
                    ++joined;
            }
            return joined;
        }

        // a strip from rim a to rim b. Each corner of b has its place along a, at the nearest point of a, and the strip takes the corners of both in the order of
        // these places: so no triangle reaches back over the one before
        bool join(Rim a, Rim b)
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
            public readonly double MedianEdge, Length, MaxGap;
            TriangleBoxTree edges;

            public Rim(DMesh3 mesh, int[] vertices)
            {
                Vertices = vertices;
                int n = vertices.Length;
                Points = new Vector3d[n];
                for (int i = 0; i < n; ++i)
                    Box.Contain(Points[i] = mesh.GetVertex(vertices[i]));
                var lengths = new double[n];
                for (int i = 0; i < n; ++i)
                    Length += lengths[i] = Points[i].Distance(Points[(i + 1) % n]);
                Array.Sort(lengths);
                MedianEdge = lengths[n / 2];
                MaxGap = RimGapOfSize * Box.DiagonalLength;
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
                var hits = new List<int>();
                foreach (Vector3d p in Points) {
                    var query = new AxisAlignedBox3d(p);
                    query.Expand(gap);
                    hits.Clear();
                    other.edges.Query(query, hits);
                    bool near = false;
                    for (int h = 0; h < hits.Count && near == false; ++h)
                        near = segment_distance(p, other.Points[hits[h]], other.Points[(hits[h] + 1) % other.Points.Length]) <= gap;
                    if (near == false)
                        return false;
                }
                return true;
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
