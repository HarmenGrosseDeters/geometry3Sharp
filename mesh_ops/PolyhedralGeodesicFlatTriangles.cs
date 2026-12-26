// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// A copy of a mesh without its triangles that have no area (#3930, GEODESICS_PROOFS.md A.21). Such a triangle (a, b, m), m on the line from a to b, only says that the edge ab is also the line a-m-b. Flipping
    /// ab gives the neighbour (a, b, d) split at m, on a border the triangle is left out: the surface stays the same set of points with the same gluing, so every distance on it stays the same.
    /// Vertices keep their ids. Whether three points are on one line is decided exactly.
    /// </summary>
    internal sealed class FlatTriangleSplit
    {
        public readonly DMesh3 Source, Mesh;
        readonly int exp;
        readonly bool[] flat;                       // of Source: without area
        readonly int[] root;                        // the triangle of Source with an area that a triangle of Mesh is a part of
        readonly int[] group;                       // union-find: triangles without area that were flipped with each other
        readonly Dictionary<int, List<int>> beside = new Dictionary<int, List<int>>();      // per group: the triangles with an area it was flipped into, or lies on where it was left out
        readonly Dictionary<int, List<int>> parts = new Dictionary<int, List<int>>();       // per split triangle of Source: its parts in Mesh

        FlatTriangleSplit(DMesh3 source)
        {
            Source = source; Mesh = new DMesh3(source, false, false, false, false);
            exp = gs.IntrinsicTriangulation.EdgeExponent(source);
            int n = source.MaxTriangleID; flat = new bool[n]; root = new int[n]; group = new int[n];
            for (int t = 0; t < n; ++t) root[t] = group[t] = t;
        }

        /// <summary> null where a triangle without area stays: with two corners at one place, folded onto another one, or where the new edge exists already </summary>
        public static FlatTriangleSplit Of(DMesh3 source)
        {
            var s = new FlatTriangleSplit(source); var todo = new Queue<int>();
            foreach (int t in source.TriangleIndices()) if (s.OnOneLine(t)) { s.flat[t] = true; s.root[t] = -1; todo.Enqueue(t); }
            while (todo.Count > 0) {
                int t = todo.Dequeue();
                if (!s.Mesh.IsTriangle(t) || s.root[t] >= 0) continue;
                if (!s.Remove(t)) return null;
                if (s.Mesh.IsTriangle(t) && s.root[t] < 0) todo.Enqueue(t);       // (another one had to go first, or it got shorter)
            }
            foreach (int t in s.Mesh.TriangleIndices())
                if (s.root[t] != t || source.GetTriangle(t) != s.Mesh.GetTriangle(t)) { if (!s.parts.TryGetValue(s.root[t], out List<int> p)) s.parts[s.root[t]] = p = new List<int>(); p.Add(t); }
            return s;
        }

        // One flip, or one triangle left out: of t, or of a triangle without area next to it that has a longer edge
        bool Remove(int t)
        {
            for (; ; ) {
                if (!Longest(t, out int e, out int m)) return false;
                Index2i et = Mesh.GetEdgeT(e); int o = et.a == t ? et.b : et.a;
                if (o < 0) return LeaveOut(t, e);
                if (root[o] < 0) {
                    // both on one line: flipped only where the edge is the longest of both, so the new edges are shorter, and this ends
                    if (!Longest(o, out int f, out _)) return false;
                    if (f != e) { t = o; continue; }
                    beside.TryGetValue(Find(o), out List<int> with); int a = Find(t), b = Find(o);
                    if (Mesh.FlipEdge(e, out _) != MeshResult.Ok) return false;
                    if (a != b) { group[b] = a; if (with != null) foreach (int r in with) Beside(a, r); }
                    return true;
                }
                if (Mesh.FlipEdge(e, out _) != MeshResult.Ok) return false;
                root[t] = root[o]; Beside(Find(t), root[o]);
                return true;
            }
        }

        // t has its longest edge e on a border: its two other edges become the border
        bool LeaveOut(int t, int e)
        {
            Index3i te = Mesh.GetTriEdges(t); var next = new List<int>();
            for (int k = 0; k < 3; ++k) {
                if (te[k] == e) continue;
                Index2i et = Mesh.GetEdgeT(te[k]); int o = et.a == t ? et.b : et.a;
                if (o < 0) return false;            // (nothing would be left of that edge)
                next.Add(o);
            }
            foreach (int o in next) {
                int a = Find(t), b = Find(o);
                if (root[o] >= 0) Beside(a, root[o]);
                else if (a != b) { beside.TryGetValue(b, out List<int> with); group[b] = a; if (with != null) foreach (int r in with) Beside(a, r); }
            }
            return Mesh.RemoveTriangle(t, false) == MeshResult.Ok;
        }

        int Find(int t) { while (group[t] != t) t = group[t] = group[group[t]]; return t; }
        void Beside(int g, int r) { if (!beside.TryGetValue(g, out List<int> with)) beside[g] = with = new List<int>(); if (!with.Contains(r)) with.Add(r); }

        Vector3d At(int v) { Vector3d p = Source.GetVertex(v); return new Vector3d(ExactPoint3.ScaleB(p.x, -exp), ExactPoint3.ScaleB(p.y, -exp), ExactPoint3.ScaleB(p.z, -exp)); }

        bool OnOneLine(int t) { Index3i v = Source.GetTriangle(t); return OnOneLine(At(v.a), At(v.b), At(v.c)); }
        static bool OnOneLine(in Vector3d a, in Vector3d b, in Vector3d c) =>
            ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) == 0 && ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z)) == 0 &&
            ExactPredicates.Orient2d(new Vector2d(a.z, a.x), new Vector2d(b.z, b.x), new Vector2d(c.z, c.x)) == 0;

        // the longest edge of a triangle of Mesh whose corners are on one line, and the corner between its ends; false if two corners are at one place
        bool Longest(int t, out int edge, out int middle)
        {
            Index3i v = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t); edge = middle = -1;
            for (int k = 0; k < 3; ++k) {
                Vector3d a = At(v[k]), b = At(v[(k + 1) % 3]), m = At(v[(k + 2) % 3]);
                if (a == b || b == m || m == a) return false;
                if (Between(a, b, m)) { edge = te[k]; middle = v[(k + 2) % 3]; }
            }
            return edge >= 0;
        }
        // for points on one line
        static bool Between(in Vector3d a, in Vector3d b, in Vector3d m) =>
            Math.Min(a.x, b.x) <= m.x && m.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= m.y && m.y <= Math.Max(a.y, b.y) && Math.Min(a.z, b.z) <= m.z && m.z <= Math.Max(a.z, b.z);

        /// <summary> the triangle of Mesh that contains the point of the triangle t of Source, and the point's coordinates there </summary>
        public int Locate(int t, Vector3d barycentric, out Vector3d inPart)
        {
            inPart = barycentric;
            if (!flat[t] && !parts.ContainsKey(t)) return t;
            Index3i tv = Source.GetTriangle(t); Vector3d p = barycentric.x * At(tv.a) + barycentric.y * At(tv.b) + barycentric.z * At(tv.c);
            int best = -1; double least = double.PositiveInfinity;
            foreach (int r in flat[t] ? beside[Find(t)] : new List<int> { t }) {
                if (!parts.TryGetValue(r, out List<int> of)) of = new List<int> { r };
                foreach (int s in of) {
                    Index3i v = Mesh.GetTriangle(s);
                    var d = new DistPoint3Triangle3(p, new Triangle3d(At(v.a), At(v.b), At(v.c))); double q = d.GetSquared();
                    if (q < least) { least = q; best = s; inPart = d.TriangleBaryCoords; }
                }
            }
            return best;
        }

        /// <summary> a path on Mesh as one on Source: without the points where it only goes from one part of a triangle to another, there it is straight </summary>
        public void Translate(PolyhedralGeodesicPath path)
        {
            var points = new List<SurfacePathPoint>(); var faces = new List<int>(); int n = path.Points.Count;
            for (int i = 0; i < n; ++i) {
                SurfacePathPoint p = path.Points[i];
                if (p.Edge >= 0) {
                    int before = root[path.Faces[i - 1]], after = root[path.Faces[i]];
                    if (before == after) continue;
                    p = OnSource(p, before);
                }
                if (i > 0) faces.Add(root[path.Faces[i - 1]]);
                points.Add(p);
            }
            path.Points = points; path.Faces = faces;
        }

        // the same place on the edge of the triangle r of Source that contains the edge of Mesh
        SurfacePathPoint OnSource(SurfacePathPoint p, int r)
        {
            Index2i ev = Mesh.GetEdgeV(p.Edge); Index3i te = Source.GetTriEdges(r);
            for (int k = 0; k < 3; ++k) {
                Index2i sv = Source.GetEdgeV(te[k]);
                if (sv == ev) { p.Edge = te[k]; return p; }
                Vector3d a = At(sv.a), b = At(sv.b), u = At(ev.a), v = At(ev.b);
                if (!On(a, b, u, sv, ev.a) || !On(a, b, v, sv, ev.b)) continue;
                double whole = (b - a).Length, from = (u - a).Length, to = (v - a).Length;
                p.Edge = te[k]; p.T = Math.Min(Math.Max((from + p.T * (to - from)) / whole, 0), 1);
                return p;
            }
            throw new InvalidOperationException("PolyhedralGeodesicDistance: a split edge without its edge");      // (every part of the border of r is on one of its edges)
        }
        static bool On(in Vector3d a, in Vector3d b, in Vector3d m, Index2i ends, int v) => v == ends.a || v == ends.b || (OnOneLine(a, b, m) && Between(a, b, m));
    }

    public sealed partial class PolyhedralGeodesicDistance
    {
        bool withoutArea;                           // the run met a triangle that has no area for certain
        FlatTriangleSplit split; PolyhedralGeodesicDistance onSplit;    // of a mesh with triangles without area: the run on the copy without them
        internal bool SplitFlatTriangles { get; set; } = true;          // (for the tests)

        PolyhedralGeodesicStatus RunOnSplit(List<int> given)
        {
            var g = onSplit = new PolyhedralGeodesicDistance(split.Mesh) {
                MaxDistance = MaxDistance, MaxWindows = MaxWindows, CancelRequested = CancelRequested, SecondAttempt = SecondAttempt, SplitFlatTriangles = false,
                PauseVisits = PauseVisits, PauseVisitsPerWindow = PauseVisitsPerWindow, PauseWorkPerVisit = PauseWorkPerVisit, BeforeCheck = BeforeCheck,
                SecondWorkPerVertex = SecondWorkPerVertex, SecondWorkLeast = SecondWorkLeast, SecondWorkMost = SecondWorkMost, SecondMostVertices = SecondMostVertices, WorkFollowsMaxWindows = WorkFollowsMaxWindows
            };
            g.Compute(given);
            Distance = g.Distance; NearestSource = g.NearestSource; MaxErrorBound = g.MaxErrorBound; UnreachedVertices = g.UnreachedVertices; Windows = g.Windows; Proven = g.Proven;
            WindowVisits = g.WindowVisits; Pauses = g.Pauses; SecondWork = g.SecondWork; LastCheck = g.LastCheck; FirstRunReplaced = g.FirstRunReplaced; Merges = g.Merges; Absorbed = g.Absorbed;
            return g.Status;
        }

        PolyhedralGeodesicPath PathOnSplit(int targetVertex) => FromSplit(onSplit.TracePath(targetVertex));

        PolyhedralGeodesicPath PathOnSplit(int triangle, Vector3d barycentric)
        {
            var w = new Vector3d(Math.Max(barycentric.x, 0), Math.Max(barycentric.y, 0), Math.Max(barycentric.z, 0)); w /= w.x + w.y + w.z;
            PolyhedralGeodesicPath res = onSplit.TracePath(split.Locate(triangle, w, out Vector3d inPart), inPart);
            int last = res.Points.Count - 1;
            if (res.Status == PolyhedralGeodesicPathStatus.Ok) {
                Index3i tri = Mesh.GetTriangle(triangle); Vector3d a = Mesh.GetVertex(tri.a);
                res.Points[last] = new SurfacePathPoint { Position = a + w.y * (Mesh.GetVertex(tri.b) - a) + w.z * (Mesh.GetVertex(tri.c) - a), Vertex = -1, Edge = -1, T = 0, Face = triangle };
            }
            return FromSplit(res);
        }

        PolyhedralGeodesicPath FromSplit(PolyhedralGeodesicPath res)
        {
            if (res.Status == PolyhedralGeodesicPathStatus.Ok) {
                split.Translate(res);
                double length = 0;
                for (int i = 0; i < res.Points.Count; ++i) {
                    SurfacePathPoint p = res.Points[i];
                    if (p.Edge >= 0) { Index2i ev = Mesh.GetEdgeV(p.Edge); Vector3d a = Mesh.GetVertex(ev.a); p.Position = a + p.T * (Mesh.GetVertex(ev.b) - a); res.Points[i] = p; }
                    if (i > 0) length += Down(p.Position - res.Points[i - 1].Position).Length;
                }
                res.Length = Up(length);
            } else { res.Points.RemoveAll(p => p.Vertex < 0); res.Faces.Clear(); }      // (no path; the edges are those of the copy)
            return res;
        }
    }
}
