using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using gs;

namespace geometry3Sharp.Tests.BugHuntG6.T3
{
    /// <summary>
    /// Completely independent oracle for Bug Hunt Wave T3 (Reducer, PartitionedReducer, Remesher,
    /// RemesherPro, CertifiedRemesher, RemeshQualityPass, GuardedRemesh, RegionRemesher).
    /// Shares ZERO geometry, distance, BVH, topology, winding, angle, or intersection code with the library
    /// (reads only raw vertex positions, triangle index triples, group IDs, normals, colors, UVs, and public
    /// report fields from DMesh3 / result objects).
    /// </summary>
    public static class T3IndependentOracle
    {
        sealed class LongKeyEq : IEqualityComparer<long>
        {
            public static readonly LongKeyEq Instance = new LongKeyEq();
            public bool Equals(long a, long b) => a == b;
            public int GetHashCode(long x)
            {
                ulong z = unchecked((ulong)x);
                z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9UL;
                z = (z ^ (z >> 27)) * 0x94d049bb133111ebUL;
                return unchecked((int)(z ^ (z >> 31)));
            }
        }

        // ---- Independent Vector Math ----
        static Vector3d Sub(Vector3d a, Vector3d b) => new Vector3d(a.x - b.x, a.y - b.y, a.z - b.z);
        static Vector3d Add(Vector3d a, Vector3d b) => new Vector3d(a.x + b.x, a.y + b.y, a.z + b.z);
        static Vector3d Scale(Vector3d a, double s) => new Vector3d(a.x * s, a.y * s, a.z * s);
        static double Dot(Vector3d a, Vector3d b) => a.x * b.x + a.y * b.y + a.z * b.z;
        static Vector3d Cross(Vector3d a, Vector3d b) =>
            new Vector3d(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
        static double LenSq(Vector3d a) => a.x * a.x + a.y * a.y + a.z * a.z;
        static double Len(Vector3d a) => Math.Sqrt(LenSq(a));
        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);
        static bool IsFinite(Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        public sealed class TriData
        {
            public readonly int Id;
            public readonly int Va, Vb, Vc;
            public readonly int GroupId;
            public readonly Vector3d A, B, C;
            public readonly double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            public readonly Vector3d Normal;
            public readonly double Area;
            public readonly double MinAngleDeg;

            public TriData(int id, int va, int vb, int vc, int gid, Vector3d a, Vector3d b, Vector3d c)
            {
                Id = id; Va = va; Vb = vb; Vc = vc; GroupId = gid;
                A = a; B = b; C = c;
                MinX = Math.Min(a.x, Math.Min(b.x, c.x));
                MaxX = Math.Max(a.x, Math.Max(b.x, c.x));
                MinY = Math.Min(a.y, Math.Min(b.y, c.y));
                MaxY = Math.Max(a.y, Math.Max(b.y, c.y));
                MinZ = Math.Min(a.z, Math.Min(b.z, c.z));
                MaxZ = Math.Max(a.z, Math.Max(b.z, c.z));
                Vector3d ab = Sub(b, a), ac = Sub(c, a), bc = Sub(c, b);
                Vector3d cr = Cross(ab, ac);
                double len = Len(cr);
                Area = 0.5 * len;
                Normal = len > 0 ? Scale(cr, 1.0 / len) : Vector3d.Zero;

                // Order-independent atan2 interior angles (degrees)
                double angA = AngleDeg(ab, ac);
                double angB = AngleDeg(Scale(ab, -1.0), bc);
                double angC = AngleDeg(Scale(ac, -1.0), Scale(bc, -1.0));
                MinAngleDeg = Math.Min(angA, Math.Min(angB, angC));
            }

            static double AngleDeg(Vector3d u, Vector3d v)
            {
                double cy = Len(Cross(u, v));
                double cx = Dot(u, v);
                if (cy == 0.0 && cx == 0.0) return 0.0;
                return Math.Atan2(cy, cx) * (180.0 / Math.PI);
            }
        }

        struct BvhNode
        {
            public double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            public int Left;  // >= 0 child; < 0 -(start+1) leaf
            public int Right; // >= 0 child; leaf count
        }

        public struct ClosestHit
        {
            public double DistSq;
            public int TriIndex;
            public Vector3d Point;
            public double W0, W1, W2; // barycentric weights on TriData (A, B, C)
        }

        public sealed class TriMeshData
        {
            public readonly TriData[] Tris;
            public readonly int[] SortedByMinX;
            public readonly Vector3d Min;
            public readonly Vector3d Max;
            public readonly double Diag;
            public readonly bool HasGroups;
            public readonly bool HasNormals;
            public readonly bool HasColors;
            public readonly bool HasUVs;
            public readonly Dictionary<int, Vector3f> VertexNormals;
            public readonly Dictionary<int, Vector3f> VertexColors;
            public readonly Dictionary<int, Vector2f> VertexUVs;
            public readonly Dictionary<int, Vector3d> Vertices;
            public readonly HashSet<long> UndirectedEdges;

            readonly BvhNode[] bvhNodes;
            readonly int[] bvhOrder;
            [ThreadStatic] static int[] tStack;

            public TriMeshData(DMesh3 mesh, bool buildBvh = true)
            {
                HasGroups = mesh.HasTriangleGroups;
                HasNormals = mesh.HasVertexNormals;
                HasColors = mesh.HasVertexColors;
                HasUVs = mesh.HasVertexUVs;

                Vertices = new Dictionary<int, Vector3d>(mesh.VertexCount);
                VertexNormals = HasNormals ? new Dictionary<int, Vector3f>(mesh.VertexCount) : null;
                VertexColors = HasColors ? new Dictionary<int, Vector3f>(mesh.VertexCount) : null;
                VertexUVs = HasUVs ? new Dictionary<int, Vector2f>(mesh.VertexCount) : null;
                UndirectedEdges = new HashSet<long>(LongKeyEq.Instance);

                var list = new List<TriData>(mesh.TriangleCount);
                double loX = double.PositiveInfinity, loY = double.PositiveInfinity, loZ = double.PositiveInfinity;
                double hiX = double.NegativeInfinity, hiY = double.NegativeInfinity, hiZ = double.NegativeInfinity;

                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i tv = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    int gid = HasGroups ? mesh.GetTriangleGroup(tid) : 0;
                    var td = new TriData(tid, tv.a, tv.b, tv.c, gid, a, b, c);
                    list.Add(td);

                    loX = Math.Min(loX, td.MinX); loY = Math.Min(loY, td.MinY); loZ = Math.Min(loZ, td.MinZ);
                    hiX = Math.Max(hiX, td.MaxX); hiY = Math.Max(hiY, td.MaxY); hiZ = Math.Max(hiZ, td.MaxZ);

                    int[] vs = { tv.a, tv.b, tv.c };
                    Vector3d[] ps = { a, b, c };
                    for (int k = 0; k < 3; ++k) {
                        int vid = vs[k];
                        if (!Vertices.ContainsKey(vid)) {
                            Vertices[vid] = ps[k];
                            if (HasNormals) VertexNormals[vid] = mesh.GetVertexNormal(vid);
                            if (HasColors) VertexColors[vid] = mesh.GetVertexColor(vid);
                            if (HasUVs) VertexUVs[vid] = mesh.GetVertexUV(vid);
                        }
                        int u = vs[k], w = vs[(k + 1) % 3];
                        int lo = u < w ? u : w, hi = u < w ? w : u;
                        UndirectedEdges.Add(((long)lo << 32) | (uint)hi);
                    }
                }

                Tris = list.ToArray();
                Min = Tris.Length > 0 ? new Vector3d(loX, loY, loZ) : Vector3d.Zero;
                Max = Tris.Length > 0 ? new Vector3d(hiX, hiY, hiZ) : Vector3d.Zero;
                Diag = Tris.Length > 0 ? Math.Max(Len(Sub(Max, Min)), 1e-30) : 0.0;

                SortedByMinX = new int[Tris.Length];
                bvhOrder = new int[Tris.Length];
                for (int i = 0; i < Tris.Length; ++i) { SortedByMinX[i] = i; bvhOrder[i] = i; }
                Array.Sort(SortedByMinX, (i, j) => Tris[i].MinX.CompareTo(Tris[j].MinX));

                if (buildBvh && Tris.Length > 0) {
                    var nodes = new List<BvhNode>(Math.Max(1, Tris.Length / 2));
                    BuildBvh(0, Tris.Length, nodes);
                    bvhNodes = nodes.ToArray();
                } else {
                    bvhNodes = new BvhNode[0];
                }
            }

            int BuildBvh(int start, int count, List<BvhNode> nodes)
            {
                double loX = double.PositiveInfinity, loY = double.PositiveInfinity, loZ = double.PositiveInfinity;
                double hiX = double.NegativeInfinity, hiY = double.NegativeInfinity, hiZ = double.NegativeInfinity;
                for (int i = start; i < start + count; ++i) {
                    TriData t = Tris[bvhOrder[i]];
                    if (t.MinX < loX) loX = t.MinX; if (t.MaxX > hiX) hiX = t.MaxX;
                    if (t.MinY < loY) loY = t.MinY; if (t.MaxY > hiY) hiY = t.MaxY;
                    if (t.MinZ < loZ) loZ = t.MinZ; if (t.MaxZ > hiZ) hiZ = t.MaxZ;
                }
                int idx = nodes.Count;
                nodes.Add(default(BvhNode));
                if (count <= 8) {
                    nodes[idx] = new BvhNode {
                        MinX = loX, MaxX = hiX, MinY = loY, MaxY = hiY, MinZ = loZ, MaxZ = hiZ,
                        Left = -(start + 1), Right = count
                    };
                    return idx;
                }
                double dx = hiX - loX, dy = hiY - loY, dz = hiZ - loZ;
                int axis = (dx >= dy && dx >= dz) ? 0 : (dy >= dz ? 1 : 2);
                double pivot = axis == 0 ? (loX + hiX) : (axis == 1 ? (loY + hiY) : (loZ + hiZ));
                int lo = start, hi = start + count - 1;
                while (lo <= hi) {
                    TriData t = Tris[bvhOrder[lo]];
                    double c = axis == 0 ? (t.MinX + t.MaxX) : (axis == 1 ? (t.MinY + t.MaxY) : (t.MinZ + t.MaxZ));
                    if (c < pivot) lo++;
                    else { int tmp = bvhOrder[lo]; bvhOrder[lo] = bvhOrder[hi]; bvhOrder[hi] = tmp; hi--; }
                }
                int half = lo - start;
                if (half <= 0 || half >= count) half = count / 2;
                int left = BuildBvh(start, half, nodes);
                int right = BuildBvh(start + half, count - half, nodes);
                nodes[idx] = new BvhNode {
                    MinX = loX, MaxX = hiX, MinY = loY, MaxY = hiY, MinZ = loZ, MaxZ = hiZ,
                    Left = left, Right = right
                };
                return idx;
            }

            static double NodeDistSq(Vector3d p, ref BvhNode n)
            {
                double dx = p.x < n.MinX ? n.MinX - p.x : (p.x > n.MaxX ? p.x - n.MaxX : 0.0);
                double dy = p.y < n.MinY ? n.MinY - p.y : (p.y > n.MaxY ? p.y - n.MaxY : 0.0);
                double dz = p.z < n.MinZ ? n.MinZ - p.z : (p.z > n.MaxZ ? p.z - n.MaxZ : 0.0);
                return dx * dx + dy * dy + dz * dz;
            }

            static double BoxMinDistSq(Vector3d p, TriData t)
            {
                double dx = p.x < t.MinX ? t.MinX - p.x : (p.x > t.MaxX ? p.x - t.MaxX : 0.0);
                double dy = p.y < t.MinY ? t.MinY - p.y : (p.y > t.MaxY ? p.y - t.MaxY : 0.0);
                double dz = p.z < t.MinZ ? t.MinZ - p.z : (p.z > t.MaxZ ? p.z - t.MaxZ : 0.0);
                return dx * dx + dy * dy + dz * dz;
            }

            /// <summary>100% exact closest point + barycentric coords via independent BVH branch-and-bound.</summary>
            public ClosestHit ExactClosest(Vector3d p)
            {
                var best = new ClosestHit { DistSq = double.PositiveInfinity, TriIndex = -1 };
                if (bvhNodes.Length == 0) return best;
                int[] stack = tStack ?? (tStack = new int[128]);
                int top = 0;
                stack[top++] = 0;
                while (top > 0) {
                    int ni = stack[--top];
                    BvhNode node = bvhNodes[ni];
                    if (NodeDistSq(p, ref node) >= best.DistSq) continue;
                    if (node.Left < 0) {
                        int start = -(node.Left + 1), end = start + node.Right;
                        for (int i = start; i < end; ++i) {
                            int ti = bvhOrder[i];
                            TriData t = Tris[ti];
                            if (BoxMinDistSq(p, t) < best.DistSq) {
                                double d2 = PointTriangleClosest(p, t.A, t.B, t.C, out Vector3d q, out double w0, out double w1, out double w2);
                                if (d2 < best.DistSq) {
                                    best.DistSq = d2;
                                    best.TriIndex = ti;
                                    best.Point = q;
                                    best.W0 = w0; best.W1 = w1; best.W2 = w2;
                                }
                            }
                        }
                    } else {
                        if (top + 2 >= stack.Length) { Array.Resize(ref stack, stack.Length * 2); tStack = stack; }
                        double dl = NodeDistSq(p, ref bvhNodes[node.Left]);
                        double dr = NodeDistSq(p, ref bvhNodes[node.Right]);
                        if (dl < dr) {
                            if (dr < best.DistSq) stack[top++] = node.Right;
                            if (dl < best.DistSq) stack[top++] = node.Left;
                        } else {
                            if (dl < best.DistSq) stack[top++] = node.Left;
                            if (dr < best.DistSq) stack[top++] = node.Right;
                        }
                    }
                }
                return best;
            }

            public double ExactMinDist(Vector3d p) => Math.Sqrt(ExactClosest(p).DistSq);

            /// <summary>Find all triangles within distTol of p (used to test group/UV borders unambiguously).</summary>
            public void CollectWithin(Vector3d p, double distTol, List<int> outIndices)
            {
                outIndices.Clear();
                if (bvhNodes.Length == 0) return;
                double tolSq = distTol * distTol;
                int[] stack = tStack ?? (tStack = new int[128]);
                int top = 0;
                stack[top++] = 0;
                while (top > 0) {
                    BvhNode node = bvhNodes[stack[--top]];
                    if (NodeDistSq(p, ref node) > tolSq) continue;
                    if (node.Left < 0) {
                        int start = -(node.Left + 1), end = start + node.Right;
                        for (int i = start; i < end; ++i) {
                            int ti = bvhOrder[i];
                            TriData t = Tris[ti];
                            if (BoxMinDistSq(p, t) <= tolSq) {
                                double d2 = PointTriangleClosest(p, t.A, t.B, t.C, out _, out _, out _, out _);
                                if (d2 <= tolSq) outIndices.Add(ti);
                            }
                        }
                    } else {
                        if (top + 2 >= stack.Length) { Array.Resize(ref stack, stack.Length * 2); tStack = stack; }
                        stack[top++] = node.Left;
                        stack[top++] = node.Right;
                    }
                }
            }
        }

        // Ericson exact point-to-triangle closest point + barycentric weights
        public static double PointTriangleClosest(
            Vector3d p, Vector3d a, Vector3d b, Vector3d c,
            out Vector3d q, out double w0, out double w1, out double w2)
        {
            Vector3d ab = Sub(b, a), ac = Sub(c, a), ap = Sub(p, a);
            double d1 = Dot(ab, ap), d2 = Dot(ac, ap);
            if (d1 <= 0.0 && d2 <= 0.0) { q = a; w0 = 1; w1 = 0; w2 = 0; return LenSq(Sub(p, a)); }

            Vector3d bp = Sub(p, b);
            double d3 = Dot(ab, bp), d4 = Dot(ac, bp);
            if (d3 >= 0.0 && d4 <= d3) { q = b; w0 = 0; w1 = 1; w2 = 0; return LenSq(Sub(p, b)); }

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                double v = d1 / (d1 - d3);
                w0 = 1.0 - v; w1 = v; w2 = 0.0;
                q = Add(a, Scale(ab, v));
                return LenSq(Sub(p, q));
            }

            Vector3d cp = Sub(p, c);
            double d5 = Dot(ab, cp), d6 = Dot(ac, cp);
            if (d6 >= 0.0 && d5 <= d6) { q = c; w0 = 0; w1 = 0; w2 = 1; return LenSq(Sub(p, c)); }

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                double w = d2 / (d2 - d6);
                w0 = 1.0 - w; w1 = 0.0; w2 = w;
                q = Add(a, Scale(ac, w));
                return LenSq(Sub(p, q));
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                w0 = 0.0; w1 = 1.0 - w; w2 = w;
                q = Add(b, Scale(Sub(c, b), w));
                return LenSq(Sub(p, q));
            }

            double denom = 1.0 / (va + vb + vc);
            double vv = vb * denom, ww = vc * denom;
            w0 = 1.0 - vv - ww; w1 = vv; w2 = ww;
            q = Add(a, Add(Scale(ab, vv), Scale(ac, ww)));
            return LenSq(Sub(p, q));
        }

        public static double PointSegmentDist(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = Sub(b, a);
            double l2 = LenSq(ab);
            if (l2 <= 0.0) return Len(Sub(p, a));
            double t = MathUtil.Clamp(Dot(Sub(p, a), ab) / l2, 0.0, 1.0);
            return Len(Sub(p, Add(a, Scale(ab, t))));
        }

        // ---- Independent Topology & Volume & Angles ----
        public sealed class ComponentInfo
        {
            public List<int> TriIndices = new List<int>();
            public bool IsClosed;
            public int BoundaryLoops;
            public int VertexCount;
            public int EdgeCount;
            public int EulerCharacteristic;
            public int Genus;
            public double SignedVolume;
            public double Area;
        }

        public sealed class TopologyReport
        {
            public bool HasNonFinite;
            public bool HasRepeatedVertInTri;
            public int DuplicateDirectedEdges;
            public int OpenBoundaryEdges;
            public int NonManifoldEdges;
            public int BowtieVertices;
            public int BoundaryLoopCount;
            public int ComponentCount;
            public int TotalEuler;
            public double TotalSignedVolume;
            public double TotalArea;
            public double MinAngleDeg;
            public int ZeroAreaTriangles;
            public int NearDegenerateTriangles;
            public List<ComponentInfo> Components = new List<ComponentInfo>();
            public string FirstDefect = "";

            public bool IsManifold => !HasNonFinite && !HasRepeatedVertInTri && DuplicateDirectedEdges == 0 && NonManifoldEdges == 0 && BowtieVertices == 0;
            public bool IsClosedManifold => IsManifold && OpenBoundaryEdges == 0 && Components.Count > 0;
        }

        public static TopologyReport AnalyzeTopology(DMesh3 mesh, TriMeshData data)
        {
            var rep = new TopologyReport { MinAngleDeg = 180.0 };
            if (mesh == null || data.Tris.Length == 0) {
                rep.FirstDefect = "empty mesh";
                rep.MinAngleDeg = 0.0;
                return rep;
            }

            int n = data.Tris.Length;
            double degAreaFloor = 1e-12 * data.Diag * data.Diag;
            var directed = new Dictionary<long, int>(n * 3, LongKeyEq.Instance);
            var edgeToTris = new Dictionary<long, List<int>>(n * 2, LongKeyEq.Instance);
            var vtxTris = new Dictionary<int, List<Index3i>>(mesh.VertexCount);
            var boundaryNext = new Dictionary<int, List<int>>();

            for (int i = 0; i < n; ++i) {
                TriData td = data.Tris[i];
                if (!IsFinite(td.A) || !IsFinite(td.B) || !IsFinite(td.C)) {
                    rep.HasNonFinite = true;
                    if (rep.FirstDefect == "") rep.FirstDefect = $"non-finite vertex in tri {td.Id}";
                }
                if (td.Va == td.Vb || td.Vb == td.Vc || td.Vc == td.Va) {
                    rep.HasRepeatedVertInTri = true;
                    if (rep.FirstDefect == "") rep.FirstDefect = $"repeated vertex in tri {td.Id}";
                }
                if (td.Area <= 0.0) rep.ZeroAreaTriangles++;
                else if (td.Area < degAreaFloor) rep.NearDegenerateTriangles++;
                if (td.MinAngleDeg < rep.MinAngleDeg) rep.MinAngleDeg = td.MinAngleDeg;

                var tv = new Index3i(td.Va, td.Vb, td.Vc);
                int[] vs = { td.Va, td.Vb, td.Vc };
                for (int k = 0; k < 3; ++k) {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    if (!vtxTris.TryGetValue(u, out List<Index3i> vt)) vtxTris[u] = vt = new List<Index3i>(6);
                    vt.Add(tv);

                    long dk = ((long)u << 32) | (uint)v;
                    directed.TryGetValue(dk, out int dc);
                    if (dc >= 1) {
                        rep.DuplicateDirectedEdges++;
                        if (rep.FirstDefect == "") rep.FirstDefect = $"duplicate directed edge ({u},{v})";
                    }
                    directed[dk] = dc + 1;

                    int lo = u < v ? u : v, hi = u < v ? v : u;
                    long uk = ((long)lo << 32) | (uint)hi;
                    if (!edgeToTris.TryGetValue(uk, out List<int> et)) edgeToTris[uk] = et = new List<int>(2);
                    et.Add(i);
                }
            }

            foreach (var kv in edgeToTris) {
                int cnt = kv.Value.Count;
                int u = (int)(kv.Key >> 32), v = (int)(uint)kv.Key;
                if (cnt == 1) {
                    rep.OpenBoundaryEdges++;
                    // Find directed orientation of this boundary edge
                    TriData td = data.Tris[kv.Value[0]];
                    int a = u, b = v;
                    if ((td.Va == v && td.Vb == u) || (td.Vb == v && td.Vc == u) || (td.Vc == v && td.Va == u)) { a = v; b = u; }
                    if (!boundaryNext.TryGetValue(a, out List<int> bn)) boundaryNext[a] = bn = new List<int>(1);
                    bn.Add(b);
                } else if (cnt > 2) {
                    rep.NonManifoldEdges++;
                    if (rep.FirstDefect == "") rep.FirstDefect = $"non-manifold edge ({u},{v}) valence={cnt}";
                }
            }

            // Bowtie check (multiple edge-connected fans at one vertex)
            foreach (var kv in vtxTris) {
                int v = kv.Key;
                List<Index3i> tris = kv.Value;
                var next = new Dictionary<int, int>(tris.Count);
                var prev = new Dictionary<int, int>(tris.Count);
                bool multiFan = false;
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i t = tris[i];
                    int a, b;
                    if (t.a == v) { a = t.b; b = t.c; }
                    else if (t.b == v) { a = t.c; b = t.a; }
                    else { a = t.a; b = t.b; }
                    if (next.ContainsKey(a) || prev.ContainsKey(b)) { multiFan = true; break; }
                    next[a] = b; prev[b] = a;
                }
                if (!multiFan) {
                    // Count connected chains / cycles in fan graph
                    var seen = new HashSet<int>();
                    int chains = 0;
                    foreach (int s in next.Keys) {
                        if (seen.Contains(s)) continue;
                        // Walk backward to start of open chain if any
                        int cur = s;
                        while (prev.TryGetValue(cur, out int pr) && pr != s && !seen.Contains(pr)) cur = pr;
                        chains++;
                        int c2 = cur;
                        while (next.TryGetValue(c2, out int nx)) {
                            seen.Add(c2);
                            c2 = nx;
                            if (seen.Contains(c2)) break;
                        }
                        seen.Add(c2);
                    }
                    if (chains > 1) multiFan = true;
                }
                if (multiFan) {
                    rep.BowtieVertices++;
                    if (rep.FirstDefect == "") rep.FirstDefect = $"bowtie vertex {v}";
                }
            }

            // Trace connected components & per-component boundary loops, Euler, genus, volume
            var vis = new bool[n];
            var q = new Queue<int>();
            var visitedBndEdges = new HashSet<long>(LongKeyEq.Instance);
            for (int i = 0; i < n; ++i) {
                if (vis[i]) continue;
                vis[i] = true;
                q.Enqueue(i);
                var ci = new ComponentInfo { IsClosed = true };
                var cVerts = new HashSet<int>();
                var cEdges = new HashSet<long>(LongKeyEq.Instance);
                var cBndStart = new List<int>();
                Vector3d origin = data.Tris[i].A;
                double vol6 = 0.0;

                while (q.Count > 0) {
                    int cur = q.Dequeue();
                    ci.TriIndices.Add(cur);
                    TriData td = data.Tris[cur];
                    ci.Area += td.Area;
                    vol6 += Dot(Sub(td.A, origin), Cross(Sub(td.B, origin), Sub(td.C, origin)));
                    cVerts.Add(td.Va); cVerts.Add(td.Vb); cVerts.Add(td.Vc);

                    int[] vs = { td.Va, td.Vb, td.Vc };
                    for (int k = 0; k < 3; ++k) {
                        int u = vs[k], v = vs[(k + 1) % 3];
                        int lo = u < v ? u : v, hi = u < v ? v : u;
                        long uk = ((long)lo << 32) | (uint)hi;
                        cEdges.Add(uk);
                        List<int> nbrs = edgeToTris[uk];
                        if (nbrs.Count == 1) {
                            ci.IsClosed = false;
                            cBndStart.Add(u);
                        }
                        for (int m = 0; m < nbrs.Count; ++m) {
                            int nb = nbrs[m];
                            if (!vis[nb]) { vis[nb] = true; q.Enqueue(nb); }
                        }
                    }
                }

                // Count boundary loops in this component
                int loops = 0;
                for (int bi = 0; bi < cBndStart.Count; ++bi) {
                    int s = cBndStart[bi];
                    if (!boundaryNext.TryGetValue(s, out List<int> nxs)) continue;
                    foreach (int nx0 in nxs) {
                        long ek0 = ((long)s << 32) | (uint)nx0;
                        if (!visitedBndEdges.Add(ek0)) continue;
                        loops++;
                        int curV = nx0;
                        while (boundaryNext.TryGetValue(curV, out List<int> nextList)) {
                            int chosen = -1;
                            for (int m = 0; m < nextList.Count; ++m) {
                                long ek = ((long)curV << 32) | (uint)nextList[m];
                                if (visitedBndEdges.Add(ek)) { chosen = nextList[m]; break; }
                            }
                            if (chosen < 0) break;
                            curV = chosen;
                        }
                    }
                }

                ci.BoundaryLoops = loops;
                ci.VertexCount = cVerts.Count;
                ci.EdgeCount = cEdges.Count;
                ci.EulerCharacteristic = ci.VertexCount - ci.EdgeCount + ci.TriIndices.Count;
                ci.Genus = (2 - ci.EulerCharacteristic - ci.BoundaryLoops) / 2;
                ci.SignedVolume = vol6 / 6.0;
                rep.Components.Add(ci);
                rep.BoundaryLoopCount += loops;
                rep.TotalEuler += ci.EulerCharacteristic;
                rep.TotalSignedVolume += ci.SignedVolume;
                rep.TotalArea += ci.Area;
            }
            rep.ComponentCount = rep.Components.Count;
            return rep;
        }

        // ---- Independent Two-Way Exact Brute-Force Distance (10 points per triangle) ----
        static void FillTenSamples(TriData t, Vector3d[] buf)
        {
            Vector3d a = t.A, b = t.B, c = t.C;
            buf[0] = a; buf[1] = b; buf[2] = c;
            buf[3] = Scale(Add(a, b), 0.5);
            buf[4] = Scale(Add(b, c), 0.5);
            buf[5] = Scale(Add(c, a), 0.5);
            buf[6] = Scale(Add(Add(a, b), c), 1.0 / 3.0);
            buf[7] = Add(Scale(a, 0.6), Add(Scale(b, 0.2), Scale(c, 0.2)));
            buf[8] = Add(Scale(b, 0.6), Add(Scale(c, 0.2), Scale(a, 0.2)));
            buf[9] = Add(Scale(c, 0.6), Add(Scale(a, 0.2), Scale(b, 0.2)));
        }

        public static double MaxDirectedDistance(TriMeshData from, TriMeshData to, out Vector3d worstPt, out int worstTriId)
        {
            double maxD = 0.0;
            Vector3d wp = Vector3d.Zero;
            int wt = -1;
            object lck = new object();
            Parallel.For(0, from.Tris.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 },
                () => new Vector3d[10],
                (i, _, buf) => {
                    TriData t = from.Tris[i];
                    FillTenSamples(t, buf);
                    double localMax = 0.0;
                    Vector3d localPt = Vector3d.Zero;
                    for (int s = 0; s < 10; ++s) {
                        double d = to.ExactMinDist(buf[s]);
                        if (d > localMax) { localMax = d; localPt = buf[s]; }
                    }
                    if (localMax > 0.0) {
                        lock (lck) {
                            if (localMax > maxD) { maxD = localMax; wp = localPt; wt = t.Id; }
                        }
                    }
                    return buf;
                },
                _ => { });
            worstPt = wp;
            worstTriId = wt;
            return maxD;
        }

        // ---- Independent Lazy-Exact BigInteger Self-Intersection Scan (NO triangle-count skip!) ----
        public sealed class ExactIntersectionReport
        {
            public int CrossingPairs;
            public int CoplanarOverlapPairs;
            public int SharedEdgeOverlapPairs;
            public string FirstDetail = "";
            public int TotalIntersections => CrossingPairs + CoplanarOverlapPairs + SharedEdgeOverlapPairs;
        }

        struct BigRat3
        {
            public readonly BigInteger X, Y, Z;
            public BigRat3(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
            public static BigRat3 operator -(BigRat3 a, BigRat3 b) => new BigRat3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static BigRat3 Cross(BigRat3 a, BigRat3 b) => new BigRat3(
                a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
            public static BigInteger Dot(BigRat3 a, BigRat3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public bool IsZero => X.IsZero && Y.IsZero && Z.IsZero;
        }

        static void DoubleToDyadic(double d, out BigInteger mant, out int exp)
        {
            if (d == 0.0) { mant = BigInteger.Zero; exp = 0; return; }
            long bits = BitConverter.DoubleToInt64Bits(d);
            bool neg = bits < 0;
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & 0xFFFFFFFFFFFFFL;
            if (rawExp == 0) { mant = new BigInteger(frac); exp = -1074; }
            else { mant = new BigInteger(frac | (1L << 52)); exp = rawExp - 1075; }
            if (neg) mant = -mant;
        }

        static void PairToExact(TriData ti, TriData tj, out BigRat3[] A, out BigRat3[] B)
        {
            Vector3d[] pts = { ti.A, ti.B, ti.C, tj.A, tj.B, tj.C };
            int minExp = int.MaxValue;
            for (int k = 0; k < 6; ++k) {
                if (pts[k].x != 0) { DoubleToDyadic(pts[k].x, out _, out int e); if (e < minExp) minExp = e; }
                if (pts[k].y != 0) { DoubleToDyadic(pts[k].y, out _, out int e); if (e < minExp) minExp = e; }
                if (pts[k].z != 0) { DoubleToDyadic(pts[k].z, out _, out int e); if (e < minExp) minExp = e; }
            }
            if (minExp == int.MaxValue) minExp = 0;
            var ex = new BigRat3[6];
            for (int k = 0; k < 6; ++k) {
                DoubleToDyadic(pts[k].x, out BigInteger mx, out int exx);
                DoubleToDyadic(pts[k].y, out BigInteger my, out int exy);
                DoubleToDyadic(pts[k].z, out BigInteger mz, out int exz);
                ex[k] = new BigRat3(
                    mx.IsZero ? BigInteger.Zero : (mx << (exx - minExp)),
                    my.IsZero ? BigInteger.Zero : (my << (exy - minExp)),
                    mz.IsZero ? BigInteger.Zero : (mz << (exz - minExp)));
            }
            A = new[] { ex[0], ex[1], ex[2] };
            B = new[] { ex[3], ex[4], ex[5] };
        }

        static int Orient3dExact(BigRat3 a, BigRat3 b, BigRat3 c, BigRat3 d) =>
            BigRat3.Dot(BigRat3.Cross(b - a, c - a), d - a).Sign;

        static int Orient2dProj(BigRat3 a, BigRat3 b, BigRat3 c, int drop)
        {
            BigInteger ax, ay, bx, by, cx, cy;
            if (drop == 0) { ax = a.Y; ay = a.Z; bx = b.Y; by = b.Z; cx = c.Y; cy = c.Z; }
            else if (drop == 1) { ax = a.Z; ay = a.X; bx = b.Z; by = b.X; cx = c.Z; cy = c.X; }
            else { ax = a.X; ay = a.Y; bx = b.X; by = b.Y; cx = c.X; cy = c.Y; }
            return ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)).Sign;
        }

        static bool OnSeg2d(BigRat3 a, BigRat3 b, BigRat3 p, int drop)
        {
            BigInteger ax, ay, bx, by, px, py;
            if (drop == 0) { ax = a.Y; ay = a.Z; bx = b.Y; by = b.Z; px = p.Y; py = p.Z; }
            else if (drop == 1) { ax = a.Z; ay = a.X; bx = b.Z; by = b.X; px = p.Z; py = p.X; }
            else { ax = a.X; ay = a.Y; bx = b.X; by = b.Y; px = p.X; py = p.Y; }
            return px >= BigInteger.Min(ax, bx) && px <= BigInteger.Max(ax, bx) &&
                   py >= BigInteger.Min(ay, by) && py <= BigInteger.Max(ay, by);
        }

        static bool SegSeg2d(BigRat3 p1, BigRat3 p2, BigRat3 q1, BigRat3 q2, int drop, bool strict)
        {
            int o1 = Orient2dProj(p1, p2, q1, drop), o2 = Orient2dProj(p1, p2, q2, drop);
            int o3 = Orient2dProj(q1, q2, p1, drop), o4 = Orient2dProj(q1, q2, p2, drop);
            if (o1 * o2 < 0 && o3 * o4 < 0) return true;
            if (strict) return false;
            if (o1 == 0 && OnSeg2d(p1, p2, q1, drop)) return true;
            if (o2 == 0 && OnSeg2d(p1, p2, q2, drop)) return true;
            if (o3 == 0 && OnSeg2d(q1, q2, p1, drop)) return true;
            if (o4 == 0 && OnSeg2d(q1, q2, p2, drop)) return true;
            return false;
        }

        static bool PtInTri2d(BigRat3 a, BigRat3 b, BigRat3 c, BigRat3 p, int drop, bool strict)
        {
            int o1 = Orient2dProj(a, b, p, drop), o2 = Orient2dProj(b, c, p, drop), o3 = Orient2dProj(c, a, p, drop);
            if (strict) return (o1 > 0 && o2 > 0 && o3 > 0) || (o1 < 0 && o2 < 0 && o3 < 0);
            return !((o1 > 0 || o2 > 0 || o3 > 0) && (o1 < 0 || o2 < 0 || o3 < 0));
        }

        static bool CoplanarOverlap(BigRat3[] t1, BigRat3[] t2, BigRat3 n, int sharedPosCount)
        {
            BigInteger ax = BigInteger.Abs(n.X), ay = BigInteger.Abs(n.Y), az = BigInteger.Abs(n.Z);
            int drop = (ax >= ay && ax >= az) ? 0 : (ay >= az ? 1 : 2);
            if (sharedPosCount == 0) {
                for (int i = 0; i < 3; ++i)
                    if (PtInTri2d(t1[0], t1[1], t1[2], t2[i], drop, false) ||
                        PtInTri2d(t2[0], t2[1], t2[2], t1[i], drop, false)) return true;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (SegSeg2d(t1[i], t1[(i + 1) % 3], t2[j], t2[(j + 1) % 3], drop, false)) return true;
                return false;
            }
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (SegSeg2d(t1[i], t1[(i + 1) % 3], t2[j], t2[(j + 1) % 3], drop, true)) return true;
            BigRat3 c1 = new BigRat3(t1[0].X + t1[1].X + t1[2].X, t1[0].Y + t1[1].Y + t1[2].Y, t1[0].Z + t1[1].Z + t1[2].Z);
            BigRat3 c2 = new BigRat3(t2[0].X + t2[1].X + t2[2].X, t2[0].Y + t2[1].Y + t2[2].Y, t2[0].Z + t2[1].Z + t2[2].Z);
            var s1 = new[] { new BigRat3(t1[0].X * 3, t1[0].Y * 3, t1[0].Z * 3), new BigRat3(t1[1].X * 3, t1[1].Y * 3, t1[1].Z * 3), new BigRat3(t1[2].X * 3, t1[2].Y * 3, t1[2].Z * 3) };
            var s2 = new[] { new BigRat3(t2[0].X * 3, t2[0].Y * 3, t2[0].Z * 3), new BigRat3(t2[1].X * 3, t2[1].Y * 3, t2[1].Z * 3), new BigRat3(t2[2].X * 3, t2[2].Y * 3, t2[2].Z * 3) };
            return PtInTri2d(s1[0], s1[1], s1[2], c2, drop, true) || PtInTri2d(s2[0], s2[1], s2[2], c1, drop, true);
        }

        static bool SegTriExact(BigRat3 p, BigRat3 q, BigRat3[] tri)
        {
            int op = Orient3dExact(tri[0], tri[1], tri[2], p);
            int oq = Orient3dExact(tri[0], tri[1], tri[2], q);
            if ((op > 0 && oq > 0) || (op < 0 && oq < 0)) return false;
            if (op == 0 && oq == 0) return false;
            int e0 = Orient3dExact(p, q, tri[0], tri[1]);
            int e1 = Orient3dExact(p, q, tri[1], tri[2]);
            int e2 = Orient3dExact(p, q, tri[2], tri[0]);
            if (op > 0 || oq < 0) return e0 >= 0 && e1 >= 0 && e2 >= 0;
            return e0 <= 0 && e1 <= 0 && e2 <= 0;
        }

        static bool FastSeparatedByPlane(TriData a, TriData b)
        {
            if (a.Area <= 0.0 || b.Area <= 0.0) return false;
            double d0 = Dot(Sub(b.A, a.A), a.Normal);
            double d1 = Dot(Sub(b.B, a.A), a.Normal);
            double d2 = Dot(Sub(b.C, a.A), a.Normal);
            double eps = 1e-9 * Math.Max(1.0, Math.Max(Len(Sub(b.A, a.A)), Math.Max(Len(Sub(b.B, a.A)), Len(Sub(b.C, a.A)))));
            if ((d0 > eps && d1 > eps && d2 > eps) || (d0 < -eps && d1 < -eps && d2 < -eps)) return true;
            double e0 = Dot(Sub(a.A, b.A), b.Normal);
            double e1 = Dot(Sub(a.B, b.A), b.Normal);
            double e2 = Dot(Sub(a.C, b.A), b.Normal);
            double eps2 = 1e-9 * Math.Max(1.0, Math.Max(Len(Sub(a.A, b.A)), Math.Max(Len(Sub(a.B, b.A)), Len(Sub(a.C, b.A)))));
            return (e0 > eps2 && e1 > eps2 && e2 > eps2) || (e0 < -eps2 && e1 < -eps2 && e2 < -eps2);
        }

        public static ExactIntersectionReport CheckExactIntersections(TriMeshData data, bool stopAtFirst = true)
        {
            var rep = new ExactIntersectionReport();
            int n = data.Tris.Length;
            int[] order = data.SortedByMinX;
            for (int ii = 0; ii < n; ++ii) {
                int i = order[ii];
                TriData ti = data.Tris[i];
                for (int jj = ii + 1; jj < n; ++jj) {
                    int j = order[jj];
                    TriData tj = data.Tris[j];
                    if (tj.MinX > ti.MaxX) break;
                    if (tj.MaxY < ti.MinY || tj.MinY > ti.MaxY || tj.MaxZ < ti.MinZ || tj.MinZ > ti.MaxZ) continue;

                    int sharedId = 0;
                    int[] vi = { ti.Va, ti.Vb, ti.Vc };
                    int[] vj = { tj.Va, tj.Vb, tj.Vc };
                    for (int a = 0; a < 3; ++a)
                        for (int b = 0; b < 3; ++b)
                            if (vi[a] == vj[b]) sharedId++;
                    if (sharedId == 3) {
                        rep.CoplanarOverlapPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"duplicate tri ({ti.Id},{tj.Id})";
                        if (stopAtFirst) return rep;
                        continue;
                    }
                    if (sharedId == 0 && FastSeparatedByPlane(ti, tj)) continue;

                    PairToExact(ti, tj, out BigRat3[] A, out BigRat3[] B);
                    BigRat3 nA = BigRat3.Cross(A[1] - A[0], A[2] - A[0]);
                    BigRat3 nB = BigRat3.Cross(B[1] - B[0], B[2] - B[0]);
                    if (nA.IsZero || nB.IsZero) continue;

                    int oa0 = Orient3dExact(A[0], A[1], A[2], B[0]);
                    int oa1 = Orient3dExact(A[0], A[1], A[2], B[1]);
                    int oa2 = Orient3dExact(A[0], A[1], A[2], B[2]);
                    if (oa0 == 0 && oa1 == 0 && oa2 == 0) {
                        if (CoplanarOverlap(A, B, nA, sharedId)) {
                            if (sharedId == 2) rep.SharedEdgeOverlapPairs++;
                            else rep.CoplanarOverlapPairs++;
                            if (rep.FirstDetail == "") rep.FirstDetail = $"coplanar ({ti.Id},{tj.Id}) shared={sharedId}";
                            if (stopAtFirst) return rep;
                        }
                        continue;
                    }
                    if (sharedId == 2) continue;
                    if ((oa0 > 0 && oa1 > 0 && oa2 > 0) || (oa0 < 0 && oa1 < 0 && oa2 < 0)) continue;
                    int ob0 = Orient3dExact(B[0], B[1], B[2], A[0]);
                    int ob1 = Orient3dExact(B[0], B[1], B[2], A[1]);
                    int ob2 = Orient3dExact(B[0], B[1], B[2], A[2]);
                    if ((ob0 > 0 && ob1 > 0 && ob2 > 0) || (ob0 < 0 && ob1 < 0 && ob2 < 0)) continue;

                    bool hit = false;
                    if (sharedId == 1) {
                        int sa = -1, sb = -1;
                        for (int a = 0; a < 3; ++a)
                            for (int b = 0; b < 3; ++b)
                                if (vi[a] == vj[b]) { sa = a; sb = b; }
                        hit = SegTriExact(A[(sa + 1) % 3], A[(sa + 2) % 3], B) ||
                              SegTriExact(B[(sb + 1) % 3], B[(sb + 2) % 3], A);
                    } else {
                        for (int e = 0; e < 3 && !hit; ++e)
                            if (SegTriExact(A[e], A[(e + 1) % 3], B) || SegTriExact(B[e], B[(e + 1) % 3], A)) hit = true;
                    }
                    if (hit) {
                        rep.CrossingPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"crossing ({ti.Id},{tj.Id}) shared={sharedId}";
                        if (stopAtFirst) return rep;
                    }
                }
            }
            return rep;
        }

        // ---- Independent Verification Contract & Full Check ----
        public sealed class MethodExpectation
        {
            public string MethodName = "";
            /// <summary>Result-to-input distance limit (+Infinity = none promised, only measure &amp; report).</summary>
            public double MaxResToIn = double.PositiveInfinity;
            /// <summary>Input-to-result distance limit (+Infinity = none promised, only measure &amp; report).</summary>
            public double MaxInToRes = double.PositiveInfinity;
            public bool RequireClosedStaysClosed = true;
            public bool RequireManifold = true;
            public bool RequireSameComponentCount = true;
            public bool RequireSameBoundaryLoops = true;
            public bool RequireSameEuler = true;
            public bool RequireNoNewCrossings = true;
            public bool RequireNoDegenerateTriangles = false;
            public bool RequirePositiveComponentVolumes = true;
            public bool CheckNormalAgreement = true;
            public double MaxFlippedAreaFraction = 0.0; // 0 = no interior face flips allowed

            // Fixed constraints
            public List<Vector3d> PinnedVertexPositions = new List<Vector3d>();
            public List<Tuple<Vector3d, Vector3d>> ExactUnsplitEdges = new List<Tuple<Vector3d, Vector3d>>();
            public List<Tuple<Vector3d, Vector3d>> PreservedEdgeSegments = new List<Tuple<Vector3d, Vector3d>>();

            // Side outputs checked BY CONTENT
            public bool CheckGroupsByContent = false;
            public double GroupBorderMargin = 0.0;
            public bool CheckVertexNormalsByContent = false;
            public bool CheckVertexColorsByContent = false;
            public double ColorTol = 0.08;
            public bool CheckVertexUVsByContent = false;
            public double UVTol = 0.05;
            public bool HasUVSeam = false;
        }

        public sealed class CheckResult
        {
            public double ResToInMax;
            public double InToResMax;
            public TopologyReport InputTopo;
            public TopologyReport ResultTopo;
            public int InputCrossings;
            public int ResultCrossings;
            public string Failure = "";
            public bool Passed => Failure == "";
        }

        public static CheckResult Verify(DMesh3 input, DMesh3 result, MethodExpectation exp)
        {
            var cr = new CheckResult();
            if (result == null || result.TriangleCount == 0) {
                cr.Failure = $"{exp.MethodName}: result is null or empty";
                return cr;
            }

            var inData = new TriMeshData(input, buildBvh: true);
            var resData = new TriMeshData(result, buildBvh: true);
            cr.InputTopo = AnalyzeTopology(input, inData);
            cr.ResultTopo = AnalyzeTopology(result, resData);

            // 1. Topology: closed stays closed, manifold, parts, holes, Euler, volume per part
            if (cr.ResultTopo.HasNonFinite) {
                cr.Failure = $"{exp.MethodName}: non-finite coordinates ({cr.ResultTopo.FirstDefect})";
                return cr;
            }
            if (exp.RequireManifold && !cr.ResultTopo.IsManifold) {
                cr.Failure = $"{exp.MethodName}: non-manifold result ({cr.ResultTopo.FirstDefect})";
                return cr;
            }
            if (exp.RequireClosedStaysClosed && cr.InputTopo.IsClosedManifold && !cr.ResultTopo.IsClosedManifold) {
                cr.Failure = $"{exp.MethodName}: closed input became open/non-manifold (openEdges={cr.ResultTopo.OpenBoundaryEdges}, defect='{cr.ResultTopo.FirstDefect}')";
                return cr;
            }
            if (exp.RequireSameComponentCount && cr.ResultTopo.ComponentCount != cr.InputTopo.ComponentCount) {
                cr.Failure = $"{exp.MethodName}: component count changed {cr.InputTopo.ComponentCount} -> {cr.ResultTopo.ComponentCount}";
                return cr;
            }
            if (exp.RequireSameBoundaryLoops && cr.ResultTopo.BoundaryLoopCount != cr.InputTopo.BoundaryLoopCount) {
                cr.Failure = $"{exp.MethodName}: boundary loop count changed {cr.InputTopo.BoundaryLoopCount} -> {cr.ResultTopo.BoundaryLoopCount}";
                return cr;
            }
            if (exp.RequireSameEuler && cr.ResultTopo.TotalEuler != cr.InputTopo.TotalEuler) {
                cr.Failure = $"{exp.MethodName}: Euler characteristic changed {cr.InputTopo.TotalEuler} -> {cr.ResultTopo.TotalEuler}";
                return cr;
            }
            if (exp.RequireNoDegenerateTriangles && (cr.ResultTopo.ZeroAreaTriangles > 0 || cr.ResultTopo.NearDegenerateTriangles > 0)) {
                cr.Failure = $"{exp.MethodName}: degenerate triangles present (zero={cr.ResultTopo.ZeroAreaTriangles}, near={cr.ResultTopo.NearDegenerateTriangles})";
                return cr;
            }
            if (exp.RequirePositiveComponentVolumes && cr.InputTopo.IsClosedManifold) {
                int inPos = cr.InputTopo.Components.Count(c => c.SignedVolume > 0);
                int inNeg = cr.InputTopo.Components.Count(c => c.SignedVolume < 0);
                int resPos = cr.ResultTopo.Components.Count(c => c.SignedVolume > 0);
                int resNeg = cr.ResultTopo.Components.Count(c => c.SignedVolume < 0);
                if (resPos != inPos || resNeg != inNeg) {
                    cr.Failure = $"{exp.MethodName}: component volume signs changed (pos:{inPos}->{resPos}, neg:{inNeg}->{resNeg})";
                    return cr;
                }
                if (cr.InputTopo.TotalSignedVolume > 0 && cr.ResultTopo.TotalSignedVolume <= 0) {
                    cr.Failure = $"{exp.MethodName}: total signed volume inverted ({cr.InputTopo.TotalSignedVolume:G6} -> {cr.ResultTopo.TotalSignedVolume:G6})";
                    return cr;
                }
            }

            // 2. No new crossings (exact BigInteger, NO triangle-count skip!)
            if (exp.RequireNoNewCrossings) {
                var inIx = CheckExactIntersections(inData, stopAtFirst: true);
                cr.InputCrossings = inIx.TotalIntersections;
                if (cr.InputCrossings == 0) {
                    var resIx = CheckExactIntersections(resData, stopAtFirst: true);
                    cr.ResultCrossings = resIx.TotalIntersections;
                    if (cr.ResultCrossings > 0) {
                        cr.Failure = $"{exp.MethodName}: new exact self-intersection ({resIx.FirstDetail})";
                        return cr;
                    }
                }
            }

            // 3. Two-way brute-force distance (10 pts/tri both ways)
            cr.ResToInMax = MaxDirectedDistance(resData, inData, out Vector3d wR2I, out int wR2ITri);
            cr.InToResMax = MaxDirectedDistance(inData, resData, out Vector3d wI2R, out int wI2RTri);

            double eps = 1e-6 * inData.Diag + 1e-12;
            if (!double.IsInfinity(exp.MaxResToIn) && cr.ResToInMax > exp.MaxResToIn + eps) {
                cr.Failure = string.Format(CultureInfo.InvariantCulture,
                    "{0}: result->input distance {1:G7} exceeds limit {2:G7} at tri {3} pt ({4:G6},{5:G6},{6:G6})",
                    exp.MethodName, cr.ResToInMax, exp.MaxResToIn, wR2ITri, wR2I.x, wR2I.y, wR2I.z);
                return cr;
            }
            if (!double.IsInfinity(exp.MaxInToRes) && cr.InToResMax > exp.MaxInToRes + eps) {
                cr.Failure = string.Format(CultureInfo.InvariantCulture,
                    "{0}: input->result distance {1:G7} exceeds limit {2:G7} at tri {3} pt ({4:G6},{5:G6},{6:G6})",
                    exp.MethodName, cr.InToResMax, exp.MaxInToRes, wI2RTri, wI2R.x, wI2R.y, wI2R.z);
                return cr;
            }

            // 4. Fixed vertices & fixed edges in exact position
            double posTol = 1e-11 * Math.Max(1.0, Math.Max(inData.Diag, Math.Max(Math.Abs(inData.Min.x), Math.Abs(inData.Max.x))));
            if (exp.PinnedVertexPositions.Count > 0) {
                foreach (Vector3d pin in exp.PinnedVertexPositions) {
                    double bestSq = double.PositiveInfinity;
                    foreach (var kv in resData.Vertices) {
                        double d2 = LenSq(Sub(kv.Value, pin));
                        if (d2 < bestSq) bestSq = d2;
                        if (d2 == 0.0) break;
                    }
                    if (Math.Sqrt(bestSq) > posTol) {
                        cr.Failure = string.Format(CultureInfo.InvariantCulture,
                            "{0}: pinned vertex ({1:G9},{2:G9},{3:G9}) missing or moved by {4:G5}",
                            exp.MethodName, pin.x, pin.y, pin.z, Math.Sqrt(bestSq));
                        return cr;
                    }
                }
            }
            if (exp.ExactUnsplitEdges.Count > 0) {
                foreach (var seg in exp.ExactUnsplitEdges) {
                    bool found = false;
                    foreach (long ek in resData.UndirectedEdges) {
                        int u = (int)(ek >> 32), v = (int)(uint)ek;
                        Vector3d pu = resData.Vertices[u], pv = resData.Vertices[v];
                        if ((Len(Sub(pu, seg.Item1)) <= posTol && Len(Sub(pv, seg.Item2)) <= posTol) ||
                            (Len(Sub(pu, seg.Item2)) <= posTol && Len(Sub(pv, seg.Item1)) <= posTol)) {
                            found = true; break;
                        }
                    }
                    if (!found) {
                        cr.Failure = string.Format(CultureInfo.InvariantCulture,
                            "{0}: fixed unsplit edge ({1:G6},{2:G6},{3:G6})-({4:G6},{5:G6},{6:G6}) missing or modified",
                            exp.MethodName, seg.Item1.x, seg.Item1.y, seg.Item1.z, seg.Item2.x, seg.Item2.y, seg.Item2.z);
                        return cr;
                    }
                }
            }
            if (exp.PreservedEdgeSegments.Count > 0) {
                // Every sample along a preserved edge segment must lie on a result mesh edge within posTol
                foreach (var seg in exp.PreservedEdgeSegments) {
                    for (int k = 0; k <= 4; ++k) {
                        double t = k / 4.0;
                        Vector3d pt = Add(Scale(seg.Item1, 1.0 - t), Scale(seg.Item2, t));
                        double bestEdgeDist = double.PositiveInfinity;
                        foreach (long ek in resData.UndirectedEdges) {
                            int u = (int)(ek >> 32), v = (int)(uint)ek;
                            double d = PointSegmentDist(pt, resData.Vertices[u], resData.Vertices[v]);
                            if (d < bestEdgeDist) bestEdgeDist = d;
                            if (d <= posTol) break;
                        }
                        if (bestEdgeDist > Math.Max(posTol, 1e-5 * inData.Diag)) {
                            cr.Failure = string.Format(CultureInfo.InvariantCulture,
                                "{0}: preserved edge drifted by {1:G5} at ({2:G6},{3:G6},{4:G6})",
                                exp.MethodName, bestEdgeDist, pt.x, pt.y, pt.z);
                            return cr;
                        }
                    }
                }
            }

            // 5. No flipped triangles (interior face normal vs nearest input face normal)
            if (exp.CheckNormalAgreement) {
                double flippedArea = 0.0;
                double firstDot = 1.0;
                int firstFlipTri = -1;
                var nearBuf = new List<int>(8);
                for (int i = 0; i < resData.Tris.Length; ++i) {
                    TriData t = resData.Tris[i];
                    if (t.Area <= 1e-12 * resData.Diag * resData.Diag) continue;
                    Vector3d c = Scale(Add(Add(t.A, t.B), t.C), 1.0 / 3.0);
                    ClosestHit h = inData.ExactClosest(c);
                    if (h.TriIndex < 0) continue;
                    // Check all input triangles near the closest point (in case c projects onto a sharp crease/edge!)
                    double tol = Math.Sqrt(h.DistSq) + 1e-5 * inData.Diag;
                    inData.CollectWithin(c, tol, nearBuf);
                    double bestDot = -2.0;
                    for (int k = 0; k < nearBuf.Count; ++k) {
                        TriData it = inData.Tris[nearBuf[k]];
                        if (it.Area <= 0) continue;
                        double d = Dot(t.Normal, it.Normal);
                        if (d > bestDot) bestDot = d;
                    }
                    if (bestDot < -0.5) {
                        flippedArea += t.Area;
                        if (firstFlipTri < 0) { firstFlipTri = t.Id; firstDot = bestDot; }
                    }
                }
                double frac = cr.ResultTopo.TotalArea > 0 ? flippedArea / cr.ResultTopo.TotalArea : 0.0;
                if (frac > exp.MaxFlippedAreaFraction) {
                    cr.Failure = string.Format(CultureInfo.InvariantCulture,
                        "{0}: flipped triangles detected (areaFrac={1:P3}, first tri {2} dot={3:F3})",
                        exp.MethodName, frac, firstFlipTri, firstDot);
                    return cr;
                }
            }

            // 6. Side outputs BY CONTENT (groups, vertex normals, vertex colors, vertex UVs)
            if (exp.CheckGroupsByContent) {
                if (!resData.HasGroups) {
                    cr.Failure = $"{exp.MethodName}: triangle groups lost (HasTriangleGroups == false)";
                    return cr;
                }
                var nearBuf = new List<int>(16);
                double borderMargin = exp.GroupBorderMargin > 0 ? exp.GroupBorderMargin : 0.02 * inData.Diag;
                for (int i = 0; i < resData.Tris.Length; ++i) {
                    TriData t = resData.Tris[i];
                    if (t.Area <= 1e-12 * resData.Diag * resData.Diag) continue;
                    Vector3d c = Scale(Add(Add(t.A, t.B), t.C), 1.0 / 3.0);
                    ClosestHit h = inData.ExactClosest(c);
                    if (h.TriIndex < 0) continue;
                    // Check if c is safely interior to a single input group (all input tris within borderMargin share one group)
                    inData.CollectWithin(c, Math.Sqrt(h.DistSq) + borderMargin, nearBuf);
                    if (nearBuf.Count == 0) continue;
                    int singleGid = inData.Tris[nearBuf[0]].GroupId;
                    bool pureRegion = true;
                    for (int k = 1; k < nearBuf.Count; ++k) {
                        if (inData.Tris[nearBuf[k]].GroupId != singleGid) { pureRegion = false; break; }
                    }
                    if (pureRegion && t.GroupId != singleGid) {
                        cr.Failure = $"{exp.MethodName}: triangle group content mismatch at tri {t.Id} centroid ({c.x:G5},{c.y:G5},{c.z:G5}): got group {t.GroupId}, expected {singleGid}";
                        return cr;
                    }
                }
            }

            if (exp.CheckVertexNormalsByContent) {
                if (!resData.HasNormals) {
                    cr.Failure = $"{exp.MethodName}: vertex normals lost (HasVertexNormals == false)";
                    return cr;
                }
                // Compute incident area-weighted face normal per vertex independently
                var faceNormSum = new Dictionary<int, Vector3d>(resData.Vertices.Count);
                for (int i = 0; i < resData.Tris.Length; ++i) {
                    TriData t = resData.Tris[i];
                    Vector3d wn = Scale(t.Normal, t.Area);
                    int[] vs = { t.Va, t.Vb, t.Vc };
                    for (int k = 0; k < 3; ++k) {
                        faceNormSum.TryGetValue(vs[k], out Vector3d acc);
                        faceNormSum[vs[k]] = Add(acc, wn);
                    }
                }
                foreach (var kv in resData.VertexNormals) {
                    Vector3f nf = kv.Value;
                    var n = new Vector3d(nf.x, nf.y, nf.z);
                    if (!IsFinite(n)) { cr.Failure = $"{exp.MethodName}: non-finite vertex normal at v{kv.Key}"; return cr; }
                    double l = Len(n);
                    if (Math.Abs(l - 1.0) > 1e-2) {
                        cr.Failure = $"{exp.MethodName}: non-unit vertex normal at v{kv.Key} (len={l:G5})";
                        return cr;
                    }
                    if (faceNormSum.TryGetValue(kv.Key, out Vector3d fn) && Len(fn) > 1e-12 * resData.Diag * resData.Diag) {
                        double dot = Dot(n, Scale(fn, 1.0 / Len(fn)));
                        if (dot < -0.1) {
                            cr.Failure = $"{exp.MethodName}: inverted vertex normal at v{kv.Key} (dot={dot:F3} vs incident faces)";
                            return cr;
                        }
                    }
                }
            }

            if (exp.CheckVertexColorsByContent) {
                if (!resData.HasColors) {
                    cr.Failure = $"{exp.MethodName}: vertex colors lost (HasVertexColors == false)";
                    return cr;
                }
                foreach (var kv in resData.VertexColors) {
                    Vector3f cf = kv.Value;
                    if (!IsFinite(cf.x) || !IsFinite(cf.y) || !IsFinite(cf.z)) {
                        cr.Failure = $"{exp.MethodName}: non-finite vertex color at v{kv.Key}";
                        return cr;
                    }
                    Vector3d p = resData.Vertices[kv.Key];
                    ClosestHit h = inData.ExactClosest(p);
                    if (h.TriIndex < 0) continue;
                    TriData it = inData.Tris[h.TriIndex];
                    Vector3f c0 = inData.VertexColors[it.Va], c1 = inData.VertexColors[it.Vb], c2 = inData.VertexColors[it.Vc];
                    double ex = h.W0 * c0.x + h.W1 * c1.x + h.W2 * c2.x;
                    double ey = h.W0 * c0.y + h.W1 * c1.y + h.W2 * c2.y;
                    double ez = h.W0 * c0.z + h.W1 * c1.z + h.W2 * c2.z;
                    double diff = Math.Sqrt((cf.x - ex) * (cf.x - ex) + (cf.y - ey) * (cf.y - ey) + (cf.z - ez) * (cf.z - ez));
                    if (diff > exp.ColorTol) {
                        cr.Failure = string.Format(CultureInfo.InvariantCulture,
                            "{0}: vertex color content mismatch at v{1} ({2:G5},{3:G5},{4:G5}): got ({5:F3},{6:F3},{7:F3}), expected ({8:F3},{9:F3},{10:F3}), diff={11:F4} > tol={12:F4}",
                            exp.MethodName, kv.Key, p.x, p.y, p.z, cf.x, cf.y, cf.z, ex, ey, ez, diff, exp.ColorTol);
                        return cr;
                    }
                }
            }

            if (exp.CheckVertexUVsByContent) {
                if (!resData.HasUVs) {
                    cr.Failure = $"{exp.MethodName}: vertex UVs lost (HasVertexUVs == false)";
                    return cr;
                }
                var nearBuf = new List<int>(8);
                foreach (var kv in resData.VertexUVs) {
                    Vector2f uv = kv.Value;
                    if (!IsFinite(uv.x) || !IsFinite(uv.y)) {
                        cr.Failure = $"{exp.MethodName}: non-finite vertex UV at v{kv.Key}";
                        return cr;
                    }
                    Vector3d p = resData.Vertices[kv.Key];
                    ClosestHit h = inData.ExactClosest(p);
                    if (h.TriIndex < 0) continue;
                    TriData it = inData.Tris[h.TriIndex];
                    Vector2f u0 = inData.VertexUVs[it.Va], u1 = inData.VertexUVs[it.Vb], u2 = inData.VertexUVs[it.Vc];
                    double eu = h.W0 * u0.x + h.W1 * u1.x + h.W2 * u2.x;
                    double ev = h.W0 * u0.y + h.W1 * u1.y + h.W2 * u2.y;
                    double diff = Math.Sqrt((uv.x - eu) * (uv.x - eu) + (uv.y - ev) * (uv.y - ev));
                    if (diff > exp.UVTol && exp.HasUVSeam) {
                        // Allow exact match on another triangle sharing a UV seam within small margin
                        inData.CollectWithin(p, Math.Sqrt(h.DistSq) + 1e-4 * inData.Diag, nearBuf);
                        foreach (int ni in nearBuf) {
                            TriData nt = inData.Tris[ni];
                            PointTriangleClosest(p, nt.A, nt.B, nt.C, out _, out double w0, out double w1, out double w2);
                            Vector2f a0 = inData.VertexUVs[nt.Va], a1 = inData.VertexUVs[nt.Vb], a2 = inData.VertexUVs[nt.Vc];
                            double au = w0 * a0.x + w1 * a1.x + w2 * a2.x;
                            double av = w0 * a0.y + w1 * a1.y + w2 * a2.y;
                            double d2 = Math.Sqrt((uv.x - au) * (uv.x - au) + (uv.y - av) * (uv.y - av));
                            if (d2 < diff) diff = d2;
                        }
                    }
                    if (diff > exp.UVTol) {
                        cr.Failure = string.Format(CultureInfo.InvariantCulture,
                            "{0}: vertex UV content mismatch at v{1} ({2:G5},{3:G5},{4:G5}): got ({5:F4},{6:F4}), expected ({7:F4},{8:F4}), diff={9:F4} > tol={10:F4}",
                            exp.MethodName, kv.Key, p.x, p.y, p.z, uv.x, uv.y, eu, ev, diff, exp.UVTol);
                        return cr;
                    }
                }
            }

            return cr;
        }

        /// <summary>Verify RegionRemesher's ReinsertSubToBaseMapV and CurrentBaseTriangles ID maps by content.</summary>
        public static string VerifyRegionIdMaps(RegionRemesher rr)
        {
            if (rr.BaseMesh == null || rr.Region == null) return "RegionRemesher: BaseMesh or Region is null";
            if (rr.ReinsertSubToBaseMapV != null) {
                DMesh3 sub = rr.Region.SubMesh;
                foreach (int sv in sub.VertexIndices()) {
                    int bv = rr.ReinsertSubToBaseMapV[sv];
                    if (!rr.BaseMesh.IsVertex(bv))
                        return $"RegionRemesher: ReinsertSubToBaseMapV maps sub v{sv} -> invalid base v{bv}";
                    double d = Len(Sub(sub.GetVertex(sv), rr.BaseMesh.GetVertex(bv)));
                    if (d > 1e-12)
                        return $"RegionRemesher: ReinsertSubToBaseMapV pos mismatch sub v{sv} vs base v{bv} (dist={d:G5})";
                }
            }
            if (rr.CurrentBaseTriangles != null) {
                if (rr.CurrentBaseTriangles.Length == 0)
                    return "RegionRemesher: CurrentBaseTriangles is empty";
                var seen = new HashSet<int>();
                foreach (int tid in rr.CurrentBaseTriangles) {
                    if (!rr.BaseMesh.IsTriangle(tid))
                        return $"RegionRemesher: CurrentBaseTriangles contains invalid tri id {tid}";
                    if (!seen.Add(tid))
                        return $"RegionRemesher: CurrentBaseTriangles contains duplicate tri id {tid}";
                }
            }
            return "";
        }

        /// <summary>Verify that a closed solid result works cleanly as input to ExactMeshBoolean.</summary>
        public static string VerifyBooleanConsumable(DMesh3 closedSolid, string label)
        {
            var data = new TriMeshData(closedSolid, buildBvh: false);
            if (data.Tris.Length == 0) return $"{label}: empty mesh for boolean";
            Vector3d mid = Scale(Add(data.Min, data.Max), 0.5);
            Vector3d half = Scale(Sub(data.Max, data.Min), 0.35);
            if (half.x < 1e-6) half.x = 0.1 * data.Diag;
            if (half.y < 1e-6) half.y = 0.1 * data.Diag;
            if (half.z < 1e-6) half.z = 0.1 * data.Diag;
            var bg = new TrivialBox3Generator {
                Box = new Box3d(Add(mid, Scale(half, 0.5)), half),
                NoSharedVertices = false
            };
            bg.Generate();
            DMesh3 cutter = bg.MakeDMesh();
            var pipe = new SolidBooleanPipeline(closedSolid, cutter, ExactMeshBoolean.Operations.Union);
            if (!pipe.Compute() || pipe.Result == null || pipe.Result.TriangleCount == 0)
                return $"{label}: SolidBooleanPipeline failed on result (status={pipe.Status})";
            var bData = new TriMeshData(pipe.Result, buildBvh: false);
            var bTopo = AnalyzeTopology(pipe.Result, bData);
            if (!bTopo.IsClosedManifold)
                return $"{label}: boolean output not closed manifold ({bTopo.FirstDefect})";
            return "";
        }
    }
}
