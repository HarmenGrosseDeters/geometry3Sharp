using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using gs;

namespace geometry3Sharp.Tests.BugHuntG6.T4
{
    /// <summary>
    /// Completely independent oracle for Bug Hunt Wave T4 (MeshOffset &amp; MeshMiteredOffset).
    /// Shares ZERO geometry, distance, winding, tree, or intersection code with the library
    /// (reads only raw vertex positions and triangle index triples from DMesh3):
    /// 1. Exact point-to-triangle distance from 10 points per result triangle (3 corners,
    ///    3 edge midpoints, centroid, 3 interior points) to the input, accelerated by an
    ///    independent exact median-split AABB tree (100% exact branch-and-bound, zero library code),
    ///    compared against explicit documented per-method limits written beside each method.
    /// 2. Missing-surface check: steps from dense input surface points along input face normals by
    ///    offset distance d; if the stepped point is nowhere closer than |d| to the input, verifies
    ///    that the result has surface there (for MeshMiteredOffset, also accounts for valid miter coverage).
    /// 3. Side check via independent Sum of Solid Angles (Van Oosterom &amp; Strackee formula),
    ///    checked per connected component AND in total: grown solids contain the input, shrunken
    ///    solids lie inside the input, and DoubleSided shells enclose the input surface.
    /// 4. Closed 2-manifold topology check, per-part &amp; total signed volume check, and exact
    ///    BigInteger self-intersection scan with NO triangle-count skip.
    /// </summary>
    public static class T4IndependentOracle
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
        public sealed class TriData
        {
            public readonly int Id;
            public readonly Vector3d A, B, C;
            public readonly double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            public readonly Vector3d Normal;
            public readonly double Area;

            public TriData(int id, Vector3d a, Vector3d b, Vector3d c)
            {
                Id = id; A = a; B = b; C = c;
                MinX = Math.Min(a.x, Math.Min(b.x, c.x));
                MaxX = Math.Max(a.x, Math.Max(b.x, c.x));
                MinY = Math.Min(a.y, Math.Min(b.y, c.y));
                MaxY = Math.Max(a.y, Math.Max(b.y, c.y));
                MinZ = Math.Min(a.z, Math.Min(b.z, c.z));
                MaxZ = Math.Max(a.z, Math.Max(b.z, c.z));
                Vector3d cr = Cross(Sub(b, a), Sub(c, a));
                double len = Len(cr);
                Area = 0.5 * len;
                Normal = len > 0 ? Scale(cr, 1.0 / len) : Vector3d.Zero;
            }
        }

        public sealed class ComponentInfo
        {
            public List<int> TriIndices = new List<int>();
            public bool IsClosed;
            public double SignedVolume;
            public double Area;
            public Vector3d Min;
            public Vector3d Max;
            public double Diag { get { return Len(Sub(Max, Min)); } }
        }

        struct BvhNode
        {
            public double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            public int Left;  // >= 0: left child index; < 0: -(start + 1) leaf into BvhOrder
            public int Right; // >= 0: right child index; < 0: count when leaf
        }

        /// <summary>
        /// Independent mesh snapshot with its own exact median-split AABB BVH (zero library tree code)
        /// for exact minimum-distance queries and fast ray-sign / solid-angle queries.
        /// </summary>
        public sealed class TriMeshData
        {
            public readonly TriData[] Tris;
            public readonly int[] SortedByMinX;
            public readonly Vector3d Min;
            public readonly Vector3d Max;
            public readonly double Diag;
            public readonly double MaxAbsCoord;
            public readonly List<Tuple<Vector3d, Vector3d>> OpenBoundarySegments;

            readonly BvhNode[] bvhNodes;
            readonly int[] bvhOrder;
            [ThreadStatic] static int[] tStack;

            public TriMeshData(DMesh3 mesh, bool computeOpenBoundary = true, bool buildBvh = true)
            {
                var list = new List<TriData>(mesh.TriangleCount);
                double loX = double.PositiveInfinity, loY = double.PositiveInfinity, loZ = double.PositiveInfinity;
                double hiX = double.NegativeInfinity, hiY = double.NegativeInfinity, hiZ = double.NegativeInfinity;
                double maxAbs = 0.0;
                Dictionary<long, int> edgeCounts = computeOpenBoundary ? new Dictionary<long, int>(LongKeyEq.Instance) : null;
                Dictionary<long, Tuple<Vector3d, Vector3d>> edgeVerts = computeOpenBoundary ? new Dictionary<long, Tuple<Vector3d, Vector3d>>(LongKeyEq.Instance) : null;
                Dictionary<Tuple<double, double, double>, int> posToIdx = computeOpenBoundary ? new Dictionary<Tuple<double, double, double>, int>() : null;
                int nextPosIdx = 0;
                Func<Vector3d, int> getPosIdx = p => {
                    var k = Tuple.Create(p.x == 0 ? 0.0 : p.x, p.y == 0 ? 0.0 : p.y, p.z == 0 ? 0.0 : p.z);
                    int idx;
                    if (!posToIdx.TryGetValue(k, out idx)) {
                        idx = nextPosIdx++;
                        posToIdx[k] = idx;
                    }
                    return idx;
                };

                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i tv = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    var td = new TriData(tid, a, b, c);
                    list.Add(td);
                    loX = Math.Min(loX, td.MinX); loY = Math.Min(loY, td.MinY); loZ = Math.Min(loZ, td.MinZ);
                    hiX = Math.Max(hiX, td.MaxX); hiY = Math.Max(hiY, td.MaxY); hiZ = Math.Max(hiZ, td.MaxZ);
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z))));
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(b.x), Math.Max(Math.Abs(b.y), Math.Abs(b.z))));
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z))));

                    if (computeOpenBoundary) {
                        int pa = getPosIdx(a), pb = getPosIdx(b), pc = getPosIdx(c);
                        int[] ps = { pa, pb, pc };
                        Vector3d[] vs = { a, b, c };
                        for (int k = 0; k < 3; ++k) {
                            int u = ps[k], v = ps[(k + 1) % 3];
                            int lo = u < v ? u : v, hi = u < v ? v : u;
                            long ek = ((long)lo << 32) | (uint)hi;
                            edgeCounts.TryGetValue(ek, out int cnt);
                            edgeCounts[ek] = cnt + 1;
                            if (cnt == 0) edgeVerts[ek] = Tuple.Create(vs[k], vs[(k + 1) % 3]);
                        }
                    }
                }

                Tris = list.ToArray();
                Min = Tris.Length > 0 ? new Vector3d(loX, loY, loZ) : Vector3d.Zero;
                Max = Tris.Length > 0 ? new Vector3d(hiX, hiY, hiZ) : Vector3d.Zero;
                Diag = Tris.Length > 0 ? Math.Max(Len(Sub(Max, Min)), 1e-30) : 0.0;
                MaxAbsCoord = maxAbs;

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

                OpenBoundarySegments = new List<Tuple<Vector3d, Vector3d>>();
                if (computeOpenBoundary) {
                    foreach (var kv in edgeCounts)
                        if (kv.Value == 1) OpenBoundarySegments.Add(edgeVerts[kv.Key]);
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
                    if (c < pivot) { lo++; }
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

            /// <summary>100% exact minimum squared distance via independent BVH branch-and-bound.</summary>
            public double ExactMinDistSq(Vector3d p)
            {
                if (bvhNodes.Length == 0) return double.PositiveInfinity;
                double best = double.PositiveInfinity;
                int[] stack = tStack ?? (tStack = new int[128]);
                int top = 0;
                stack[top++] = 0;
                while (top > 0) {
                    int ni = stack[--top];
                    BvhNode node = bvhNodes[ni];
                    if (NodeDistSq(p, ref node) >= best) continue;
                    if (node.Left < 0) {
                        int start = -(node.Left + 1), end = start + node.Right;
                        for (int i = start; i < end; ++i) {
                            TriData t = Tris[bvhOrder[i]];
                            if (BoxMinDistSq(p, t) < best) {
                                double d2 = PointTriangleDistSq(p, t.A, t.B, t.C);
                                if (d2 < best) best = d2;
                            }
                        }
                    } else {
                        if (top + 2 >= stack.Length) { Array.Resize(ref stack, stack.Length * 2); tStack = stack; }
                        double dl = NodeDistSq(p, ref bvhNodes[node.Left]);
                        double dr = NodeDistSq(p, ref bvhNodes[node.Right]);
                        if (dl < dr) {
                            if (dr < best) stack[top++] = node.Right;
                            if (dl < best) stack[top++] = node.Left;
                        } else {
                            if (dl < best) stack[top++] = node.Left;
                            if (dr < best) stack[top++] = node.Right;
                        }
                    }
                }
                return best;
            }

            public double ExactMinDist(Vector3d p) => Math.Sqrt(ExactMinDistSq(p));

            public bool IsOutsideBounds(Vector3d p) =>
                p.x < Min.x || p.x > Max.x || p.y < Min.y || p.y > Max.y || p.z < Min.z || p.z > Max.z;

            /// <summary>
            /// Fast independent BVH ray-casting winding check for interior/exterior classification
            /// during high-volume per-sample checks; falls back to exact SumOfSolidAngles on any
            /// ray-edge/vertex hit so it is never approximate.
            /// </summary>
            public bool IsInsideExact(Vector3d p)
            {
                if (IsOutsideBounds(p) || bvhNodes.Length == 0) return false;
                // Cast +X ray (1, 0, 0) using BVH; fallback to SumOfSolidAngles if ray grazes any edge/vertex
                int crossings = 0;
                int[] stack = tStack ?? (tStack = new int[128]);
                int top = 0;
                stack[top++] = 0;
                while (top > 0) {
                    BvhNode node = bvhNodes[stack[--top]];
                    if (node.MaxX < p.x || node.MinY > p.y || node.MaxY < p.y || node.MinZ > p.z || node.MaxZ < p.z)
                        continue;
                    if (node.Left < 0) {
                        int start = -(node.Left + 1), end = start + node.Right;
                        for (int i = start; i < end; ++i) {
                            TriData t = Tris[bvhOrder[i]];
                            if (t.MaxX < p.x || t.MinY > p.y || t.MaxY < p.y || t.MinZ > p.z || t.MaxZ < p.z)
                                continue;
                            int hit = RayPlusXTri(p, t);
                            if (hit == 2) return SumOfSolidAngles(this, p) > 0.5;
                            crossings += hit;
                        }
                    } else {
                        if (top + 2 >= stack.Length) { Array.Resize(ref stack, stack.Length * 2); tStack = stack; }
                        stack[top++] = node.Left;
                        stack[top++] = node.Right;
                    }
                }
                return crossings > 0;
            }

            // Returns +1 (outward crossing), -1 (inward crossing), 0 (miss), or 2 (grazing/ambiguous -> fallback to solid angles)
            static int RayPlusXTri(Vector3d p, TriData t)
            {
                double ay = t.A.y - p.y, az = t.A.z - p.z;
                double by = t.B.y - p.y, bz = t.B.z - p.z;
                double cy = t.C.y - p.y, cz = t.C.z - p.z;
                double e0 = ay * bz - az * by;
                double e1 = by * cz - bz * cy;
                double e2 = cy * az - cz * ay;
                double scale = Math.Max(Math.Abs(ay), Math.Max(Math.Abs(az), Math.Max(Math.Abs(by), Math.Max(Math.Abs(bz), Math.Max(Math.Abs(cy), Math.Abs(cz))))));
                double eps = 1e-11 * scale * scale;
                if (Math.Abs(e0) <= eps || Math.Abs(e1) <= eps || Math.Abs(e2) <= eps) return 2;
                bool pos = e0 > 0 && e1 > 0 && e2 > 0;
                bool neg = e0 < 0 && e1 < 0 && e2 < 0;
                if (!pos && !neg) return 0;
                double det = e0 + e1 + e2;
                double xHit = (e1 * t.A.x + e2 * t.B.x + e0 * t.C.x) / det;
                if (Math.Abs(xHit - p.x) <= 1e-11 * Math.Max(1.0, Math.Abs(p.x) + scale)) return 2;
                if (xHit < p.x) return 0;
                return det > 0 ? 1 : -1;
            }

            public double MinDistToOpenBoundary(Vector3d p)
            {
                double best = double.PositiveInfinity;
                for (int i = 0; i < OpenBoundarySegments.Count; ++i) {
                    var seg = OpenBoundarySegments[i];
                    double d2 = PointSegmentDistSq(p, seg.Item1, seg.Item2);
                    if (d2 < best) best = d2;
                }
                return Math.Sqrt(best);
            }

            public bool AnyDistinctPlaneWithin(Vector3d q, Vector3d faceNormal, double radius)
            {
                if (bvhNodes.Length == 0) return false;
                double rSq = radius * radius;
                int[] stack = new int[64];
                int top = 0;
                stack[top++] = 0;
                while (top > 0) {
                    BvhNode node = bvhNodes[stack[--top]];
                    if (NodeDistSq(q, ref node) > rSq) continue;
                    if (node.Left < 0) {
                        int start = -(node.Left + 1), end = start + node.Right;
                        for (int i = start; i < end; ++i) {
                            TriData t = Tris[bvhOrder[i]];
                            if (BoxMinDistSq(q, t) > rSq) continue;
                            if (Math.Abs(Dot(t.Normal, faceNormal)) > 1.0 - 1e-6) continue;
                            if (PointTriangleDistSq(q, t.A, t.B, t.C) <= rSq)
                                return true;
                        }
                    } else {
                        if (top + 2 >= stack.Length) { Array.Resize(ref stack, stack.Length * 2); tStack = stack; }
                        stack[top++] = node.Left;
                        stack[top++] = node.Right;
                    }
                }
                return false;
            }
        }

        // ---- Independent Vector Helpers (zero library Vector3d methods) ----
        static Vector3d Sub(Vector3d a, Vector3d b) => new Vector3d(a.x - b.x, a.y - b.y, a.z - b.z);
        static Vector3d Add(Vector3d a, Vector3d b) => new Vector3d(a.x + b.x, a.y + b.y, a.z + b.z);
        static Vector3d Scale(Vector3d a, double s) => new Vector3d(a.x * s, a.y * s, a.z * s);
        static double Dot(Vector3d a, Vector3d b) => a.x * b.x + a.y * b.y + a.z * b.z;
        static Vector3d Cross(Vector3d a, Vector3d b) => new Vector3d(
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x);
        static double LenSq(Vector3d a) => a.x * a.x + a.y * a.y + a.z * a.z;
        static double Len(Vector3d a) => Math.Sqrt(LenSq(a));

        static double BoxMinDistSq(Vector3d p, TriData t)
        {
            double dx = p.x < t.MinX ? t.MinX - p.x : (p.x > t.MaxX ? p.x - t.MaxX : 0.0);
            double dy = p.y < t.MinY ? t.MinY - p.y : (p.y > t.MaxY ? p.y - t.MaxY : 0.0);
            double dz = p.z < t.MinZ ? t.MinZ - p.z : (p.z > t.MaxZ ? p.z - t.MaxZ : 0.0);
            return dx * dx + dy * dy + dz * dz;
        }

        public static double PointSegmentDistSq(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = Sub(b, a);
            Vector3d ap = Sub(p, a);
            double denom = LenSq(ab);
            if (denom <= 0.0) return LenSq(ap);
            double t = Dot(ap, ab) / denom;
            if (t <= 0.0) return LenSq(ap);
            if (t >= 1.0) return LenSq(Sub(p, b));
            return LenSq(Sub(ap, Scale(ab, t)));
        }

        /// <summary>Independent exact point-to-triangle squared distance (Ericson Voronoi regions).</summary>
        public static double PointTriangleDistSq(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = Sub(b, a), ac = Sub(c, a), ap = Sub(p, a);
            double d1 = Dot(ab, ap), d2 = Dot(ac, ap);
            if (d1 <= 0.0 && d2 <= 0.0) return LenSq(ap);

            Vector3d bp = Sub(p, b);
            double d3 = Dot(ab, bp), d4 = Dot(ac, bp);
            if (d3 >= 0.0 && d4 <= d3) return LenSq(bp);

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                double v = d1 / (d1 - d3);
                return LenSq(Sub(p, Add(a, Scale(ab, v))));
            }

            Vector3d cp = Sub(p, c);
            double d5 = Dot(ab, cp), d6 = Dot(ac, cp);
            if (d6 >= 0.0 && d5 <= d6) return LenSq(cp);

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                double w = d2 / (d2 - d6);
                return LenSq(Sub(p, Add(a, Scale(ac, w))));
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return LenSq(Sub(p, Add(b, Scale(Sub(c, b), w))));
            }

            double denom = 1.0 / (va + vb + vc);
            double v2 = vb * denom, w2 = vc * denom;
            Vector3d q = Add(a, Add(Scale(ab, v2), Scale(ac, w2)));
            return LenSq(Sub(p, q));
        }

        /// <summary>
        /// Independent generalized winding number via exact sum of solid angles
        /// (Van Oosterom &amp; Strackee 1983). Positive inside outward-oriented closed solids.
        /// </summary>
        public static double SumOfSolidAngles(TriMeshData mesh, Vector3d p)
        {
            double total = 0.0;
            TriData[] tris = mesh.Tris;
            for (int i = 0; i < tris.Length; ++i)
                total += TriSolidAngle(tris[i].A, tris[i].B, tris[i].C, p);
            return total / (4.0 * Math.PI);
        }

        /// <summary>Independent sum of solid angles over a single connected component of a mesh.</summary>
        public static double SumOfSolidAngles(TriMeshData mesh, ComponentInfo comp, Vector3d p)
        {
            double total = 0.0;
            TriData[] tris = mesh.Tris;
            List<int> idxs = comp.TriIndices;
            for (int i = 0; i < idxs.Count; ++i) {
                TriData t = tris[idxs[i]];
                total += TriSolidAngle(t.A, t.B, t.C, p);
            }
            return total / (4.0 * Math.PI);
        }

        static double TriSolidAngle(Vector3d a, Vector3d b, Vector3d c, Vector3d p)
        {
            Vector3d A = Sub(a, p), B = Sub(b, p), C = Sub(c, p);
            double la = Len(A), lb = Len(B), lc = Len(C);
            if (la == 0.0 || lb == 0.0 || lc == 0.0) return 0.0;
            double num = Dot(A, Cross(B, C));
            double den = la * lb * lc + Dot(A, B) * lc + Dot(B, C) * la + Dot(C, A) * lb;
            return 2.0 * Math.Atan2(num, den);
        }

        public static double SignedVolume(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0) return 0.0;
            Vector3d origin = Vector3d.Zero;
            bool hasO = false;
            double sum = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                if (!hasO) { origin = a; hasO = true; }
                Vector3d aa = Sub(a, origin), bb = Sub(b, origin), cc = Sub(c, origin);
                sum += Dot(aa, Cross(bb, cc));
            }
            return sum / 6.0;
        }

        public static double SurfaceArea(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0) return 0.0;
            double sum = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                sum += 0.5 * Len(Cross(Sub(mesh.GetVertex(tv.b), mesh.GetVertex(tv.a)), Sub(mesh.GetVertex(tv.c), mesh.GetVertex(tv.a))));
            }
            return sum;
        }

        /// <summary>Independent closed 2-manifold check on vertex-ID topology (no library IsClosed/CheckValidity).</summary>
        public static string ClosedManifold(DMesh3 mesh)
        {
            if (mesh == null) return "mesh is null";
            if (mesh.TriangleCount == 0) return "mesh has 0 triangles";
            var directed = new Dictionary<long, int>(mesh.TriangleCount * 3, LongKeyEq.Instance);
            var undirected = new Dictionary<long, int>(mesh.TriangleCount * 2, LongKeyEq.Instance);
            var vtxTris = new Dictionary<int, List<Index3i>>();

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                if (tv.a == tv.b || tv.b == tv.c || tv.c == tv.a)
                    return $"repeated vertex id in tri {tid}";
                for (int k = 0; k < 3; ++k) {
                    int vid = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    Vector3d p = mesh.GetVertex(vid);
                    if (double.IsNaN(p.x) || double.IsNaN(p.y) || double.IsNaN(p.z) ||
                        double.IsInfinity(p.x) || double.IsInfinity(p.y) || double.IsInfinity(p.z))
                        return $"non-finite vertex {vid}";
                    if (!vtxTris.TryGetValue(vid, out List<Index3i> vt))
                        vtxTris[vid] = vt = new List<Index3i>();
                    vt.Add(tv);
                }
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k) {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    long dk = ((long)u << 32) | (uint)v;
                    directed.TryGetValue(dk, out int dc);
                    if (dc >= 1) return $"duplicate directed edge ({u},{v})";
                    directed[dk] = dc + 1;

                    int lo = u < v ? u : v, hi = u < v ? v : u;
                    long uk = ((long)lo << 32) | (uint)hi;
                    undirected.TryGetValue(uk, out int uc);
                    undirected[uk] = uc + 1;
                }
            }
            foreach (var kv in undirected) {
                int u = (int)(kv.Key >> 32), v = (int)(uint)kv.Key;
                if (kv.Value == 1) return $"open boundary edge ({u},{v})";
                if (kv.Value > 2) return $"non-manifold edge ({u},{v}) valence={kv.Value}";
            }
            foreach (var kv in vtxTris) {
                int v = kv.Key;
                List<Index3i> tris = kv.Value;
                var next = new Dictionary<int, int>(tris.Count);
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i t = tris[i];
                    int a, b;
                    if (t.a == v) { a = t.b; b = t.c; }
                    else if (t.b == v) { a = t.c; b = t.a; }
                    else { a = t.a; b = t.b; }
                    if (next.ContainsKey(a)) return $"bowtie vertex {v}";
                    next[a] = b;
                }
                int start = next.Keys.First();
                int cur = start, steps = 0;
                while (next.TryGetValue(cur, out cur) && steps <= tris.Count) {
                    steps++;
                    if (cur == start) break;
                }
                if (steps != tris.Count) return $"bowtie vertex {v} (multiple fans)";
            }
            return "";
        }

        /// <summary>Independent edge-connected component decomposition of TriMeshData.</summary>
        public static List<ComponentInfo> Components(DMesh3 mesh, TriMeshData data)
        {
            int n = data.Tris.Length;
            var comps = new List<ComponentInfo>();
            if (n == 0) return comps;

            var edgeToTris = new Dictionary<long, List<int>>(n * 2, LongKeyEq.Instance);
            for (int i = 0; i < n; ++i) {
                Index3i tv = mesh.GetTriangle(data.Tris[i].Id);
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k) {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    int lo = u < v ? u : v, hi = u < v ? v : u;
                    long ek = ((long)lo << 32) | (uint)hi;
                    if (!edgeToTris.TryGetValue(ek, out List<int> list))
                        edgeToTris[ek] = list = new List<int>(2);
                    list.Add(i);
                }
            }

            var vis = new bool[n];
            var q = new Queue<int>();
            for (int i = 0; i < n; ++i) {
                if (vis[i]) continue;
                vis[i] = true;
                q.Enqueue(i);
                var ci = new ComponentInfo {
                    IsClosed = true,
                    Min = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity),
                    Max = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity)
                };
                Vector3d origin = data.Tris[i].A;
                double vol6 = 0.0;

                while (q.Count > 0) {
                    int cur = q.Dequeue();
                    ci.TriIndices.Add(cur);
                    TriData td = data.Tris[cur];
                    ci.Area += td.Area;
                    vol6 += Dot(Sub(td.A, origin), Cross(Sub(td.B, origin), Sub(td.C, origin)));
                    ci.Min = new Vector3d(Math.Min(ci.Min.x, td.MinX), Math.Min(ci.Min.y, td.MinY), Math.Min(ci.Min.z, td.MinZ));
                    ci.Max = new Vector3d(Math.Max(ci.Max.x, td.MaxX), Math.Max(ci.Max.y, td.MaxY), Math.Max(ci.Max.z, td.MaxZ));

                    Index3i tv = mesh.GetTriangle(td.Id);
                    int[] vs = { tv.a, tv.b, tv.c };
                    for (int k = 0; k < 3; ++k) {
                        int u = vs[k], v = vs[(k + 1) % 3];
                        int lo = u < v ? u : v, hi = u < v ? v : u;
                        long ek = ((long)lo << 32) | (uint)hi;
                        List<int> nbrs = edgeToTris[ek];
                        if (nbrs.Count != 2) ci.IsClosed = false;
                        for (int m = 0; m < nbrs.Count; ++m) {
                            int nb = nbrs[m];
                            if (!vis[nb]) { vis[nb] = true; q.Enqueue(nb); }
                        }
                    }
                }
                ci.SignedVolume = vol6 / 6.0;
                comps.Add(ci);
            }
            return comps;
        }

        // ---- Independent Lazy-Exact BigInteger Self-Intersection Scan (NO triangle-count skip!) ----
        public sealed class ExactIntersectionReport
        {
            public int ZeroAreaTriangles;
            public int NearDegenerateTriangles;
            public int CrossingPairs;
            public int CoplanarOverlapPairs;
            public int SharedEdgeOverlapPairs;
            public int TrianglesChecked;
            public string FirstDetail = "";
            public int TotalIntersections { get { return CrossingPairs + CoplanarOverlapPairs + SharedEdgeOverlapPairs; } }
        }

        struct BigRat3
        {
            public readonly BigInteger X, Y, Z;
            public BigRat3(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
            public static BigRat3 operator -(BigRat3 a, BigRat3 b) => new BigRat3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static BigRat3 Cross(BigRat3 a, BigRat3 b) => new BigRat3(
                a.Y * b.Z - a.Z * b.Y,
                a.Z * b.X - a.X * b.Z,
                a.X * b.Y - a.Y * b.X);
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
            var exact = new BigRat3[6];
            for (int k = 0; k < 6; ++k) {
                DoubleToDyadic(pts[k].x, out BigInteger mx, out int ex);
                DoubleToDyadic(pts[k].y, out BigInteger my, out int ey);
                DoubleToDyadic(pts[k].z, out BigInteger mz, out int ez);
                exact[k] = new BigRat3(
                    mx.IsZero ? BigInteger.Zero : (mx << (ex - minExp)),
                    my.IsZero ? BigInteger.Zero : (my << (ey - minExp)),
                    mz.IsZero ? BigInteger.Zero : (mz << (ez - minExp)));
            }
            A = new[] { exact[0], exact[1], exact[2] };
            B = new[] { exact[3], exact[4], exact[5] };
        }

        static int Orient3dExact(BigRat3 a, BigRat3 b, BigRat3 c, BigRat3 d) =>
            BigRat3.Dot(BigRat3.Cross(b - a, c - a), d - a).Sign;

        static int Orient2dProj(BigRat3 a, BigRat3 b, BigRat3 c, int dropAxis)
        {
            BigInteger ax, ay, bx, by, cx, cy;
            if (dropAxis == 0) { ax = a.Y; ay = a.Z; bx = b.Y; by = b.Z; cx = c.Y; cy = c.Z; }
            else if (dropAxis == 1) { ax = a.Z; ay = a.X; bx = b.Z; by = b.X; cx = c.Z; cy = c.X; }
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

        static bool SegSegIntersect2d(BigRat3 p1, BigRat3 p2, BigRat3 q1, BigRat3 q2, int drop, bool strictInterior)
        {
            int o1 = Orient2dProj(p1, p2, q1, drop);
            int o2 = Orient2dProj(p1, p2, q2, drop);
            int o3 = Orient2dProj(q1, q2, p1, drop);
            int o4 = Orient2dProj(q1, q2, p2, drop);
            if (o1 * o2 < 0 && o3 * o4 < 0) return true;
            if (strictInterior) return false;
            if (o1 == 0 && OnSeg2d(p1, p2, q1, drop)) return true;
            if (o2 == 0 && OnSeg2d(p1, p2, q2, drop)) return true;
            if (o3 == 0 && OnSeg2d(q1, q2, p1, drop)) return true;
            if (o4 == 0 && OnSeg2d(q1, q2, p2, drop)) return true;
            return false;
        }

        static bool PointInTri2d(BigRat3 a, BigRat3 b, BigRat3 c, BigRat3 p, int drop, bool strict)
        {
            int o1 = Orient2dProj(a, b, p, drop);
            int o2 = Orient2dProj(b, c, p, drop);
            int o3 = Orient2dProj(c, a, p, drop);
            if (strict)
                return (o1 > 0 && o2 > 0 && o3 > 0) || (o1 < 0 && o2 < 0 && o3 < 0);
            bool hasPos = o1 > 0 || o2 > 0 || o3 > 0;
            bool hasNeg = o1 < 0 || o2 < 0 || o3 < 0;
            return !(hasPos && hasNeg);
        }

        static bool CoplanarTrisOverlap(BigRat3[] t1, BigRat3[] t2, BigRat3 n, int sharedVerts)
        {
            BigInteger ax = BigInteger.Abs(n.X), ay = BigInteger.Abs(n.Y), az = BigInteger.Abs(n.Z);
            int drop = (ax >= ay && ax >= az) ? 0 : (ay >= az ? 1 : 2);
            if (sharedVerts == 0) {
                for (int i = 0; i < 3; ++i)
                    if (PointInTri2d(t1[0], t1[1], t1[2], t2[i], drop, false) ||
                        PointInTri2d(t2[0], t2[1], t2[2], t1[i], drop, false))
                        return true;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (SegSegIntersect2d(t1[i], t1[(i + 1) % 3], t2[j], t2[(j + 1) % 3], drop, false))
                            return true;
                return false;
            }
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (SegSegIntersect2d(t1[i], t1[(i + 1) % 3], t2[j], t2[(j + 1) % 3], drop, true))
                        return true;
            BigRat3 c1 = new BigRat3(t1[0].X + t1[1].X + t1[2].X, t1[0].Y + t1[1].Y + t1[2].Y, t1[0].Z + t1[1].Z + t1[2].Z);
            BigRat3[] t2s = {
                new BigRat3(3 * t2[0].X, 3 * t2[0].Y, 3 * t2[0].Z),
                new BigRat3(3 * t2[1].X, 3 * t2[1].Y, 3 * t2[1].Z),
                new BigRat3(3 * t2[2].X, 3 * t2[2].Y, 3 * t2[2].Z)
            };
            if (PointInTri2d(t2s[0], t2s[1], t2s[2], c1, drop, true)) return true;
            BigRat3 c2 = new BigRat3(t2[0].X + t2[1].X + t2[2].X, t2[0].Y + t2[1].Y + t2[2].Y, t2[0].Z + t2[1].Z + t2[2].Z);
            BigRat3[] t1s = {
                new BigRat3(3 * t1[0].X, 3 * t1[0].Y, 3 * t1[0].Z),
                new BigRat3(3 * t1[1].X, 3 * t1[1].Y, 3 * t1[1].Z),
                new BigRat3(3 * t1[2].X, 3 * t1[2].Y, 3 * t1[2].Z)
            };
            return PointInTri2d(t1s[0], t1s[1], t1s[2], c2, drop, true);
        }

        static bool SegCrossesTriExact(BigRat3 p, BigRat3 q, BigRat3 a, BigRat3 b, BigRat3 c, int op, int oq, bool allowBoundary)
        {
            if (op == 0 && oq == 0) return false;
            if ((op > 0 && oq > 0) || (op < 0 && oq < 0)) return false;
            if (op < 0 || oq > 0) { var tmp = p; p = q; q = tmp; }
            int s0 = Orient3dExact(p, q, a, b);
            int s1 = Orient3dExact(p, q, b, c);
            int s2 = Orient3dExact(p, q, c, a);
            if (allowBoundary)
                return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
            return (s0 > 0 && s1 > 0 && s2 > 0) || (s0 < 0 && s1 < 0 && s2 < 0);
        }

        // Certified fast double pre-filter for Orient3d: returns +1/-1 if clearly separated, 0 if uncertain (triggers exact BigInteger).
        static int FastOrient3dSign(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            double ax = b.x - a.x, ay = b.y - a.y, az = b.z - a.z;
            double bx = c.x - a.x, by = c.y - a.y, bz = c.z - a.z;
            double cx = d.x - a.x, cy = d.y - a.y, cz = d.z - a.z;
            double m = Math.Max(Math.Max(Math.Abs(ax), Math.Max(Math.Abs(ay), Math.Abs(az))),
                       Math.Max(Math.Max(Math.Abs(bx), Math.Max(Math.Abs(by), Math.Abs(bz))),
                                Math.Max(Math.Abs(cx), Math.Max(Math.Abs(cy), Math.Abs(cz)))));
            double det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
            double err = 1e-11 * m * m * m;
            if (det > err) return 1;
            if (det < -err) return -1;
            return 0;
        }

        /// <summary>
        /// Exact BigInteger triangle-triangle self-intersection scan with NO triangle-count skip.
        /// Uses sorted X-axis sweep + conservative floating-point separation prefilter, calling exact
        /// BigInteger predicates on EVERY candidate pair that is not provably separated.
        /// </summary>
        public static ExactIntersectionReport CheckExactIntersections(DMesh3 mesh, TriMeshData data = null, bool stopAtFirst = false)
        {
            var rep = new ExactIntersectionReport();
            if (mesh == null || mesh.TriangleCount == 0) return rep;
            if (data == null) data = new TriMeshData(mesh);
            int n = data.Tris.Length;
            rep.TrianglesChecked = n;
            double degenAreaFloor = 1e-12 * data.Diag * data.Diag;

            var triVids = new Index3i[n];
            for (int i = 0; i < n; ++i) {
                triVids[i] = mesh.GetTriangle(data.Tris[i].Id);
                if (data.Tris[i].Area == 0.0) rep.ZeroAreaTriangles++;
                if (data.Tris[i].Area < degenAreaFloor) rep.NearDegenerateTriangles++;
            }

            int[] order = data.SortedByMinX;
            for (int ii = 0; ii < n; ++ii) {
                int i = order[ii];
                TriData ti = data.Tris[i];
                Index3i vi = triVids[i];

                for (int jj = ii + 1; jj < n; ++jj) {
                    int j = order[jj];
                    TriData tj = data.Tris[j];
                    if (tj.MinX > ti.MaxX) break;
                    if (tj.MinY > ti.MaxY || tj.MaxY < ti.MinY || tj.MinZ > ti.MaxZ || tj.MaxZ < ti.MinZ) continue;

                    Index3i vj = triVids[j];
                    int shared = 0;
                    if (vi.a == vj.a || vi.a == vj.b || vi.a == vj.c) shared++;
                    if (vi.b == vj.a || vi.b == vj.b || vi.b == vj.c) shared++;
                    if (vi.c == vj.a || vi.c == vj.b || vi.c == vj.c) shared++;
                    if (shared == 3) {
                        rep.CoplanarOverlapPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"duplicate tris ({ti.Id},{tj.Id})";
                        if (stopAtFirst) return rep;
                        continue;
                    }

                    // Fast conservative separation prefilter before exact BigInteger conversion
                    int fo0 = FastOrient3dSign(ti.A, ti.B, ti.C, tj.A);
                    int fo1 = FastOrient3dSign(ti.A, ti.B, ti.C, tj.B);
                    int fo2 = FastOrient3dSign(ti.A, ti.B, ti.C, tj.C);
                    if ((fo0 > 0 && fo1 > 0 && fo2 > 0) || (fo0 < 0 && fo1 < 0 && fo2 < 0)) continue;
                    if (shared == 2 && (fo0 != 0 || fo1 != 0 || fo2 != 0)) continue; // non-coplanar edge neighbors!

                    int fp0 = FastOrient3dSign(tj.A, tj.B, tj.C, ti.A);
                    int fp1 = FastOrient3dSign(tj.A, tj.B, tj.C, ti.B);
                    int fp2 = FastOrient3dSign(tj.A, tj.B, tj.C, ti.C);
                    if ((fp0 > 0 && fp1 > 0 && fp2 > 0) || (fp0 < 0 && fp1 < 0 && fp2 < 0)) continue;

                    // Exact BigInteger decision on all remaining pairs!
                    PairToExact(ti, tj, out BigRat3[] A, out BigRat3[] B);
                    BigRat3 nA = BigRat3.Cross(A[1] - A[0], A[2] - A[0]);
                    BigRat3 nB = BigRat3.Cross(B[1] - B[0], B[2] - B[0]);
                    if (nA.IsZero || nB.IsZero) continue;

                    int o0 = Orient3dExact(A[0], A[1], A[2], B[0]);
                    int o1 = Orient3dExact(A[0], A[1], A[2], B[1]);
                    int o2 = Orient3dExact(A[0], A[1], A[2], B[2]);
                    if ((o0 > 0 && o1 > 0 && o2 > 0) || (o0 < 0 && o1 < 0 && o2 < 0)) continue;

                    if (o0 == 0 && o1 == 0 && o2 == 0) {
                        if (CoplanarTrisOverlap(A, B, nA, shared)) {
                            if (shared == 2) rep.SharedEdgeOverlapPairs++;
                            else rep.CoplanarOverlapPairs++;
                            if (rep.FirstDetail == "") rep.FirstDetail = $"coplanar overlap ({ti.Id},{tj.Id}) shared={shared}";
                            if (stopAtFirst) return rep;
                        }
                        continue;
                    }
                    if (shared == 2) continue;

                    int p0 = Orient3dExact(B[0], B[1], B[2], A[0]);
                    int p1 = Orient3dExact(B[0], B[1], B[2], A[1]);
                    int p2 = Orient3dExact(B[0], B[1], B[2], A[2]);
                    if ((p0 > 0 && p1 > 0 && p2 > 0) || (p0 < 0 && p1 < 0 && p2 < 0)) continue;

                    bool allowBdry = (shared == 0);
                    bool hit = false;
                    int[] bo = { o0, o1, o2 };
                    for (int e = 0; e < 3 && !hit; ++e) {
                        int e2 = (e + 1) % 3;
                        if (shared == 1) {
                            int vbe = e == 0 ? vj.a : (e == 1 ? vj.b : vj.c);
                            int vbe2 = e2 == 0 ? vj.a : (e2 == 1 ? vj.b : vj.c);
                            if (vbe == vi.a || vbe == vi.b || vbe == vi.c || vbe2 == vi.a || vbe2 == vi.b || vbe2 == vi.c)
                                continue;
                        }
                        if (SegCrossesTriExact(B[e], B[e2], A[0], A[1], A[2], bo[e], bo[e2], allowBdry))
                            hit = true;
                    }
                    int[] ao = { p0, p1, p2 };
                    for (int e = 0; e < 3 && !hit; ++e) {
                        int e2 = (e + 1) % 3;
                        if (shared == 1) {
                            int vae = e == 0 ? vi.a : (e == 1 ? vi.b : vi.c);
                            int vae2 = e2 == 0 ? vi.a : (e2 == 1 ? vi.b : vi.c);
                            if (vae == vj.a || vae == vj.b || vae == vj.c || vae2 == vj.a || vae2 == vj.b || vae2 == vj.c)
                                continue;
                        }
                        if (SegCrossesTriExact(A[e], A[e2], B[0], B[1], B[2], ao[e], ao[e2], allowBdry))
                            hit = true;
                    }
                    if (hit) {
                        rep.CrossingPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"crossing ({ti.Id},{tj.Id}) shared={shared}";
                        if (stopAtFirst) return rep;
                    }
                }
            }
            return rep;
        }

        // ---- Documented Per-Method Offset Limits ----
        public sealed class OffsetMethodLimit
        {
            public string MethodName = "";
            public double Distance;
            public bool IsMitered;
            public MeshMiteredOffset.OffsetModes MiterMode;
            public double MiterLimit = 1.0;
            public double LowerDistTol;
            public double MaxResultDist;
            public double MissingSurfaceTol;
            public double ClearanceMargin;
            public double ThinTipAllowance;
            public bool RequireZeroIntersections;
            public bool AllowContacts;
        }

        public static class MethodLimits
        {
            /// <summary>
            /// Documented limits for gs.MeshOffset (docs/guides/contouring-and-offsets.md &amp; MeshOffset.cs):
            /// - Every point x of Result satisfies |sd(x) - Distance| &lt;= BandDeviation, and when BandCertified == true,
            ///   BandDeviation &lt;= BandTolerance (default 0.5 * UsedCellSize) and MissingBound &lt;= BandTolerance.
            /// - When SelfIntersectionFree == true: zero exact self-intersections and zero triangles below 1e-12 * diag^2.
            /// - When SurfaceComplete == true: every point of the offset surface is within MissingBound (&lt;= BandTolerance)
            ///   of Result (except tips thinner than 0.02 cells up to 1 cell long when MissingThinPoints > 0).
            /// </summary>
            public static OffsetMethodLimit ForMeshOffset(MeshOffset op, double inputDiag)
            {
                double ad = Math.Abs(op.Distance);
                double effBandTol = op.BandTolerance > 0 ? op.BandTolerance : 0.5 * op.UsedCellSize;
                double eps = 1e-6 * Math.Max(ad, inputDiag) + 1e-12;
                double distTol = op.BandCertified
                    ? Math.Min(op.BandDeviation, effBandTol) + eps
                    : op.BandDeviation + eps;
                double missTol = op.SurfaceComplete
                    ? Math.Min(op.MissingBound, effBandTol) + eps
                    : (double.IsInfinity(op.MissingBound) ? double.PositiveInfinity : op.MissingBound + eps);

                return new OffsetMethodLimit {
                    MethodName = "MeshOffset",
                    Distance = op.Distance,
                    IsMitered = false,
                    LowerDistTol = distTol,
                    MaxResultDist = ad + distTol,
                    MissingSurfaceTol = missTol,
                    ClearanceMargin = Math.Max(1e-6 * ad, 1e-9 * inputDiag),
                    ThinTipAllowance = (op.MissingThinPoints > 0 && op.SurfaceComplete) ? (op.UsedCellSize + effBandTol + eps) : 0.0,
                    RequireZeroIntersections = op.SelfIntersectionFree,
                    AllowContacts = false
                };
            }

            /// <summary>
            /// Documented limits for gs.MeshMiteredOffset (docs/guides/contouring-and-offsets.md &amp; MeshMiteredOffset.cs):
            /// - Planar faces stay at Distance (up to rounding drift min(1e-5 * diag, 0.05 * d), plus 1e-3 * d weld on Inward convex fast path).
            /// - Convex creases/corners extend up to MiterLimit * sqrt(3) * d (verified to 1.05x).
            /// - DoubleSided open-boundary rim walls lie at distance [0, d] from open boundary edges.
            /// - When SafeRounding == true and Status == Success: closed, 2-manifold, positively oriented,
            ///   zero crossing self-intersections (exact touching contacts allowed when Contacts > 0).
            /// </summary>
            public static OffsetMethodLimit ForMeshMiteredOffset(MeshMiteredOffset op, double inputDiag)
            {
                double d = op.Distance;
                double roundBound = op.SafeRounding
                    ? Math.Min(1e-5 * inputDiag, 0.05 * d)
                    : 1e-7 * Math.Max(d, inputDiag);
                double lowerTol = op.Mode == MeshMiteredOffset.OffsetModes.Inward
                    ? Math.Max(roundBound + 1e-5 * d, 2.5e-3 * d)
                    : roundBound + 5e-4 * d;
                double upperMax = op.MiterLimit * Math.Sqrt(3.0) * d * 1.05 + roundBound + 1e-6 * inputDiag;

                return new OffsetMethodLimit {
                    MethodName = $"MeshMiteredOffset({op.Mode})",
                    Distance = op.Mode == MeshMiteredOffset.OffsetModes.Inward ? -d : d,
                    IsMitered = true,
                    MiterMode = op.Mode,
                    MiterLimit = op.MiterLimit,
                    LowerDistTol = lowerTol,
                    MaxResultDist = upperMax,
                    MissingSurfaceTol = lowerTol,
                    ClearanceMargin = Math.Max(1e-5 * d, 1e-8 * inputDiag),
                    ThinTipAllowance = 0.0,
                    RequireZeroIntersections = op.SafeRounding && op.Contacts == 0,
                    AllowContacts = op.Contacts > 0
                };
            }
        }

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

        /// <summary>
        /// Full independent verification of a non-empty offset result (Distance, Missing Surface,
        /// Side via Sum of Solid Angles per part &amp; total, ClosedManifold, Exact Intersections).
        /// </summary>
        public static string VerifyOffsetResult(
            DMesh3 input,
            DMesh3 result,
            OffsetMethodLimit lim,
            bool inputIsOpen = false,
            int maxMissingSamplesPerTri = 4)
        {
            if (result == null) return $"{lim.MethodName}: result is null";
            string cm = ClosedManifold(result);
            if (cm != "") return $"{lim.MethodName}: not closed 2-manifold ({cm})";

            var inData = new TriMeshData(input, computeOpenBoundary: inputIsOpen, buildBvh: true);
            var resData = new TriMeshData(result, computeOpenBoundary: false, buildBvh: !double.IsInfinity(lim.MissingSurfaceTol));
            double ad = Math.Abs(lim.Distance);
            bool isOutward = !lim.IsMitered ? (lim.Distance > 0) : (lim.MiterMode == MeshMiteredOffset.OffsetModes.Outward);
            bool isInward = !lim.IsMitered ? (lim.Distance < 0) : (lim.MiterMode == MeshMiteredOffset.OffsetModes.Inward);
            bool isDouble = lim.IsMitered && lim.MiterMode == MeshMiteredOffset.OffsetModes.DoubleSided;

            // 1. Exact BigInteger self-intersection check (no triangle-count skip!)
            if (lim.RequireZeroIntersections || lim.AllowContacts) {
                var ix = CheckExactIntersections(result, resData, stopAtFirst: true);
                if (lim.RequireZeroIntersections && ix.TotalIntersections > 0)
                    return $"{lim.MethodName}: exact self-intersection found ({ix.FirstDetail})";
                if (lim.AllowContacts && (ix.CrossingPairs > 0 || ix.CoplanarOverlapPairs > 0))
                    return $"{lim.MethodName}: proper crossing/coplanar overlap despite Contacts ({ix.FirstDetail})";
            }

            // 2. Exact 10-pt/tri distance check from EVERY result triangle to input (up to 4 threads)
            if (resData.Tris.Length == 0) return $"{lim.MethodName}: 0 result points checked";
            double worstErr = 0.0;
            string worstDetail = "";
            string immediateSideErr = "";
            object errLock = new object();

            Parallel.For(0, resData.Tris.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 },
                () => new Vector3d[10],
                (i, loopState, samples) => {
                    if (immediateSideErr != "") return samples;
                    TriData t = resData.Tris[i];
                    FillTenSamples(t, samples);
                    for (int s = 0; s < 10; ++s) {
                        Vector3d p = samples[s];
                        double uDist = inData.ExactMinDist(p);

                        if (!lim.IsMitered) {
                            bool inside = inData.IsInsideExact(p);
                            double sd = inside ? -uDist : uDist;
                            double err = Math.Abs(sd - lim.Distance);
                            if (err > lim.LowerDistTol) {
                                double wExact = SumOfSolidAngles(inData, p);
                                sd = wExact > 0.5 ? -uDist : uDist;
                                err = Math.Abs(sd - lim.Distance);
                                if (err > lim.LowerDistTol) {
                                    lock (errLock) {
                                        if (err > worstErr) {
                                            worstErr = err;
                                            worstDetail = string.Format(CultureInfo.InvariantCulture,
                                                "result dist violation at tri {0} pt ({1:G6},{2:G6},{3:G6}): sd={4:G8}, want={5:G8}, err={6:G5} > tol={7:G5}",
                                                t.Id, p.x, p.y, p.z, sd, lim.Distance, err, lim.LowerDistTol);
                                        }
                                    }
                                }
                            }
                        } else {
                            bool isRimExempt = isDouble && inputIsOpen && inData.OpenBoundarySegments.Count > 0 &&
                                inData.MinDistToOpenBoundary(p) <= ad + lim.LowerDistTol * 2.0 + 0.05 * ad;

                            if (!isRimExempt && uDist < ad - lim.LowerDistTol) {
                                double deficit = ad - uDist;
                                lock (errLock) {
                                    if (deficit > worstErr) {
                                        worstErr = deficit;
                                        worstDetail = string.Format(CultureInfo.InvariantCulture,
                                            "mitered result too close to input at tri {0} pt ({1:G6},{2:G6},{3:G6}): dist={4:G8} < d={5:G8} - tol={6:G5}",
                                            t.Id, p.x, p.y, p.z, uDist, ad, lim.LowerDistTol);
                                    }
                                }
                            }
                            if (uDist > lim.MaxResultDist) {
                                double excess = uDist - lim.MaxResultDist;
                                lock (errLock) {
                                    if (excess > worstErr) {
                                        worstErr = excess;
                                        worstDetail = string.Format(CultureInfo.InvariantCulture,
                                            "mitered result exceeds max miter bound at tri {0} pt ({1:G6},{2:G6},{3:G6}): dist={4:G8} > max={5:G8}",
                                            t.Id, p.x, p.y, p.z, uDist, lim.MaxResultDist);
                                    }
                                }
                            }
                            if (!isDouble) {
                                bool inside = inData.IsInsideExact(p);
                                if (isOutward && inside && uDist > lim.LowerDistTol) {
                                    double wExact = SumOfSolidAngles(inData, p);
                                    if (wExact > 0.5) {
                                        lock (errLock) {
                                            if (immediateSideErr == "")
                                                immediateSideErr = string.Format(CultureInfo.InvariantCulture,
                                                    "{0}: Outward result point ({1:G6},{2:G6},{3:G6}) lies INSIDE input (wIn={4:F3}, dist={5:G5})",
                                                    lim.MethodName, p.x, p.y, p.z, wExact, uDist);
                                        }
                                        loopState.Stop();
                                        return samples;
                                    }
                                }
                                if (isInward && !inside && uDist > lim.LowerDistTol) {
                                    double wExact = SumOfSolidAngles(inData, p);
                                    if (wExact < 0.5) {
                                        lock (errLock) {
                                            if (immediateSideErr == "")
                                                immediateSideErr = string.Format(CultureInfo.InvariantCulture,
                                                    "{0}: Inward result point ({1:G6},{2:G6},{3:G6}) lies OUTSIDE input (wIn={4:F3}, dist={5:G5})",
                                                    lim.MethodName, p.x, p.y, p.z, wExact, uDist);
                                        }
                                        loopState.Stop();
                                        return samples;
                                    }
                                }
                            }
                        }
                    }
                    return samples;
                },
                _ => { });
            if (immediateSideErr != "") return immediateSideErr;
            if (worstDetail != "") return $"{lim.MethodName}: {worstDetail}";

            // 3. Side check via exact Sum of Solid Angles — per connected part AND in total!
            string sideErr = VerifySideSolidAngles(input, inData, result, resData, lim, inputIsOpen);
            if (sideErr != "") return sideErr;

            // 4. Missing-surface check: step from input triangles along normal by offset distance d!
            if (!double.IsInfinity(lim.MissingSurfaceTol)) {
                string missErr = VerifyMissingSurface(inData, resData, lim, inputIsOpen, maxMissingSamplesPerTri);
                if (missErr != "") return missErr;
            }

            return "";
        }

        static string VerifySideSolidAngles(
            DMesh3 input, TriMeshData inData, DMesh3 result, TriMeshData resData,
            OffsetMethodLimit lim, bool inputIsOpen)
        {
            var inComps = Components(input, inData);
            var resComps = Components(result, resData);
            if (resComps.Count == 0) return $"{lim.MethodName}: 0 result components";

            double ad = Math.Abs(lim.Distance);
            bool isOutward = !lim.IsMitered ? (lim.Distance > 0) : (lim.MiterMode == MeshMiteredOffset.OffsetModes.Outward);
            bool isInward = !lim.IsMitered ? (lim.Distance < 0) : (lim.MiterMode == MeshMiteredOffset.OffsetModes.Inward);
            bool isDouble = lim.IsMitered && lim.MiterMode == MeshMiteredOffset.OffsetModes.DoubleSided;

            double totalVol = 0.0;
            for (int c = 0; c < resComps.Count; ++c) {
                totalVol += resComps[c].SignedVolume;
                if (resComps[c].SignedVolume < 0.0) {
                    TriData repTri = resData.Tris[resComps[c].TriIndices[0]];
                    Vector3d pt = Scale(Add(Add(repTri.A, repTri.B), repTri.C), 1.0 / 3.0);
                    double outerSum = 0.0;
                    for (int k = 0; k < resComps.Count; ++k) {
                        if (k == c) continue;
                        outerSum += SumOfSolidAngles(resData, resComps[k], pt);
                    }
                    if (outerSum < 0.5)
                        return $"{lim.MethodName}: result component {c} has negative volume {resComps[c].SignedVolume:G6} and is NOT enclosed (outer solid-angle sum={outerSum:F3})";
                }
            }
            if (totalVol <= 0.0)
                return $"{lim.MethodName}: result total signed volume {totalVol:G6} <= 0";

            if (isOutward && !inputIsOpen) {
                // Grown solid must contain EVERY part of the input (checked per part AND summed across all result parts)!
                for (int c = 0; c < inComps.Count; ++c) {
                    var ic = inComps[c];
                    int step = Math.Max(1, ic.TriIndices.Count / 12);
                    for (int idx = 0; idx < ic.TriIndices.Count; idx += step) {
                        TriData t = inData.Tris[ic.TriIndices[idx]];
                        Vector3d p = Scale(Add(Add(t.A, t.B), t.C), 1.0 / 3.0);
                        double sumParts = 0.0;
                        for (int rc = 0; rc < resComps.Count; ++rc)
                            sumParts += SumOfSolidAngles(resData, resComps[rc], p);
                        if (sumParts < 0.5)
                            return string.Format(CultureInfo.InvariantCulture,
                                "{0}: grown solid does NOT contain input part {1} point ({2:G6},{3:G6},{4:G6}) (solid-angle sum={5:F3})",
                                lim.MethodName, c, p.x, p.y, p.z, sumParts);
                    }
                }
            } else if (isInward && !inputIsOpen) {
                // Shrunken solid must lie INSIDE the input — check EVERY part of result AND total!
                for (int rc = 0; rc < resComps.Count; ++rc) {
                    var comp = resComps[rc];
                    int step = Math.Max(1, comp.TriIndices.Count / 12);
                    for (int idx = 0; idx < comp.TriIndices.Count; idx += step) {
                        TriData t = resData.Tris[comp.TriIndices[idx]];
                        Vector3d p = Scale(Add(Add(t.A, t.B), t.C), 1.0 / 3.0);
                        double sumInParts = 0.0;
                        for (int ic = 0; ic < inComps.Count; ++ic)
                            sumInParts += SumOfSolidAngles(inData, inComps[ic], p);
                        if (sumInParts < 0.5)
                            return string.Format(CultureInfo.InvariantCulture,
                                "{0}: shrunken result part {1} point ({2:G6},{3:G6},{4:G6}) lies OUTSIDE input (input solid-angle sum={5:F3})",
                                lim.MethodName, rc, p.x, p.y, p.z, sumInParts);
                    }
                }
            } else if (isDouble) {
                double rimSkip = 0.1 * ad + lim.LowerDistTol;
                for (int c = 0; c < inComps.Count; ++c) {
                    var ic = inComps[c];
                    int step = Math.Max(1, ic.TriIndices.Count / 12);
                    for (int idx = 0; idx < ic.TriIndices.Count; idx += step) {
                        TriData t = inData.Tris[ic.TriIndices[idx]];
                        Vector3d p = Scale(Add(Add(t.A, t.B), t.C), 1.0 / 3.0);
                        if (inputIsOpen && inData.OpenBoundarySegments.Count > 0 && inData.MinDistToOpenBoundary(p) <= rimSkip)
                            continue;
                        double sumParts = 0.0;
                        for (int rc = 0; rc < resComps.Count; ++rc)
                            sumParts += SumOfSolidAngles(resData, resComps[rc], p);
                        if (sumParts < 0.5)
                            return string.Format(CultureInfo.InvariantCulture,
                                "{0}: DoubleSided shell does NOT contain input part {1} face point ({2:G6},{3:G6},{4:G6}) (solid-angle sum={5:F3})",
                                lim.MethodName, c, p.x, p.y, p.z, sumParts);
                    }
                }
            }

            return "";
        }

        static string VerifyMissingSurface(
            TriMeshData inData, TriMeshData resData, OffsetMethodLimit lim,
            bool inputIsOpen, int maxSamplesPerTri)
        {
            double ad = Math.Abs(lim.Distance);
            bool isOutward = !lim.IsMitered ? (lim.Distance > 0) : (lim.MiterMode == MeshMiteredOffset.OffsetModes.Outward);
            bool isInward = !lim.IsMitered ? (lim.Distance < 0) : (lim.MiterMode == MeshMiteredOffset.OffsetModes.Inward);
            bool isDouble = lim.IsMitered && lim.MiterMode == MeshMiteredOffset.OffsetModes.DoubleSided;

            double[] dirs = isDouble ? new[] { 1.0, -1.0 } : new[] { isOutward ? 1.0 : -1.0 };
            double[,] bary = maxSamplesPerTri <= 4
                ? new[,] { { 1.0 / 3, 1.0 / 3, 1.0 / 3 }, { 0.7, 0.15, 0.15 }, { 0.15, 0.7, 0.15 }, { 0.15, 0.15, 0.7 } }
                : new[,] {
                    { 1.0 / 3, 1.0 / 3, 1.0 / 3 },
                    { 0.75, 0.125, 0.125 }, { 0.125, 0.75, 0.125 }, { 0.125, 0.125, 0.75 },
                    { 0.45, 0.45, 0.10 }, { 0.45, 0.10, 0.45 }, { 0.10, 0.45, 0.45 },
                    { 0.88, 0.06, 0.06 }, { 0.06, 0.88, 0.06 }, { 0.06, 0.06, 0.88 }
                };
            int nBary = bary.GetLength(0);
            double miterReach = lim.MiterLimit * Math.Sqrt(3.0) * ad + lim.ClearanceMargin;
            double tol = lim.MissingSurfaceTol + lim.ThinTipAllowance;

            for (int i = 0; i < inData.Tris.Length; ++i) {
                TriData t = inData.Tris[i];
                if (t.Area <= 0.0) continue;
                for (int bi = 0; bi < nBary; ++bi) {
                    Vector3d p = Add(Scale(t.A, bary[bi, 0]), Add(Scale(t.B, bary[bi, 1]), Scale(t.C, bary[bi, 2])));
                    for (int di = 0; di < dirs.Length; ++di) {
                        double s = dirs[di];
                        Vector3d q = Add(p, Scale(t.Normal, s * ad));

                        double dIn = inData.ExactMinDist(q);
                        if (dIn < ad - lim.ClearanceMargin) continue;

                        if (!inputIsOpen) {
                            bool inInside = inData.IsInsideExact(q);
                            if (s > 0 && inInside) continue;
                            if (s < 0 && !inInside) continue;
                        }

                        double dRes = resData.ExactMinDist(q);
                        if (dRes <= tol) continue;

                        if (!lim.IsMitered) {
                            return string.Format(CultureInfo.InvariantCulture,
                                "{0}: missing surface at stepped input point q=({1:G6},{2:G6},{3:G6}) (from tri {4}, dIn={5:G7}): distToResult={6:G6} > tol={7:G6}",
                                lim.MethodName, q.x, q.y, q.z, t.Id, dIn, dRes, tol);
                        } else {
                            double wRes = SumOfSolidAngles(resData, q);
                            if ((isOutward || isDouble) && wRes < 0.5) {
                                return string.Format(CultureInfo.InvariantCulture,
                                    "{0}: missing/recessed surface at cleared point q=({1:G6},{2:G6},{3:G6}) (from tri {4}): outside result (wRes={5:F3}) and distToResult={6:G6} > tol={7:G6}",
                                    lim.MethodName, q.x, q.y, q.z, t.Id, wRes, dRes, tol);
                            }
                            if (isInward && wRes > 0.5) {
                                return string.Format(CultureInfo.InvariantCulture,
                                    "{0}: un-shrunk surface at cleared inward point q=({1:G6},{2:G6},{3:G6}) (from tri {4}): still inside result (wRes={5:F3}) and distToResult={6:G6} > tol={7:G6}",
                                    lim.MethodName, q.x, q.y, q.z, t.Id, wRes, dRes, tol);
                            }
                            if (!inData.AnyDistinctPlaneWithin(q, t.Normal, miterReach)) {
                                return string.Format(CultureInfo.InvariantCulture,
                                    "{0}: shifted flat face at cleared point q=({1:G6},{2:G6},{3:G6}) (from tri {4}, clear of all other planes): distToResult={5:G6} > tol={6:G6}",
                                    lim.MethodName, q.x, q.y, q.z, t.Id, dRes, tol);
                            }
                        }
                    }
                }
            }
            return "";
        }

        public static string VerifyEmptyClaim(DMesh3 input, double absDistance, double margin)
        {
            var inData = new TriMeshData(input);
            var comps = Components(input, inData);
            foreach (var c in comps) {
                if (c.SignedVolume <= 0) continue;
                Vector3d center = Scale(Add(c.Min, c.Max), 0.5);
                var testPts = new List<Vector3d> { center };
                int step = Math.Max(1, c.TriIndices.Count / 24);
                for (int i = 0; i < c.TriIndices.Count; i += step) {
                    TriData t = inData.Tris[c.TriIndices[i]];
                    if (t.Area <= 0) continue;
                    Vector3d p = Scale(Add(Add(t.A, t.B), t.C), 1.0 / 3.0);
                    testPts.Add(Sub(p, Scale(t.Normal, absDistance + 2.0 * margin)));
                }
                foreach (var pt in testPts) {
                    if (SumOfSolidAngles(inData, pt) > 0.5) {
                        double dIn = inData.ExactMinDist(pt);
                        if (dIn > absDistance + margin)
                            return string.Format(CultureInfo.InvariantCulture,
                                "false Empty claim: interior point ({0:G6},{1:G6},{2:G6}) has exact distance {3:G7} > |d|={4:G7} + margin={5:G5}",
                                pt.x, pt.y, pt.z, dIn, absDistance, margin);
                    }
                }
            }
            return "";
        }
    }
}
