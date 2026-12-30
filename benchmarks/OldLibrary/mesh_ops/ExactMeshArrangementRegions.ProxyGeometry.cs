using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // the proxy geometry of a plane: keys, line clipping, contact boxes and flat edges
    internal partial class ExactMeshArrangement
    {
        [MethodImpl(JitHints.Optimize)]
        long count_in_box(List<int> tris, in AxisAlignedBox3d box)
        {
            long k = 0;
            for (int i = 0; i < tris.Count; ++i) {
                AxisAlignedBox3d tb = triangle_box(Triangles[tris[i]]);
                if (boxes_overlap_3d(in tb, in box))
                    k++;
            }
            return k;
        }

        readonly struct NormalizedPlaneKey : IEquatable<NormalizedPlaneKey>
        {
            public readonly BigInteger A, B, C, D;

            public NormalizedPlaneKey(BigInteger a, BigInteger b, BigInteger c, BigInteger d)
            {
                A = a; B = b; C = c; D = d;
            }

            public static NormalizedPlaneKey FromPlane(Plane p)
            {
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(p.A), BigInteger.Abs(p.B));
                g = BigInteger.GreatestCommonDivisor(g, BigInteger.Abs(p.C));
                g = BigInteger.GreatestCommonDivisor(g, BigInteger.Abs(p.D));
                BigInteger a = p.A, b = p.B, c = p.C, d = p.D;
                if (g.IsZero == false && g.IsOne == false) {
                    a /= g; b /= g; c /= g; d /= g;
                }
                int s = a.IsZero == false ? a.CompareTo(BigInteger.Zero)
                    : (b.IsZero == false ? b.CompareTo(BigInteger.Zero) : c.CompareTo(BigInteger.Zero));
                if (s < 0) {
                    a = -a; b = -b; c = -c; d = -d;
                }
                return new NormalizedPlaneKey(a, b, c, d);
            }

            public bool Equals(NormalizedPlaneKey o) { return A == o.A && B == o.B && C == o.C && D == o.D; }
            public override bool Equals(object obj) { return obj is NormalizedPlaneKey o && Equals(o); }
            public override int GetHashCode()
            {
                ulong h = (ulong)(int)(A & int.MaxValue);
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(int)(B & int.MaxValue);
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(int)(C & int.MaxValue);
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(int)(D & int.MaxValue);
                h ^= h >> 33;
                return (int)h ^ (int)(h >> 32);
            }
        }

        readonly struct TriPlaneKey : IEquatable<TriPlaneKey>
        {
            public readonly int Tri;
            public readonly int Mesh;
            public readonly int Plane;

            public TriPlaneKey(int tri, int mesh, int plane) { Tri = tri; Mesh = mesh; Plane = plane; }
            public bool Equals(TriPlaneKey o) { return Tri == o.Tri && Mesh == o.Mesh && Plane == o.Plane; }
            public override bool Equals(object obj) { return obj is TriPlaneKey o && Equals(o); }
            public override int GetHashCode()
            {
                ulong h = (ulong)(uint)Tri;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)Mesh;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)Plane;
                h ^= h >> 33;
                return (int)h ^ (int)(h >> 32);
            }
        }

        readonly struct PlanePlaneKey : IEquatable<PlanePlaneKey>
        {
            public readonly int MeshA, PlaneA, MeshB, PlaneB;

            public PlanePlaneKey(int ma, int pa, int mb, int pb)
            {
                MeshA = ma; PlaneA = pa; MeshB = mb; PlaneB = pb;
            }
            public bool Equals(PlanePlaneKey o) { return MeshA == o.MeshA && PlaneA == o.PlaneA && MeshB == o.MeshB && PlaneB == o.PlaneB; }
            public override bool Equals(object obj) { return obj is PlanePlaneKey o && Equals(o); }
            public override int GetHashCode()
            {
                ulong h = (ulong)(uint)MeshA;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)PlaneA;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)MeshB;
                h = h * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)PlaneB;
                h ^= h >> 33;
                return (int)h ^ (int)(h >> 32);
            }
        }

        sealed class ProxyComponent
        {
            public int Mesh;
            public int PlaneIdx;
            public int Root;
            public int PlaneMeshTriCount;
            public List<int> Triangles;
            public AxisAlignedBox3d Box;
            // (#4050) the boxes that the queries for the needed leaves of the same mesh found so far, and the leaves put off (needed_leaves_put_off)
            public long NeededHits;
            public List<int> PutOff;
        }

        struct PlanePlaneTask
        {
            public PlanePlaneKey Key;
            public AxisAlignedBox3d QueryBox;
        }

        struct LineSweepEvent
        {
            public int PointId;
            public byte Kind; // 0=StartA, 1=StartB, 2=PointA, 3=PointB, 4=EndA, 5=EndB
            public int Index; // triangle index for Start/End; corner-only count for PointA/PointB
        }

        static double linear_min_d(double a, double b) { return a < b ? a : b; }
        static double linear_max_d(double a, double b) { return a > b ? a : b; }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static AxisAlignedBox3d intersect_box(in AxisAlignedBox3d a, in AxisAlignedBox3d b)
        {
            return new AxisAlignedBox3d(
                new Vector3d(linear_max_d(a.Min.x, b.Min.x), linear_max_d(a.Min.y, b.Min.y), linear_max_d(a.Min.z, b.Min.z)),
                new Vector3d(linear_min_d(a.Max.x, b.Max.x), linear_min_d(a.Max.y, b.Max.y), linear_min_d(a.Max.z, b.Max.z)));
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static bool box_nonempty(in AxisAlignedBox3d b)
        {
            return b.Min.x <= b.Max.x && b.Min.y <= b.Max.y && b.Min.z <= b.Max.z;
        }

        bool coplanar_with_ref(int refTi, int ti)
        {
            InputTriangle r = Triangles[refTi], t = Triangles[ti];
            Vector3d r0 = input_vertex(r, 0), r1 = input_vertex(r, 1), r2 = input_vertex(r, 2);
            return ExactPredicates.Orient3d(r0, r1, r2, input_vertex(t, 0)) == 0
                && ExactPredicates.Orient3d(r0, r1, r2, input_vertex(t, 1)) == 0
                && ExactPredicates.Orient3d(r0, r1, r2, input_vertex(t, 2)) == 0;
        }

        // Exact clip of line L = Pi_A ∩ Pi_B (direction d = N_A x N_B != 0) to closed 3D AABB box in grid coordinates.
        // Returns false iff L ∩ box is empty; otherwise sets idA, idB to exact point IDs of the closed segment L ∩ box.
        bool clip_line_to_box(in Plane pA, in Plane pB, in Direction d, in AxisAlignedBox3d box, out int idA, out int idB)
        {
            idA = -1;
            idB = -1;
            BigInteger dx = d.X, dy = d.Y, dz = d.Z;
            BigInteger adx = BigInteger.Abs(dx), ady = BigInteger.Abs(dy), adz = BigInteger.Abs(dz);
            BigInteger p0x, p0y, p0z, p0w;
            if (adz.CompareTo(adx) >= 0 && adz.CompareTo(ady) >= 0) {
                // dz != 0: z = 0, A1*x + B1*y = D1, A2*x + B2*y = D2
                p0x = pA.D * pB.B - pA.B * pB.D;
                p0y = pA.A * pB.D - pA.D * pB.A;
                p0z = BigInteger.Zero;
                p0w = dz;
            } else if (adx.CompareTo(ady) >= 0) {
                // dx != 0: x = 0, B1*y + C1*z = D1, B2*y + C2*z = D2
                p0x = BigInteger.Zero;
                p0y = pA.D * pB.C - pA.C * pB.D;
                p0z = pA.B * pB.D - pA.D * pB.B;
                p0w = dx;
            } else {
                // dy != 0: y = 0, C1*z + A1*x = D1, C2*z + A2*x = D2
                p0x = pA.C * pB.D - pA.D * pB.C;
                p0y = BigInteger.Zero;
                p0z = pA.D * pB.A - pA.A * pB.D;
                p0w = dy;
            }
            if (p0w.CompareTo(BigInteger.Zero) < 0) {
                p0x = -p0x; p0y = -p0y; p0z = -p0z; p0w = -p0w;
            }

            bool hasLo = false, hasHi = false;
            BigInteger loNum = BigInteger.Zero, loDen = BigInteger.One;
            BigInteger hiNum = BigInteger.Zero, hiDen = BigInteger.One;

            for (int k = 0; k < 3; ++k) {
                BigInteger minG = GridValue(box.Min[k], k) * p0w;
                BigInteger maxG = GridValue(box.Max[k], k) * p0w;
                BigInteger pk = k == 0 ? p0x : (k == 1 ? p0y : p0z);
                BigInteger dk = k == 0 ? dx : (k == 1 ? dy : dz);
                if (dk.IsZero) {
                    if (pk.CompareTo(minG) < 0 || pk.CompareTo(maxG) > 0)
                        return false;
                    continue;
                }
                BigInteger den = dk * p0w;
                BigInteger nLo = minG - pk;
                BigInteger nHi = maxG - pk;
                if (den.CompareTo(BigInteger.Zero) < 0) {
                    den = -den;
                    BigInteger tmp = nLo;
                    nLo = -nHi;
                    nHi = -tmp;
                }
                if (hasLo == false || (nLo * loDen).CompareTo(loNum * den) > 0) {
                    loNum = nLo; loDen = den; hasLo = true;
                }
                if (hasHi == false || (nHi * hiDen).CompareTo(hiNum * den) < 0) {
                    hiNum = nHi; hiDen = den; hasHi = true;
                }
            }

            if (hasLo == false || hasHi == false || (loNum * hiDen).CompareTo(hiNum * loDen) > 0)
                return false;

            ExactPoint3 sA = ExactPoint3.Create(
                p0x * loDen + dx * p0w * loNum,
                p0y * loDen + dy * p0w * loNum,
                p0z * loDen + dz * p0w * loNum,
                p0w * loDen);
            ExactPoint3 sB = ExactPoint3.Create(
                p0x * hiDen + dx * p0w * hiNum,
                p0y * hiDen + dy * p0w * hiNum,
                p0z * hiDen + dz * p0w * hiNum,
                p0w * hiDen);
            idA = AddPoint(sA);
            idB = AddPoint(sB);
            return true;
        }

        int cmp_line_event(in Direction d, in LineSweepEvent a, in LineSweepEvent b)
        {
            int c = compare_along(in d, a.PointId, b.PointId);
            if (c != 0) return c;
            if (a.Kind != b.Kind) return a.Kind < b.Kind ? -1 : 1;
            return a.Index.CompareTo(b.Index);
        }

        void merge_sort_line_events(LineSweepEvent[] evs, LineSweepEvent[] buf, int lo, int hi, in Direction d)
        {
            if (hi - lo <= 1)
                return;
            int mid = lo + ((hi - lo) >> 1);
            merge_sort_line_events(evs, buf, lo, mid, in d);
            merge_sort_line_events(evs, buf, mid, hi, in d);
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                if (cmp_line_event(in d, in evs[i], in evs[j]) <= 0)
                    buf[k++] = evs[i++];
                else
                    buf[k++] = evs[j++];
            }
            while (i < mid) buf[k++] = evs[i++];
            while (j < hi) buf[k++] = evs[j++];
            for (int p = lo; p < hi; ++p) evs[p] = buf[p];
        }

        static bool has_corner(InputTriangle t, int pointId)
        {
            Index3i c = t.Corners;
            return c.a == pointId || c.b == pointId || c.c == pointId;
        }

        // (#2492) where the triangle W can meet the plane of the triangle R (not coplanar with W): 0 nowhere (its corners all
        // strictly on one side), 1 only in the hull of its corners in the plane (the others strictly on one side), with box the box
        // of those corners and hull these corners (one of them repeated for the others); 2 elsewhere too (W crosses the plane: box and hull
        // are not set). Exact (Orient3d on the input points)
        [MethodImpl(JitHints.Optimize)]
        int plane_contact_box(InputTriangle W, InputTriangle R, out AxisAlignedBox3d box, out Triangle3d hull)
        {
            Vector3d r0 = input_vertex(R, 0), r1 = input_vertex(R, 1), r2 = input_vertex(R, 2);
            box = AxisAlignedBox3d.Empty;
            hull = default(Triangle3d);
            int side = 0;
            bool any = false;
            for (int k = 0; k < 3; ++k) {
                Vector3d w = input_vertex(W, k);
                int o = ExactPredicates.Orient3d(r0, r1, r2, w);
                if (o == 0) {
                    if (any == false) {
                        box = new AxisAlignedBox3d(w);
                        hull = new Triangle3d(w, w, w);
                        any = true;
                    } else {
                        box.Contain(w);
                        hull[k] = w;
                    }
                } else if (side == 0)
                    side = o;
                else if (o != side)
                    return 2;
            }
            return any ? 1 : 0;
        }

        // (#4050) after this many boxes found per triangle of the proxy, the queries for its other leaves are put off
        internal const int PutOffFrom = 32;
        // tests: another number for this thread (0: PutOffFrom; -1: every query is put off; int.MaxValue: practically none)
        [ThreadStatic] internal static int PutOffFromOnThisThread;
        // diagnostic for tests: the leaves put off in the last Compute()
        internal int ProxyLeavesPutOff;

        // (#4050) any_in_proxy_needed for the leaves of the same mesh that were put off, the other way round: every triangle T of the proxy asks a
        // tree of the leaves. A leaf's box overlaps the boxes of all the thin triangles of a fan that run past it, so with n leaves along the fan's
        // rim the queries by the leaves find n^2 / 2 boxes; a thin triangle that asks with its own axes finds the leaves near it only.
        // The answer is the same: needed[W] is set where some T of the proxy has touch_only(T, W) false. touch_only is exact, so such a T
        // meets W, in a point of the part of W that plane_contact_box gives (all of W where it crosses the plane); the tree holds the boxes of these parts, in
        // one frame for them and the triangles T, and a query leaves out only what is proved to have no point in common with T
        [MethodImpl(JitHints.Optimize)]
        void needed_leaves_put_off(ProxyComponent pc, bool[] needed)
        {
            List<int> tris = pc.Triangles;
            int nt = tris.Count, count = nt + pc.PutOff.Count;
            var parts = new Triangle3d[count];
            var boxes = new List<AxisAlignedBox3d>(count);
            for (int i = 0; i < count; ++i) {
                InputTriangle T = Triangles[i < nt ? tris[i] : pc.PutOff[i - nt]];
                AxisAlignedBox3d box;
                if (i < nt || plane_contact_box(T, Triangles[tris[0]], out box, out parts[i]) != 1)
                    parts[i] = new Triangle3d(T.V0, T.V1, T.V2);
                box = new AxisAlignedBox3d(parts[i].V0);
                box.Contain(parts[i].V1); box.Contain(parts[i].V2);
                boxes.Add(box);
            }
            Matrix3d frame;
            boxes = ExactMeshAlignedBoxes.TryBuild(boxes, (int i, out Vector3d v0, out Vector3d v1, out Vector3d v2) => {
                v0 = parts[i].V0; v1 = parts[i].V1; v2 = parts[i].V2;
            }, out frame) ?? boxes;
            var leaves = new List<AxisAlignedBox3d>(count - nt);
            for (int i = nt; i < count; ++i)
                leaves.Add(boxes[i]);
            var tree = new TriangleBoxTree(leaves);
            var axes = new double[TriangleSeparatingAxes.Stride];
            var hits = new List<int>();
            for (int i = 0; i < nt; ++i) {
                if (Cancellation.IsCancellationRequested)
                    return;
                AxisAlignedBox3d box = boxes[i];
                hits.Clear();
                if (ExactMeshAlignedBoxes.ThinAxes(ref frame, ref box, parts[i].V0, parts[i].V1, parts[i].V2, axes))
                    tree.QueryAgainstAxes(box, axes, 0, hits);
                else
                    tree.Query(box, hits);
                ProxyNeededHits += hits.Count;
                foreach (int k in hits) {
                    int wi = pc.PutOff[k];
                    if (needed[wi] == false && touch_only(Triangles[tris[i]], Triangles[wi]) == false)
                        needed[wi] = true;
                }
            }
        }

        bool any_in_proxy_needed(int ma, int proxyId, int wi, in AxisAlignedBox3d boxW, bool sameMesh,
            TriangleBoxTree treeA, int[] proxyOfTri, List<int> hits)
        {
            InputTriangle W = Triangles[wi];
            List<int> trisA = MeshTriangles[ma];
            hits.Clear();
            treeA.Query(boxW, hits);
            ProxyNeededHits += hits.Count;
            for (int i = 0; i < hits.Count; ++i) {
                int ti = trisA[hits[i]];
                if (proxyOfTri[ti] != proxyId)
                    continue;
                InputTriangle T = Triangles[ti];
                if (sameMesh ? (touch_only(T, W) == false) : (separated(T, W) == false))
                    return true;
            }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        List<int> scan_edge_chunk(DMesh3 mesh, int[] vp, int triBase, int[] tidToTri, int start, int end, bool[] selected)
        {
            List<int> hits = null;
            int va = 0, vb = 0, et0 = 0, et1 = 0;
            for (int eid = start; eid < end; ++eid) {
                if (mesh.IsEdge(eid) == false)
                    continue;
                mesh.GetEdge(eid, ref va, ref vb, ref et0, ref et1);
                if (et1 == DMesh3.InvalidID)
                    continue;
                int t0, t1;
                if (tidToTri != null) {
                    t0 = tidToTri[et0];
                    t1 = tidToTri[et1];
                    if (t0 < 0 || t1 < 0)
                        continue;
                } else {
                    t0 = triBase + et0;
                    t1 = triBase + et1;
                    if (triDegenerate[t0] || triDegenerate[t1] || Culled[t0] || Culled[t1])
                        continue;
                }
                // (the path choice: an edge between two triangles of the selected planes only; an edge with a triangle of another plane
                // is not flat)
                if (selected != null && (selected[t0] == false || selected[t1] == false))
                    continue;
                Index3i c0 = triCorners[t0];
                Index3i c1 = triCorners[t1];
                int pa = vp[va], pb = vp[vb];
                int pc = c0.a ^ c0.b ^ c0.c ^ pa ^ pb;
                int pd = c1.a ^ c1.b ^ c1.c ^ pa ^ pb;
                if (ExactPredicates.Orient3d(inputCoords[pa], inputCoords[pb], inputCoords[pc], inputCoords[pd]) != 0)
                    continue;
                if (hits == null)
                    hits = new List<int>();
                hits.Add(eid);
            }
            return hits;
        }

        void scan_mesh_flat_edges_manifold(int mi, int triBase, int[] tidToTri, ref int[] compParent, bool[] selected)
        {
            DMesh3 mesh = Meshes[mi];
            int[] vp = VertexPoints[mi];
            int nT = Triangles.Count;
            int maxEid = mesh.MaxEdgeID;
            const int ChunkSize = 4096;
            int nChunks = (maxEid + ChunkSize - 1) / ChunkSize;
            List<int>[] chunkHits = null;
            List<int> singleHits = null;
            if (nChunks <= 1) {
                if (maxEid > 0)
                    singleHits = scan_edge_chunk(mesh, vp, triBase, tidToTri, 0, maxEid, selected);
            } else {
                chunkHits = new List<int>[nChunks];
                gParallel.ForRange(nChunks, (c) => {
                    int start = c * ChunkSize;
                    int end = start + ChunkSize;
                    if (end > maxEid) end = maxEid;
                    chunkHits[c] = scan_edge_chunk(mesh, vp, triBase, tidToTri, start, end, selected);
                });
            }
            int sva = 0, svb = 0, set0 = 0, set1 = 0;
            int hitLists = nChunks <= 1 ? 1 : nChunks;
            for (int c = 0; c < hitLists; ++c) {
                List<int> hits = nChunks <= 1 ? singleHits : chunkHits[c];
                if (hits == null)
                    continue;
                for (int i = 0; i < hits.Count; ++i) {
                    mesh.GetEdge(hits[i], ref sva, ref svb, ref set0, ref set1);
                    int t0 = tidToTri != null ? tidToTri[set0] : triBase + set0;
                    int t1 = tidToTri != null ? tidToTri[set1] : triBase + set1;
                    int pa = vp[sva], pb = vp[svb];
                    Index3i c1 = triCorners[t1];
                    bool forward = (c1.a == pa && c1.b == pb) || (c1.b == pa && c1.c == pb) || (c1.c == pa && c1.a == pb);
                    int ea = forward ? pa : pb;
                    int eb = forward ? pb : pa;
                    Index3i c0 = triCorners[t0];
                    int oj = c0[0] == eb ? 0 : c0[1] == eb ? 1 : 2;
                    int d = c0[(oj + 2) % 3];
                    if (flat_edge_coplanar(t0, t1, ea, eb, d)) {
                        if (compParent == null) {
                            compParent = new int[nT];
                            for (int j = 0; j < nT; ++j) compParent[j] = j;
                        }
                        join(compParent, t0, t1);
                    }
                }
            }
        }
    }
}
