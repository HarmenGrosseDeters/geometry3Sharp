using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // the state of the active coplanar planes, its queries and the proxy self pairs
    internal partial class ExactMeshArrangement
    {
        sealed class ActivePlaneState
        {
            public int LowestTri;
            public CoplanarPlaneRef Ref;
            public PlaneMeshEntry[] Entries;
            public List<int> Cuts;
        }

        sealed class LinearCoplanarState
        {
            public int[] CompParent;
            public bool[] TriCertified;
            public int[] LocalIdx;
            public List<AxisAlignedBox3d>[] Boxes;
            public ActivePlaneState[] ActivePlanes;
        }

        sealed class ActivePlaneLookup
        {
            public int[] CertifiedMeshes;
            public CoplanarTrapMap[] CertifiedMaps;
            public CoplanarEmbeddingResult[] CertifiedEmbs;
            public AxisAlignedBox3d[] CertifiedGridBoxes;
            public int[] CertifiedGridIndices;
            public TriangleBoxTree CertifiedGridTree;
            public int[] CertifiedFallback;
            public int[] NonEmbTris;
            public TriangleBoxTree NonEmbGridTree;
            public int[] NonEmbFallback;
        }

        sealed class ActiveCoplanarData
        {
            public int[] TriActivePlane; // -1 if not on an active Stage 5 plane; else index into Planes
            public ActivePlaneLookup[] Planes;
        }

        ActiveCoplanarData activeCoplanar;

        /// <summary>True if the last Compute() activated Stage 5 Passes 2A-2C on at least one coplanar plane.</summary>
        internal bool HasActiveCoplanarPlanes { get { return activeCoplanar != null; } }

        /// <summary>Number of active Stage 5 coplanar planes in the last Compute() (diagnostic for tests).</summary>
        internal int ActiveCoplanarPlaneCount { get { return activeCoplanar == null ? 0 : activeCoplanar.Planes.Length; } }

        internal bool IsOnActiveCoplanarPlane(int ti)
        {
            ActiveCoplanarData d = activeCoplanar;
            return d != null && d.TriActivePlane[ti] >= 0;
        }

        void locate_certified_partner(ActivePlaneLookup pl, int ci, int srcMesh, ref CentroidQuery centroid, List<int> partners)
        {
            if (pl.CertifiedMeshes[ci] == srcMesh)
                return;
            TrapLocation loc = pl.CertifiedMaps[ci].Locate(this, ref centroid);
            switch (loc.Kind) {
                case TrapLocationKind.Interior:
                    partners.Add(loc.Triangle);
                    break;
                case TrapLocationKind.Edge:
                    if (loc.TriA >= 0) partners.Add(loc.TriA);
                    if (loc.TriB >= 0) partners.Add(loc.TriB);
                    break;
                case TrapLocationKind.Vertex: {
                    IReadOnlyList<VertexWedge> fan = pl.CertifiedEmbs[ci].VertexFan(loc.VertexId);
                    for (int k = 0; k < fan.Count; ++k)
                        partners.Add(fan[k].TriIndex);
                    break;
                }
            }
        }

        // Thread-safe (read-only on TrapMap + [ThreadStatic] TriangleBoxTree.Query): appends candidate coplanar
        // partner triangle indices from other meshes on sourceTi's active Stage 5 plane (caller deduplicates & confirms).
        internal void QueryActiveCoplanarPartners(
            int sourceTi,
            ref CentroidQuery centroid,
            double gx0, double gy0, double gz0,
            double gx1, double gy1, double gz1,
            List<int> partners)
        {
            ActiveCoplanarData d = activeCoplanar;
            int ap = d.TriActivePlane[sourceTi];
            ActivePlaneLookup pl = d.Planes[ap];
            int srcMesh = triMesh[sourceTi];

            bool validBox = double.IsNaN(gx0) == false && double.IsInfinity(gx0) == false
                && double.IsNaN(gy0) == false && double.IsInfinity(gy0) == false
                && double.IsNaN(gz0) == false && double.IsInfinity(gz0) == false
                && double.IsNaN(gx1) == false && double.IsInfinity(gx1) == false
                && double.IsNaN(gy1) == false && double.IsInfinity(gy1) == false
                && double.IsNaN(gz1) == false && double.IsInfinity(gz1) == false;
            AxisAlignedBox3d qbox = validBox
                ? new AxisAlignedBox3d(new Vector3d(gx0, gy0, gz0), new Vector3d(gx1, gy1, gz1))
                : AxisAlignedBox3d.Empty;
            List<int> hits = null;

            int[] cMeshes = pl.CertifiedMeshes;
            if (cMeshes.Length > 0) {
                if (validBox) {
                    if (pl.CertifiedGridTree != null) {
                        hits = new List<int>();
                        pl.CertifiedGridTree.Query(qbox, hits);
                        int[] cIdx = pl.CertifiedGridIndices;
                        for (int i = 0; i < hits.Count; ++i)
                            locate_certified_partner(pl, cIdx[hits[i]], srcMesh, ref centroid, partners);
                    } else if (pl.CertifiedGridIndices != null) {
                        int[] cIdx = pl.CertifiedGridIndices;
                        AxisAlignedBox3d[] cBoxes = pl.CertifiedGridBoxes;
                        for (int i = 0; i < cIdx.Length; ++i) {
                            if (boxes_overlap_3d(in cBoxes[i], in qbox))
                                locate_certified_partner(pl, cIdx[i], srcMesh, ref centroid, partners);
                        }
                    }
                    if (pl.CertifiedFallback != null) {
                        int[] cFb = pl.CertifiedFallback;
                        for (int i = 0; i < cFb.Length; ++i)
                            locate_certified_partner(pl, cFb[i], srcMesh, ref centroid, partners);
                    }
                } else {
                    for (int i = 0; i < cMeshes.Length; ++i)
                        locate_certified_partner(pl, i, srcMesh, ref centroid, partners);
                }
            }

            if (pl.NonEmbGridTree != null) {
                if (validBox) {
                    if (hits == null) hits = new List<int>();
                    else hits.Clear();
                    pl.NonEmbGridTree.Query(qbox, hits);
                    int[] ntris = pl.NonEmbTris;
                    for (int i = 0; i < hits.Count; ++i) {
                        int ui = ntris[hits[i]];
                        if (triMesh[ui] != srcMesh)
                            partners.Add(ui);
                    }
                } else {
                    int[] ntris = pl.NonEmbTris;
                    for (int i = 0; i < ntris.Length; ++i)
                        if (triMesh[ntris[i]] != srcMesh)
                            partners.Add(ntris[i]);
                }
            }
            if (pl.NonEmbFallback != null) {
                int[] fb = pl.NonEmbFallback;
                for (int i = 0; i < fb.Length; ++i)
                    if (triMesh[fb[i]] != srcMesh)
                        partners.Add(fb[i]);
            }
        }

        /// <summary> for tests: false runs the same-mesh proxy self-join of find_intersections_linear serially, as before #2313 </summary>
        internal bool ParallelProxySelfJoin = true;
        /// <summary> for tests: true queries the proxy of a leaf of the same mesh by the leaf's whole box, as before #2492 </summary>
        [ThreadStatic] internal static bool NoProxyContactBoxOnThisThread;
        /// <summary> diagnostic for tests: the triangles of a proxy that the queries for the needed leaves found (any_in_proxy_needed), in the last Compute() </summary>
        internal long ProxyNeededHits;

        // the same-mesh self-join over a proxy tree (find_intersections_linear), its work items in parallel: per item, in the order of
        // its box pairs, the pairs (idA, idB) (leaf ids: triangle indices; proxies: ~proxy id; the smaller tree index first) that the
        // serial loop must see: a pair of leaves only if handle_pair's filter keeps it (it reads only triDegenerate, Culled, triPlane,
        // triCertified, which the loop does not write, and the exact touch_only), a pair with a proxy always. Integers only
        [MethodImpl(JitHints.Optimize)]
        List<long>[] proxy_self_pairs_parallel(TriangleBoxTree tree, int[] leafIds, List<int> meshTris, int[] triPlane, bool[] triCertified)
        {
            List<Index2i> tasks = tree.SelfPairTasks(SelfJoinTasks);
            var found = new List<long>[tasks.Count];
            gParallel.ForRange(tasks.Count, () => new List<Index2i>(), (t, boxPairs) => {
                boxPairs.Clear();
                tree.SelfPairs(tasks[t], boxPairs);
                List<long> list = null;
                foreach (Index2i bp in boxPairs) {
                    int la = bp.a < bp.b ? bp.a : bp.b, lb = bp.a < bp.b ? bp.b : bp.a;
                    int idA = leafIds == null ? meshTris[la] : leafIds[la], idB = leafIds == null ? meshTris[lb] : leafIds[lb];
                    if (idA >= 0 && idB >= 0) {
                        if (triDegenerate[idA] || Culled[idA] || triDegenerate[idB] || Culled[idB])
                            continue;
                        int pa = triPlane[idA], pb = triPlane[idB];
                        if (pa >= 0 && pa == pb && triCertified[idA])
                            continue;
                        if (touch_only(Triangles[idA], Triangles[idB]))
                            continue;
                    }
                    (list ?? (list = new List<long>())).Add(((long)idA << 32) | (uint)idB);
                }
                found[t] = list;
            });
            return found;
        }
    }
}
