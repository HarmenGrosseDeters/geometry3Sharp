#nullable enable
using System;
using System.Collections.Generic;

namespace g3
{
    public sealed partial class MeshSlicer
    {
        // Area-weighted surface-sample borders classifying closed parts (64 low-discrepancy samples):
        //   outsideFraction >= ClearTurnedPartOutsideFraction (0.9375, >= 60/64): nearly all surface outside -> clearly turned
        //   outsideFraction <= ClearCavityOutsideFraction    (0.0625, <=  4/64): nearly all surface inside  -> clearly a cavity
        //   in between (0.0625, 0.9375): unclear (partly in, partly out) -> leave unchanged and return CompletedWithWarnings.
        // The same three symmetric borders classify positive closed parts overlapping a flipped inside-out host.
        internal const double ClearTurnedPartOutsideFraction = 0.9375;
        internal const double ClearCavityOutsideFraction = 0.0625;
        private const int OrientationSampleCount = 64;
        private const double SurfaceHitDistTol = 1e-12;
        private const double SurfaceHitDistSqTol = 1e-26;

        private readonly struct PosKey3 : IEquatable<PosKey3>
        {
            public readonly long X, Y, Z;

            public PosKey3(Vector3d p)
            {
                // Bit-equal 3D position with -0.0 normalized to +0.0 (zero tolerance).
                X = BitConverter.DoubleToInt64Bits(p.x == 0.0 ? 0.0 : p.x);
                Y = BitConverter.DoubleToInt64Bits(p.y == 0.0 ? 0.0 : p.y);
                Z = BitConverter.DoubleToInt64Bits(p.z == 0.0 ? 0.0 : p.z);
            }

            public bool Equals(PosKey3 other) => X == other.X && Y == other.Y && Z == other.Z;
            public override bool Equals(object? obj) => obj is PosKey3 other && Equals(other);

            public override int GetHashCode()
            {
                unchecked {
                    ulong h = Mix64((ulong)X);
                    h = Mix64(h ^ (ulong)Y);
                    h = Mix64(h ^ (ulong)Z);
                    return (int)(h ^ (h >> 32));
                }
            }

            private static ulong Mix64(ulong x)
            {
                x ^= x >> 30;
                x *= 0xbf58476d1ce4e5b9UL;
                x ^= x >> 27;
                x *= 0x94d049bb133111ebUL;
                return x ^ (x >> 31);
            }
        }

        private struct SeamEdgeInfo
        {
            public int Eid;
            public int Tid;
            public int Dir; // +1 if posA < posB in triangle winding, -1 otherwise
            public int MeshComp;
        }

        private sealed class SeamAndOrientationResult
        {
            public int[]? EdgeRemap;          // [maxEid] -> canonical edge ID (null if no seams paired)
            public bool[]? TriFlipped;        // [maxTid] -> true if triangle orientation was reversed for slicing
            public int TurnedPartCount;
            public int UnclearOrientationCount;
        }

        private static long MakeUndirectedKey(int a, int b)
        {
            return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        }

        private bool ScanClosedTopologyStep0(
            DMesh3 mesh,
            volatileBool? abortFlag,
            out int[] ufParent,
            out int compCount,
            out bool hasBoundaryEdge)
        {
            int maxTid = mesh.MaxTriangleID;
            int maxEid = mesh.MaxEdgeID;
            int triCount = mesh.TriangleCount;

            // Single pass over edges to detect any boundary edge while building connected components
            // via 1-based zero-initialized flat-array Union-Find (0 means root; stored value is parent + 1 with parent < child).
            int[] uf = new int[maxTid];
            ufParent = uf;
            bool compactE = mesh.EdgeCount == maxEid;
            hasBoundaryEdge = false;
            compCount = triCount;
            int cancelTicks = 0;

            for (int eid = 0; eid < maxEid; ++eid) {
                if (!compactE && !mesh.IsEdge(eid))
                    continue;
                if ((++cancelTicks & 4095) == 0 && ((abortFlag != null && abortFlag.Value) || IsCancelled(null)))
                    return false;
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) {
                    hasBoundaryEdge = true;
                    break;
                }
                if (et.a != DMesh3.InvalidID) {
                    int ra = et.a;
                    int p = uf[ra];
                    while (p != 0) {
                        int r = p - 1;
                        int gp = uf[r];
                        if (gp == 0) { ra = r; break; }
                        uf[ra] = gp;
                        ra = gp - 1;
                        p = uf[ra];
                    }
                    int rb = et.b;
                    p = uf[rb];
                    while (p != 0) {
                        int r = p - 1;
                        int gp = uf[r];
                        if (gp == 0) { rb = r; break; }
                        uf[rb] = gp;
                        rb = gp - 1;
                        p = uf[rb];
                    }
                    if (ra != rb) {
                        if (ra > rb) {
                            int tmp = ra;
                            ra = rb;
                            rb = tmp;
                        }
                        uf[rb] = ra + 1;
                        compCount--;
                    }
                }
            }

            return !((abortFlag != null && abortFlag.Value) || IsCancelled(null));
        }

        private bool AnalyzeOpenOrSeamMesh(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            SeamAndOrientationResult result)
        {
            int maxTid = mesh.MaxTriangleID;
            int maxEid = mesh.MaxEdgeID;
            int triCount = mesh.TriangleCount;
            int cancelTicks = 0;

            // Step 1 (Stage 1): Mesh-connected components (via interior non-boundary edges) so that
            // if > 2 boundary edges meet at one bit-equal 3D position edge, we pair them only when
            // each mesh-connected component clearly provides one opposite pair there.
            int[] meshCompOfTri = new int[maxTid];
            for (int i = 0; i < maxTid; ++i)
                meshCompOfTri[i] = -1;
            int[] queue = new int[triCount];
            int meshCompCount = 0;

            foreach (int root in mesh.TriangleIndices()) {
                if (meshCompOfTri[root] >= 0)
                    continue;
                int cid = meshCompCount++;
                int qh = 0, qt = 0;
                meshCompOfTri[root] = cid;
                queue[qt++] = root;
                while (qh < qt) {
                    if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
                        return false;
                    int t = queue[qh++];
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k) {
                        int nt = nbrs[k];
                        if (nt != DMesh3.InvalidID && meshCompOfTri[nt] < 0) {
                            meshCompOfTri[nt] = cid;
                            queue[qt++] = nt;
                        }
                    }
                }
            }

            // Map boundary vertices to exact bit-equal 3D position IDs (-0.0 == +0.0, zero tolerance).
            var posToId = new Dictionary<PosKey3, int>();
            var vidToPos = new Dictionary<int, int>();
            var posEdgeGroups = new Dictionary<long, List<SeamEdgeInfo>>(EdgeKeyComparer.Instance);

            foreach (int eid in mesh.EdgeIndices()) {
                if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
                    return false;
                if (!mesh.IsBoundaryEdge(eid))
                    continue;
                Index2i et = mesh.GetEdgeT(eid);
                int tid = et.a;
                if (tid == DMesh3.InvalidID)
                    continue;

                Index3i tv = mesh.GetTriangle(tid);
                Index3i te = mesh.GetTriEdges(tid);
                int va, vb;
                if (te.a == eid) { va = tv.a; vb = tv.b; }
                else if (te.b == eid) { va = tv.b; vb = tv.c; }
                else { va = tv.c; vb = tv.a; }

                int pa = GetOrAddPosId(mesh, va, posToId, vidToPos);
                int pb = GetOrAddPosId(mesh, vb, posToId, vidToPos);
                if (pa == pb)
                    continue; // Zero-length boundary edge: cannot pair cleanly.

                long ek = MakeUndirectedKey(pa, pb);
                int dir = pa < pb ? 1 : -1;
                if (!posEdgeGroups.TryGetValue(ek, out List<SeamEdgeInfo>? list)) {
                    list = new List<SeamEdgeInfo>(2);
                    posEdgeGroups[ek] = list;
                }
                list.Add(new SeamEdgeInfo {
                    Eid = eid,
                    Tid = tid,
                    Dir = dir,
                    MeshComp = meshCompOfTri[tid]
                });
            }

            int[]? edgeRemap = null;
            Dictionary<int, int>? seamMateOfEdge = null; // boundary eid -> paired mate tid

            void PairSeamEdges(SeamEdgeInfo first, SeamEdgeInfo second)
            {
                if (edgeRemap == null) {
                    edgeRemap = new int[maxEid];
                    for (int i = 0; i < maxEid; ++i)
                        edgeRemap[i] = i;
                    seamMateOfEdge = new Dictionary<int, int>();
                }
                int canonEid = first.Eid < second.Eid ? first.Eid : second.Eid;
                edgeRemap[first.Eid] = canonEid;
                edgeRemap[second.Eid] = canonEid;
                seamMateOfEdge![first.Eid] = second.Tid;
                seamMateOfEdge[second.Eid] = first.Tid;
            }

            foreach (var kv in posEdgeGroups) {
                if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
                    return false;
                List<SeamEdgeInfo> grp = kv.Value;
                int cnt = grp.Count;
                if (cnt < 2)
                    continue;
                if (cnt == 2) {
                    // Clear 1:1 opposite pair at exact bit-equal endpoints.
                    if (grp[0].Dir == -grp[1].Dir)
                        PairSeamEdges(grp[0], grp[1]);
                    continue;
                }

                // More than two boundary edges meet at the same bit-equal 3D position edge.
                // Pair them only when the pairing is unambiguous: every mesh-connected component
                // present here contributes exactly one +1 and one -1 boundary edge.
                if ((cnt & 1) != 0)
                    continue;
                var byComp = new Dictionary<int, (int posIdx, int negIdx, int count)>(cnt);
                bool clear = true;
                for (int i = 0; i < cnt; ++i) {
                    SeamEdgeInfo info = grp[i];
                    if (!byComp.TryGetValue(info.MeshComp, out var entry))
                        entry = (-1, -1, 0);
                    entry.count++;
                    if (info.Dir > 0) {
                        if (entry.posIdx >= 0) { clear = false; break; }
                        entry.posIdx = i;
                    } else {
                        if (entry.negIdx >= 0) { clear = false; break; }
                        entry.negIdx = i;
                    }
                    byComp[info.MeshComp] = entry;
                }
                if (!clear)
                    continue;
                foreach (var ce in byComp.Values) {
                    if (ce.count != 2 || ce.posIdx < 0 || ce.negIdx < 0) {
                        clear = false;
                        break;
                    }
                }
                if (!clear)
                    continue;
                foreach (var ce in byComp.Values)
                    PairSeamEdges(grp[ce.posIdx], grp[ce.negIdx]);
            }

            result.EdgeRemap = edgeRemap;

            // Step 2 (Stage 2): Partition triangles into components across interior edges AND paired seam edges,
            // classify closed vs open components, and orient clearly turned closed components.
            return AnalyzeComponentsAndOrient(mesh, vidToLocal, scaledPts, maxTid, triCount, seamMateOfEdge, result);
        }

        private static int GetOrAddPosId(
            DMesh3 mesh,
            int vid,
            Dictionary<PosKey3, int> posToId,
            Dictionary<int, int> vidToPos)
        {
            if (vidToPos.TryGetValue(vid, out int pid))
                return pid;
            var key = new PosKey3(mesh.GetVertex(vid));
            if (!posToId.TryGetValue(key, out pid)) {
                pid = posToId.Count;
                posToId[key] = pid;
            }
            vidToPos[vid] = pid;
            return pid;
        }

        private bool AnalyzeClosedMeshOrientation(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            int[] ufParent,
            int compCount,
            int maxTid,
            int triCount,
            volatileBool? abortFlag,
            SeamAndOrientationResult result)
        {
            if (triCount == 0)
                return true;

            bool compactT = triCount == maxTid;
            int cancelTicks = 0;
            if (compCount == 1) {
                int firstTid = 0;
                if (!compactT) {
                    while (firstTid < maxTid && !mesh.IsTriangle(firstTid))
                        firstTid++;
                }
                Vector3d o = scaledPts[vidToLocal[mesh.GetTriangle(firstTid).a]];
                double sum = 0.0, perm = 0.0, under = 0.0, absSum = 0.0;

                int volChunks = (Parallel && triCount >= 16384)
                    ? Math.Max(1, Math.Min(Environment.ProcessorCount * 2, maxTid / 4096))
                    : 1;
                if (volChunks <= 1) {
                    for (int t = firstTid; t < maxTid; ++t) {
                        if (!compactT && !mesh.IsTriangle(t))
                            continue;
                        if ((++cancelTicks & 4095) == 0 && ((abortFlag != null && abortFlag.Value) || IsCancelled(null)))
                            return false;
                        Index3i tv = mesh.GetTriangle(t);
                        AccumulateScaledVolTerm(scaledPts[vidToLocal[tv.a]], scaledPts[vidToLocal[tv.b]],
                            scaledPts[vidToLocal[tv.c]], o, ref sum, ref perm, ref under, ref absSum);
                    }
                } else {
                    var cSum = new double[volChunks];
                    var cPerm = new double[volChunks];
                    var cUnder = new double[volChunks];
                    var cAbs = new double[volChunks];
                    object volCancelLock = new object();
                    var volCancelled = new volatileBool();
                    gParallel.ForRange(volChunks, () => 0, (ci, _) => {
                        int t0 = firstTid + (int)((long)ci * (maxTid - firstTid) / volChunks);
                        int t1 = firstTid + (int)((long)(ci + 1) * (maxTid - firstTid) / volChunks);
                        double ls = 0.0, lp = 0.0, lu = 0.0, la = 0.0;
                        int localTicks = 0;
                        for (int t = t0; t < t1; ++t) {
                            if (!compactT && !mesh.IsTriangle(t))
                                continue;
                            if ((++localTicks & 4095) == 0 && ((abortFlag != null && abortFlag.Value) || volCancelled.Value || IsCancelled(volCancelLock))) {
                                volCancelled.Value = true;
                                return;
                            }
                            Index3i tv = mesh.GetTriangle(t);
                            AccumulateScaledVolTerm(scaledPts[vidToLocal[tv.a]], scaledPts[vidToLocal[tv.b]],
                                scaledPts[vidToLocal[tv.c]], o, ref ls, ref lp, ref lu, ref la);
                        }
                        cSum[ci] = ls;
                        cPerm[ci] = lp;
                        cUnder[ci] = lu;
                        cAbs[ci] = la;
                    });
                    if ((abortFlag != null && abortFlag.Value) || volCancelled.Value || IsCancelled(null))
                        return false;
                    for (int ci = 0; ci < volChunks; ++ci) {
                        sum += cSum[ci];
                        perm += cPerm[ci];
                        under += cUnder[ci];
                        absSum += cAbs[ci];
                    }
                }

                double g = ExactPredicates.VolumeBoundG(triCount);
                double bound = ExactPredicates.VolumeBound(perm, under, absSum, g);
                int volSign = 0;
                if (ExactPredicates.VolumeBoundUsable(sum, bound, g))
                    volSign = ExactPredicates.SignOfBoundedSum(sum, bound);

                if (volSign > 0)
                    return true;

                var tids = new int[triCount];
                int wi = 0;
                for (int t = firstTid; t < maxTid; ++t) {
                    if (compactT || mesh.IsTriangle(t))
                        tids[wi++] = t;
                }
                if (volSign == 0)
                    volSign = EvaluateVolumeSign(mesh, vidToLocal, scaledPts, tids, triCount, sum, perm, under, absSum);

                if (volSign > 0)
                    return true;
                if (volSign < 0) {
                    var flipped = new bool[maxTid];
                    for (int i = 0; i < triCount; ++i)
                        flipped[tids[i]] = true;
                    result.TriFlipped = flipped;
                    result.TurnedPartCount = 1;
                }
                return true;
            }

            // Multiple closed components: reuse ufParent in place (no BFS, no Math.Sqrt, no extra maxTid LOH arrays).
            // Unresolved nodes hold 0 (root) or parent+1 > 0; resolved nodes hold -(cid + 1) < 0.
            var sums = new double[compCount];
            var perms = new double[compCount];
            var unders = new double[compCount];
            var absSums = new double[compCount];
            var counts = new int[compCount];
            var minTids = new int[compCount];
            var origins = new Vector3d[compCount];
            var boxes = new AxisAlignedBox3d[compCount];
            int nextCid = 0;

            for (int t = 0; t < maxTid; ++t) {
                if (!compactT && !mesh.IsTriangle(t))
                    continue;
                if ((++cancelTicks & 4095) == 0 && ((abortFlag != null && abortFlag.Value) || IsCancelled(null)))
                    return false;
                int p = ufParent[t];
                int cid;
                bool isNew = false;
                if (p < 0) {
                    cid = -p - 1;
                } else {
                    int r = t;
                    while (p > 0) {
                        r = p - 1;
                        p = ufParent[r];
                    }
                    if (p < 0) {
                        cid = -p - 1;
                    } else {
                        cid = nextCid++;
                        ufParent[r] = -(cid + 1);
                        isNew = true;
                    }
                    int enc = -(cid + 1);
                    int cur = t;
                    while (cur != r) {
                        int nxt = ufParent[cur] - 1;
                        ufParent[cur] = enc;
                        cur = nxt;
                    }
                }
                Index3i tv = mesh.GetTriangle(t);
                Vector3d pa = scaledPts[vidToLocal[tv.a]];
                Vector3d pb = scaledPts[vidToLocal[tv.b]];
                Vector3d pc = scaledPts[vidToLocal[tv.c]];
                if (isNew) {
                    origins[cid] = pa;
                    minTids[cid] = t;
                    boxes[cid] = new AxisAlignedBox3d(pa, pa);
                }
                counts[cid]++;
                boxes[cid].Contain(pa);
                boxes[cid].Contain(pb);
                boxes[cid].Contain(pc);
                AccumulateScaledVolTerm(pa, pb, pc, origins[cid],
                    ref sums[cid], ref perms[cid], ref unders[cid], ref absSums[cid]);
            }

            if ((abortFlag != null && abortFlag.Value) || IsCancelled(null))
                return false;

            var volSigns = new int[nextCid];
            bool allProvablyPositive = true;
            for (int c = 0; c < nextCid; ++c) {
                double g = ExactPredicates.VolumeBoundG(counts[c]);
                double bound = ExactPredicates.VolumeBound(perms[c], unders[c], absSums[c], g);
                int s = 0;
                if (ExactPredicates.VolumeBoundUsable(sums[c], bound, g))
                    s = ExactPredicates.SignOfBoundedSum(sums[c], bound);
                volSigns[c] = s;
                if (s <= 0)
                    allProvablyPositive = false;
            }
            if (allProvablyPositive)
                return true;

            // Materialize per-component Tid arrays directly from encoded ufParent in one linear pass (no BFS, strictly sorted).
            var compTids = new int[nextCid][];
            var writePos = new int[nextCid];
            for (int c = 0; c < nextCid; ++c)
                compTids[c] = new int[counts[c]];
            for (int t = 0; t < maxTid; ++t) {
                if (!compactT && !mesh.IsTriangle(t))
                    continue;
                int cid = -ufParent[t] - 1;
                compTids[cid][writePos[cid]++] = t;
            }

            var comps = new List<CompData>(nextCid);
            bool anyClosedNeg = false;
            for (int c = 0; c < nextCid; ++c) {
                int s = volSigns[c];
                if (s == 0)
                    s = EvaluateVolumeSign(mesh, vidToLocal, scaledPts, compTids[c], counts[c], sums[c], perms[c], unders[c], absSums[c]);
                if (s < 0)
                    anyClosedNeg = true;
                comps.Add(new CompData {
                    Tids = compTids[c],
                    TidsSorted = true,
                    IsClosed = true,
                    RawSign = s,
                    EffSign = s,
                    AbsScaledVol = Math.Abs(sums[c]) / 6.0,
                    ScaledBox = boxes[c],
                    MinTid = minTids[c]
                });
            }

            if (!anyClosedNeg)
                return true;

            return OrientComponents(mesh, vidToLocal, scaledPts, comps, nextCid, openCount: 0, maxTid, result);
        }

        private sealed class CompData
        {
            public int[] Tids = Array.Empty<int>();
            public bool TidsSorted;
            public bool IsClosed;
            public int RawSign;      // exact +1, 0, or -1 (0 for open or zero-volume)
            public int EffSign;      // effective orientation after Stage 2 (+1 or -1)
            public bool Flipped;
            public double AbsScaledVol;
            public AxisAlignedBox3d ScaledBox;
            public int MinTid;
        }

        private bool AnalyzeComponentsAndOrient(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            int maxTid,
            int triCount,
            Dictionary<int, int>? seamMateOfEdge,
            SeamAndOrientationResult result)
        {
            var visited = new bool[maxTid];
            var queue = new int[triCount];
            var comps = new List<CompData>();
            int cancelTicks = 0;
            bool anyClosedNeg = false;
            int closedCount = 0;
            int openCount = 0;

            foreach (int root in mesh.TriangleIndices()) {
                if (visited[root])
                    continue;
                int qh = 0, qt = 0;
                visited[root] = true;
                queue[qt++] = root;
                bool closed = true;
                int minTid = root;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                Index3i tv0 = mesh.GetTriangle(root);
                Vector3d o = scaledPts[vidToLocal[tv0.a]];
                double sum = 0.0, perm = 0.0, under = 0.0, absSum = 0.0;

                while (qh < qt) {
                    if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
                        return false;
                    int t = queue[qh++];
                    if (t < minTid)
                        minTid = t;
                    Index3i tv = mesh.GetTriangle(t);
                    Vector3d pa = scaledPts[vidToLocal[tv.a]];
                    Vector3d pb = scaledPts[vidToLocal[tv.b]];
                    Vector3d pc = scaledPts[vidToLocal[tv.c]];
                    box.Contain(pa);
                    box.Contain(pb);
                    box.Contain(pc);
                    AccumulateScaledVolTerm(pa, pb, pc, o, ref sum, ref perm, ref under, ref absSum);

                    Index3i te = mesh.GetTriEdges(t);
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k) {
                        int nt = nbrs[k];
                        if (nt == DMesh3.InvalidID) {
                            if (seamMateOfEdge != null && seamMateOfEdge.TryGetValue(te[k], out int mate)) {
                                nt = mate;
                            } else {
                                closed = false;
                                continue;
                            }
                        }
                        if (!visited[nt]) {
                            visited[nt] = true;
                            queue[qt++] = nt;
                        }
                    }
                }

                var tids = new int[qt];
                Array.Copy(queue, 0, tids, 0, qt);
                int volSign = 0;
                if (closed) {
                    closedCount++;
                    volSign = EvaluateVolumeSign(mesh, vidToLocal, scaledPts, tids, qt, sum, perm, under, absSum);
                    if (volSign < 0)
                        anyClosedNeg = true;
                } else {
                    openCount++;
                }

                comps.Add(new CompData {
                    Tids = tids,
                    IsClosed = closed,
                    RawSign = volSign,
                    EffSign = volSign,
                    AbsScaledVol = Math.Abs(sum) / 6.0,
                    ScaledBox = box,
                    MinTid = minTid
                });
            }

            if (!anyClosedNeg)
                return true;

            return OrientComponents(mesh, vidToLocal, scaledPts, comps, closedCount, openCount, maxTid, result);
        }

        private bool OrientComponents(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            List<CompData> comps,
            int closedCount,
            int openCount,
            int maxTid,
            SeamAndOrientationResult result)
        {
            // Single closed negative component with no other components: 100% outside -> flip immediately.
            if (closedCount == 1 && openCount == 0) {
                var flipped = new bool[maxTid];
                int[] tids = comps[0].Tids;
                for (int i = 0; i < tids.Length; ++i)
                    flipped[tids[i]] = true;
                result.TriFlipped = flipped;
                result.TurnedPartCount = 1;
                return true;
            }

            // Sort closed components with nonzero exact volume by descending |scaledVol| (tie-break MinTid)
            // so outer shells are decided before enclosed cavities or nested islands.
            var closedOrder = new List<int>(closedCount);
            var rawPosComps = new List<int>();
            for (int i = 0; i < comps.Count; ++i) {
                if (comps[i].IsClosed && comps[i].RawSign != 0) {
                    closedOrder.Add(i);
                    if (comps[i].RawSign > 0)
                        rawPosComps.Add(i);
                }
            }
            closedOrder.Sort((a, b) => {
                int c = comps[b].AbsScaledVol.CompareTo(comps[a].AbsScaledVol);
                return c != 0 ? c : comps[a].MinTid.CompareTo(comps[b].MinTid);
            });

            // Build an exact-winding AABB tree ONLY for open components (when present).
            // All closed components use zero-tree exact +X ray-triangle winding in scaled [-2, 2]^3 space.
            DMeshAABBTree3? openTree = null;
            if (openCount > 0) {
                DMesh3 openMesh = BuildScaledSubmesh(mesh, vidToLocal, scaledPts, comps, c => !c.IsClosed);
                if (IsCancelled(null))
                    return false;
                openTree = new DMeshAABBTree3(openMesh, true);
                openTree.WindingNumber(Vector3d.Zero);
            }

            var decidedNegCavities = new List<int>();   // EffSign < 0 (kept raw-neg cavities or flipped raw-pos cavities)
            var decidedFlippedPos = new List<int>();    // RawSign < 0 && EffSign > 0
            bool anyFlipped = false;

            for (int oi = 0; oi < closedOrder.Count; ++oi) {
                if (IsCancelled(null))
                    return false;
                int ci = closedOrder[oi];
                CompData comp = comps[ci];

                if (comp.RawSign < 0) {
                    // Gather unflipped positive closed components whose box intersects comp (excludes flipped raw-pos cavities).
                    var ambientClosed = new List<(CompData Comp, int Weight)>();
                    for (int k = 0; k < rawPosComps.Count; ++k) {
                        CompData pk = comps[rawPosComps[k]];
                        if (!pk.Flipped && pk.ScaledBox.Intersects(comp.ScaledBox))
                            ambientClosed.Add((pk, 1));
                    }

                    if (ambientClosed.Count == 0 && openTree == null) {
                        comp.EffSign = 1;
                        comp.Flipped = true;
                        anyFlipped = true;
                        result.TurnedPartCount++;
                        decidedFlippedPos.Add(ci);
                        continue;
                    }

                    if (!comp.TidsSorted) {
                        Array.Sort(comp.Tids);
                        comp.TidsSorted = true;
                    }
                    List<SurfaceSample> samples = BuildSurfaceSamples(mesh, vidToLocal, scaledPts, comp, inwardIsPlusN: true);
                    if (samples.Count == 0)
                        continue;

                    // Include strictly larger enclosing raw-negative cavities so a turned island inside a real cavity sees ambient 0.
                    if (!AddStrictlyEnclosingRawNegCavities(mesh, vidToLocal, scaledPts, comp, comps, decidedNegCavities, samples, ambientClosed))
                        return false;

                    if (!EvaluateAmbientWindingBatch(mesh, vidToLocal, scaledPts, comp, ambientClosed, openTree, samples, out double[] wVals))
                        return false;

                    int outsideCount = 0;
                    for (int si = 0; si < samples.Count; ++si) {
                        if (wVals[si] <= 0.5)
                            outsideCount++;
                    }

                    double outsideFraction = (double)outsideCount / samples.Count;
                    if (outsideFraction >= ClearTurnedPartOutsideFraction) {
                        comp.EffSign = 1;
                        comp.Flipped = true;
                        anyFlipped = true;
                        result.TurnedPartCount++;
                        decidedFlippedPos.Add(ci);
                    } else if (outsideFraction <= ClearCavityOutsideFraction) {
                        comp.EffSign = -1;
                        decidedNegCavities.Add(ci);
                    } else {
                        // Unclear: leave orientation unchanged and report a warning.
                        comp.EffSign = -1;
                        result.UnclearOrientationCount++;
                    }
                } else if (comp.RawSign > 0 && anyFlipped) {
                    // Positive-volume closed component overlapping at least one larger flipped inside-out host:
                    // apply the same three symmetric answers (clearly cavity -> flip, clearly outside -> keep, else warn).
                    var rawTargets = new List<(CompData Comp, int Weight)>();
                    var newTargets = new List<(CompData Comp, int Weight)>();
                    bool overlapsFlippedHost = false;

                    for (int k = 0; k < decidedFlippedPos.Count; ++k) {
                        CompData fk = comps[decidedFlippedPos[k]];
                        if (fk.ScaledBox.Intersects(comp.ScaledBox)) {
                            overlapsFlippedHost = true;
                            rawTargets.Add((fk, 1));   // raw winding of fk is -1 inside -> +1 * w_raw
                            newTargets.Add((fk, -1));  // oriented winding of fk is +1 inside -> -1 * w_raw
                        }
                    }
                    if (!overlapsFlippedHost)
                        continue;

                    for (int prev = 0; prev < oi; ++prev) {
                        CompData pk = comps[closedOrder[prev]];
                        if (pk.RawSign > 0 &&
                            pk.AbsScaledVol > comp.AbsScaledVol * (1.0 + 1e-6) &&
                            pk.ScaledBox.Intersects(comp.ScaledBox)) {
                            rawTargets.Add((pk, 1));
                            newTargets.Add((pk, pk.Flipped ? -1 : 1));
                        }
                    }
                    for (int k = 0; k < decidedNegCavities.Count; ++k) {
                        CompData nk = comps[decidedNegCavities[k]];
                        if (nk.RawSign < 0 && nk.ScaledBox.Intersects(comp.ScaledBox)) {
                            rawTargets.Add((nk, 1));
                            newTargets.Add((nk, 1));
                        }
                    }

                    if (!comp.TidsSorted) {
                        Array.Sort(comp.Tids);
                        comp.TidsSorted = true;
                    }
                    List<SurfaceSample> samples = BuildSurfaceSamples(mesh, vidToLocal, scaledPts, comp, inwardIsPlusN: false);
                    if (samples.Count == 0)
                        continue;

                    if (!EvaluateAmbientWindingBatch(mesh, vidToLocal, scaledPts, comp, rawTargets, null, samples, out double[] rawEnv))
                        return false;
                    if (!EvaluateAmbientWindingBatch(mesh, vidToLocal, scaledPts, comp, newTargets, null, samples, out double[] newEnv))
                        return false;

                    int cavityOfFlippedCount = 0;
                    for (int si = 0; si < samples.Count; ++si) {
                        if (rawEnv[si] <= -0.5 && newEnv[si] >= 0.5)
                            cavityOfFlippedCount++;
                    }

                    double insideFlippedFrac = (double)cavityOfFlippedCount / samples.Count;
                    if (insideFlippedFrac >= 1.0 - ClearCavityOutsideFraction) {
                        comp.EffSign = -1;
                        comp.Flipped = true;
                        result.TurnedPartCount++;
                        decidedNegCavities.Add(ci);
                    } else if (insideFlippedFrac > ClearCavityOutsideFraction) {
                        // Unclear (partly inside, partly outside flipped host): leave positive unchanged and warn.
                        result.UnclearOrientationCount++;
                    }
                }
            }

            if (result.TurnedPartCount > 0) {
                var triFlipped = new bool[maxTid];
                for (int i = 0; i < comps.Count; ++i) {
                    if (!comps[i].Flipped)
                        continue;
                    int[] tids = comps[i].Tids;
                    for (int k = 0; k < tids.Length; ++k)
                        triFlipped[tids[k]] = true;
                }
                result.TriFlipped = triFlipped;
            }
            return true;
        }

        private bool AddStrictlyEnclosingRawNegCavities(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            CompData comp,
            List<CompData> allComps,
            List<int> decidedNegCavities,
            List<SurfaceSample> samples,
            List<(CompData Comp, int Weight)> ambientClosed)
        {
            var singleTarget = new List<(CompData Comp, int Weight)>(1);
            for (int k = 0; k < decidedNegCavities.Count; ++k) {
                if (IsCancelled(null))
                    return false;
                CompData cand = allComps[decidedNegCavities[k]];
                if (cand.RawSign >= 0)
                    continue; // Flipped raw-positive cavities were already excluded from ambientClosed.
                if (!(cand.AbsScaledVol > comp.AbsScaledVol * (1.0 + 1e-6)))
                    continue;
                if (!ContainsBox3(cand.ScaledBox, comp.ScaledBox))
                    continue;

                singleTarget.Clear();
                singleTarget.Add((cand, 1));
                if (!EvaluateAmbientWindingBatch(mesh, vidToLocal, scaledPts, comp, singleTarget, null, samples, out double[] wCand))
                    return false;
                int insideCnt = 0;
                for (int si = 0; si < samples.Count; ++si) {
                    if (Math.Abs(wCand[si]) >= 0.5)
                        insideCnt++;
                }
                if (insideCnt * 10 >= samples.Count * 9)
                    ambientClosed.Add((cand, 1));
            }
            return true;
        }

        private struct SurfaceSample
        {
            public Vector3d Point;
            public Vector3d InsidePoint;
            public Vector3d NormalIn;
            public double Delta;
        }

        private List<SurfaceSample> BuildSurfaceSamples(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            CompData comp,
            bool inwardIsPlusN)
        {
            int n = comp.Tids.Length;
            int[] tids = comp.Tids;
            var upTo = new double[n];
            double totalArea2 = 0.0;
            int chunks = (Parallel && n >= 16384)
                ? Math.Max(1, Math.Min(Environment.ProcessorCount * 2, n / 4096))
                : 1;
            if (chunks <= 1) {
                for (int k = 0; k < n; ++k) {
                    Index3i tv = mesh.GetTriangle(tids[k]);
                    Vector3d a = scaledPts[vidToLocal[tv.a]];
                    Vector3d b = scaledPts[vidToLocal[tv.b]];
                    Vector3d c = scaledPts[vidToLocal[tv.c]];
                    double area2 = (b - a).Cross(c - a).Length;
                    if (area2 > 0.0 && MathUtil.IsFinite(area2))
                        totalArea2 += area2;
                    upTo[k] = totalArea2;
                }
            } else {
                gParallel.ForRange(chunks, () => 0, (ci, _) => {
                    int k0 = (int)((long)ci * n / chunks);
                    int k1 = (int)((long)(ci + 1) * n / chunks);
                    for (int k = k0; k < k1; ++k) {
                        Index3i tv = mesh.GetTriangle(tids[k]);
                        Vector3d a = scaledPts[vidToLocal[tv.a]];
                        Vector3d b = scaledPts[vidToLocal[tv.b]];
                        Vector3d c = scaledPts[vidToLocal[tv.c]];
                        double area2 = (b - a).Cross(c - a).Length;
                        upTo[k] = (area2 > 0.0 && MathUtil.IsFinite(area2)) ? area2 : 0.0;
                    }
                });
                for (int k = 0; k < n; ++k) {
                    totalArea2 += upTo[k];
                    upTo[k] = totalArea2;
                }
            }
            if (!(totalArea2 > 0.0))
                return new List<SurfaceSample>();

            double diag = comp.ScaledBox.DiagonalLength;
            double scaledArea = 0.5 * totalArea2;
            double thickness = scaledArea > 0.0 ? (0.25 * comp.AbsScaledVol / scaledArea) : 0.0;
            double delta = Math.Min(1e-4 * diag, thickness);
            if (!(delta > 0.0))
                delta = 1e-6 * diag;

            var samples = new List<SurfaceSample>(OrientationSampleCount);
            for (int asked = 1; asked <= OrientationSampleCount; ++asked) {
                int place = 0;
                for (int bit = 1, i = asked - 1; bit < OrientationSampleCount; bit <<= 1, i >>= 1)
                    place = (place << 1) | (i & 1);
                double target = (place + 0.5) / OrientationSampleCount * totalArea2;
                int lo = 0, hi = n - 1;
                while (lo < hi) {
                    int mid = lo + ((hi - lo) >> 1);
                    if (upTo[mid] > target)
                        hi = mid;
                    else
                        lo = mid + 1;
                }
                Index3i tv = mesh.GetTriangle(comp.Tids[lo]);
                Vector3d a = scaledPts[vidToLocal[tv.a]];
                Vector3d b = scaledPts[vidToLocal[tv.b]];
                Vector3d c = scaledPts[vidToLocal[tv.c]];
                Vector3d cross = (b - a).Cross(c - a);
                if (!TrySafeNormalize(cross, out Vector3d nrm))
                    continue;
                Vector3d nIn = inwardIsPlusN ? nrm : -nrm;

                int u = (193 * place + 128) & 255;
                int v = (146 * place + 128) & 255;
                if (u + v > 255) {
                    u = 255 - u;
                    v = 255 - v;
                }
                double wa = (256 - u - v) / 258.0;
                double wb = (u + 1) / 258.0;
                double wc = (v + 1) / 258.0;
                Vector3d pt = wa * a + wb * b + wc * c;
                samples.Add(new SurfaceSample {
                    Point = pt,
                    InsidePoint = pt + delta * nIn,
                    NormalIn = nIn,
                    Delta = delta
                });
            }
            return samples;
        }

        private bool EvaluateAmbientWindingBatch(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            CompData selfComp,
            List<(CompData Comp, int Weight)> closedTargets,
            DMeshAABBTree3? openTree,
            List<SurfaceSample> samples,
            out double[] wOut)
        {
            int kCount = samples.Count;
            wOut = new double[kCount];
            var onPts = new Vector3d[kCount];
            for (int i = 0; i < kCount; ++i)
                onPts[i] = samples[i].Point;

            int[] closedW;
            bool[] hitSurf;
            if (closedTargets.Count > 0) {
                if (!EvaluateClosedRayWindingBatch(mesh, vidToLocal, scaledPts, closedTargets, onPts, out closedW, out hitSurf))
                    return false;
            } else {
                closedW = new int[kCount];
                hitSurf = new bool[kCount];
            }

            List<int>? flushIdx = null;
            for (int i = 0; i < kCount; ++i) {
                double w = closedW[i];
                bool onSurf = hitSurf[i];
                if (openTree != null) {
                    double wOpen = openTree.WindingNumber(onPts[i]);
                    w += wOpen;
                    if (!onSurf) {
                        double nearDistSq;
                        int nearTid = openTree.FindNearestTriangle(onPts[i], out nearDistSq, SurfaceHitDistTol);
                        if (nearTid != DMesh3.InvalidID && nearDistSq <= SurfaceHitDistSqTol)
                            onSurf = true;
                    }
                }
                wOut[i] = w;
                if (onSurf) {
                    flushIdx ??= new List<int>();
                    flushIdx.Add(i);
                }
            }

            if (flushIdx == null)
                return true;

            // Samples on a coincident/flush surface of a target solid: evaluate slightly inside selfComp.
            int fCount = flushIdx.Count;
            var inPts = new Vector3d[fCount];
            var confirmed = new bool[fCount];
            var selfTarget = new List<(CompData Comp, int Weight)>(1) { (selfComp, 1) };
            int expectedSign = selfComp.RawSign < 0 ? -1 : 1;

            for (int attempt = 0; attempt < 3; ++attempt) {
                var pendingMap = new List<int>();
                var pendingPts = new List<Vector3d>();
                double scale = attempt == 0 ? 1.0 : (attempt == 1 ? 0.015625 : 0.015625 * 0.015625);
                for (int fi = 0; fi < fCount; ++fi) {
                    if (confirmed[fi])
                        continue;
                    SurfaceSample s = samples[flushIdx[fi]];
                    Vector3d pIn = attempt == 0 ? s.InsidePoint : (s.Point + (s.Delta * scale) * s.NormalIn);
                    inPts[fi] = pIn;
                    pendingMap.Add(fi);
                    pendingPts.Add(pIn);
                }
                if (pendingPts.Count == 0)
                    break;
                if (!EvaluateClosedRayWindingBatch(mesh, vidToLocal, scaledPts, selfTarget, pendingPts.ToArray(), out int[] selfW, out bool[] selfHit))
                    return false;
                for (int pi = 0; pi < pendingMap.Count; ++pi) {
                    if (!selfHit[pi] && selfW[pi] * expectedSign > 0)
                        confirmed[pendingMap[pi]] = true;
                }
            }

            int[] closedInW;
            if (closedTargets.Count > 0) {
                if (!EvaluateClosedRayWindingBatch(mesh, vidToLocal, scaledPts, closedTargets, inPts, out closedInW, out _))
                    return false;
            } else {
                closedInW = new int[fCount];
            }

            for (int fi = 0; fi < fCount; ++fi) {
                double w = closedInW[fi];
                if (openTree != null)
                    w += openTree.WindingNumber(inPts[fi]);
                wOut[flushIdx[fi]] = w;
            }
            return true;
        }

        private bool EvaluateClosedRayWindingBatch(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            List<(CompData Comp, int Weight)> targets,
            Vector3d[] probes,
            out int[] winding,
            out bool[] hitOnSurface)
        {
            int kCount = probes.Length;
            winding = new int[kCount];
            hitOnSurface = new bool[kCount];
            if (kCount == 0 || targets.Count == 0)
                return true;

            var pySorted = new double[kCount];
            var pOrder = new int[kCount];
            double probeMinX = double.PositiveInfinity;
            double probeMinZ = double.PositiveInfinity, probeMaxZ = double.NegativeInfinity;
            for (int i = 0; i < kCount; ++i) {
                Vector3d p = probes[i];
                pySorted[i] = p.y;
                pOrder[i] = i;
                if (p.x < probeMinX) probeMinX = p.x;
                if (p.z < probeMinZ) probeMinZ = p.z;
                if (p.z > probeMaxZ) probeMaxZ = p.z;
            }
            Array.Sort(pySorted, pOrder);
            double probeMinY = pySorted[0];
            double probeMaxY = pySorted[kCount - 1];

            var sortedProbes = new Vector3d[kCount];
            for (int i = 0; i < kCount; ++i)
                sortedProbes[i] = probes[pOrder[i]];

            for (int ti = 0; ti < targets.Count; ++ti) {
                CompData comp = targets[ti].Comp;
                int weight = targets[ti].Weight;
                if (weight == 0)
                    continue;
                if (comp.ScaledBox.Max.x + SurfaceHitDistTol < probeMinX ||
                    comp.ScaledBox.Max.y + SurfaceHitDistTol < probeMinY ||
                    comp.ScaledBox.Min.y - SurfaceHitDistTol > probeMaxY ||
                    comp.ScaledBox.Max.z + SurfaceHitDistTol < probeMinZ ||
                    comp.ScaledBox.Min.z - SurfaceHitDistTol > probeMaxZ)
                    continue;

                int[] tids = comp.Tids;
                int n = tids.Length;
                int chunks = (Parallel && n >= 16384)
                    ? Math.Max(1, Math.Min(Environment.ProcessorCount * 2, n / 4096))
                    : 1;
                if (chunks <= 1) {
                    ProcessClosedRayTriRange(mesh, vidToLocal, scaledPts, tids, weight, 0, n,
                        pySorted, pOrder, sortedProbes, kCount, probeMinX, probeMinY, probeMaxY, probeMinZ, probeMaxZ,
                        winding, hitOnSurface, null, null);
                    if (IsCancelled(null))
                        return false;
                } else {
                    var cW = new int[chunks][];
                    var cHit = new bool[chunks][];
                    object cLock = new object();
                    var cFlag = new volatileBool();
                    gParallel.ForRange(chunks, () => 0, (ci, _) => {
                        int t0 = (int)((long)ci * n / chunks);
                        int t1 = (int)((long)(ci + 1) * n / chunks);
                        var lw = new int[kCount];
                        var lh = new bool[kCount];
                        ProcessClosedRayTriRange(mesh, vidToLocal, scaledPts, tids, weight, t0, t1,
                            pySorted, pOrder, sortedProbes, kCount, probeMinX, probeMinY, probeMaxY, probeMinZ, probeMaxZ,
                            lw, lh, cLock, cFlag);
                        cW[ci] = lw;
                        cHit[ci] = lh;
                    });
                    if (cFlag.Value || IsCancelled(null))
                        return false;
                    for (int ci = 0; ci < chunks; ++ci) {
                        int[] lw = cW[ci];
                        bool[] lh = cHit[ci];
                        for (int i = 0; i < kCount; ++i) {
                            winding[i] += lw[i];
                            if (lh[i])
                                hitOnSurface[i] = true;
                        }
                    }
                }
            }
            return true;
        }

        private void ProcessClosedRayTriRange(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            int[] tids,
            int weight,
            int t0,
            int t1,
            double[] pySorted,
            int[] pOrder,
            Vector3d[] sortedProbes,
            int kCount,
            double probeMinX,
            double probeMinY,
            double probeMaxY,
            double probeMinZ,
            double probeMaxZ,
            int[] localW,
            bool[] localHit,
            object? cLock,
            volatileBool? cFlag)
        {
            int ticks = 0;
            for (int idx = t0; idx < t1; ++idx) {
                if ((++ticks & 4095) == 0) {
                    if (cFlag != null && (cFlag.Value || IsCancelled(cLock))) {
                        cFlag.Value = true;
                        return;
                    }
                    if (cFlag == null && IsCancelled(null))
                        return;
                }
                Index3i tv = mesh.GetTriangle(tids[idx]);
                Vector3d a = scaledPts[vidToLocal[tv.a]];
                Vector3d b = scaledPts[vidToLocal[tv.b]];
                Vector3d c = scaledPts[vidToLocal[tv.c]];

                double maxX = a.x > b.x ? (a.x > c.x ? a.x : c.x) : (b.x > c.x ? b.x : c.x);
                if (maxX + SurfaceHitDistTol < probeMinX)
                    continue;

                double minY = a.y < b.y ? (a.y < c.y ? a.y : c.y) : (b.y < c.y ? b.y : c.y);
                if (minY - SurfaceHitDistTol > probeMaxY)
                    continue;
                double maxY = a.y > b.y ? (a.y > c.y ? a.y : c.y) : (b.y > c.y ? b.y : c.y);
                if (maxY + SurfaceHitDistTol < probeMinY)
                    continue;

                double minZ = a.z < b.z ? (a.z < c.z ? a.z : c.z) : (b.z < c.z ? b.z : c.z);
                if (minZ - SurfaceHitDistTol > probeMaxZ)
                    continue;
                double maxZ = a.z > b.z ? (a.z > c.z ? a.z : c.z) : (b.z > c.z ? b.z : c.z);
                if (maxZ + SurfaceHitDistTol < probeMinZ)
                    continue;

                double yLo = minY - SurfaceHitDistTol;
                double yHi = maxY + SurfaceHitDistTol;

                // Binary search first probe with py >= yLo.
                int lo = 0, hi = kCount;
                while (lo < hi) {
                    int mid = lo + ((hi - lo) >> 1);
                    if (pySorted[mid] < yLo)
                        lo = mid + 1;
                    else
                        hi = mid;
                }
                if (lo >= kCount || pySorted[lo] > yHi)
                    continue;

                bool haveTri = false;
                double minX = 0.0;
                int o2 = 0;
                Triangle3d tri3 = default;

                for (int pi = lo; pi < kCount && pySorted[pi] <= yHi; ++pi) {
                    Vector3d p = sortedProbes[pi];
                    if (p.z < minZ - SurfaceHitDistTol || p.z > maxZ + SurfaceHitDistTol || p.x > maxX + SurfaceHitDistTol)
                        continue;

                    if (!haveTri) {
                        minX = a.x < b.x ? (a.x < c.x ? a.x : c.x) : (b.x < c.x ? b.x : c.x);
                        o2 = ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z));
                        tri3 = new Triangle3d(a, b, c);
                        haveTri = true;
                    }

                    int origIdx = pOrder[pi];
                    if (!localHit[origIdx] && p.x >= minX - SurfaceHitDistTol) {
                        Vector3d pCopy = p;
                        if (DistPoint3Triangle3.DistanceSqr(ref pCopy, ref tri3, out _, out _) <= SurfaceHitDistSqTol)
                            localHit[origIdx] = true;
                    }

                    if (o2 == 0 || p.y < minY || p.y > maxY || p.z < minZ || p.z > maxZ || p.x > maxX)
                        continue;

                    int e0 = PerturbedOrient2dYZ(a, b, p.y, p.z);
                    if ((o2 > 0 && e0 <= 0) || (o2 < 0 && e0 >= 0))
                        continue;
                    int e1 = PerturbedOrient2dYZ(b, c, p.y, p.z);
                    if ((o2 > 0 && e1 <= 0) || (o2 < 0 && e1 >= 0))
                        continue;
                    int e2 = PerturbedOrient2dYZ(c, a, p.y, p.z);
                    if ((o2 > 0 && e2 <= 0) || (o2 < 0 && e2 >= 0))
                        continue;

                    int o3 = ExactPredicates.Orient3d(a, b, c, p);
                    if (o3 == 0) {
                        localHit[origIdx] = true;
                    } else if (o2 > 0 && o3 < 0) {
                        localW[origIdx] += weight;
                    } else if (o2 < 0 && o3 > 0) {
                        localW[origIdx] -= weight;
                    }
                }
            }
        }

        private static int PerturbedOrient2dYZ(in Vector3d u, in Vector3d v, double py, double pz)
        {
            int o = ExactPredicates.Orient2d(new Vector2d(u.y, u.z), new Vector2d(v.y, v.z), new Vector2d(py, pz));
            if (o != 0)
                return o;
            // Simulation of Simplicity perturbation P' = (px, py + eps, pz + eps^2):
            // det(v - u, P' - u) = -(v.z - u.z) * eps + (v.y - u.y) * eps^2.
            if (u.z != v.z)
                return u.z > v.z ? 1 : -1;
            if (u.y != v.y)
                return v.y > u.y ? 1 : -1;
            return 0;
        }

        private static bool ContainsBox3(in AxisAlignedBox3d outer, in AxisAlignedBox3d inner)
        {
            return inner.Min.x >= outer.Min.x && inner.Max.x <= outer.Max.x &&
                   inner.Min.y >= outer.Min.y && inner.Max.y <= outer.Max.y &&
                   inner.Min.z >= outer.Min.z && inner.Max.z <= outer.Max.z;
        }

        private static DMesh3 BuildScaledSubmesh(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            List<CompData> comps,
            Func<CompData, bool> predicate)
        {
            var sub = new DMesh3(MeshComponents.None);
            var localToSub = new Dictionary<int, int>();
            for (int i = 0; i < comps.Count; ++i) {
                if (!predicate(comps[i]))
                    continue;
                int[] tids = comps[i].Tids;
                for (int k = 0; k < tids.Length; ++k) {
                    Index3i tv = mesh.GetTriangle(tids[k]);
                    int a = GetOrAddSubVert(sub, localToSub, vidToLocal[tv.a], scaledPts);
                    int b = GetOrAddSubVert(sub, localToSub, vidToLocal[tv.b], scaledPts);
                    int c = GetOrAddSubVert(sub, localToSub, vidToLocal[tv.c], scaledPts);
                    if (a != b && b != c && c != a)
                        sub.AppendTriangle(a, b, c);
                }
            }
            return sub;
        }

        private static int GetOrAddSubVert(DMesh3 sub, Dictionary<int, int> localToSub, int lv, Vector3d[] scaledPts)
        {
            if (localToSub.TryGetValue(lv, out int sv))
                return sv;
            sv = sub.AppendVertex(scaledPts[lv]);
            localToSub[lv] = sv;
            return sv;
        }

        private static void AccumulateScaledVolTerm(
            in Vector3d a,
            in Vector3d b,
            in Vector3d c,
            in Vector3d o,
            ref double sum,
            ref double perm,
            ref double under,
            ref double absSum)
        {
            // Identical algebraic form to ExactPredicates.VolumeSumWithBound so its proven error bound applies directly.
            double ux = a.x - o.x, uy = a.y - o.y, uz = a.z - o.z;
            double vx = b.x - o.x, vy = b.y - o.y, vz = b.z - o.z;
            double wx = c.x - o.x, wy = c.y - o.y, wz = c.z - o.z;
            double uyvz = uy * vz, uzvy = uz * vy, uzvx = uz * vx, uxvz = ux * vz, uxvy = ux * vy, uyvx = uy * vx;
            double det = wx * (uyvz - uzvy) + wy * (uzvx - uxvz) + wz * (uxvy - uyvx);
            sum += det;
            absSum += Math.Abs(det);
            perm += Math.Abs(wx) * (Math.Abs(uyvz) + Math.Abs(uzvy))
                  + Math.Abs(wy) * (Math.Abs(uzvx) + Math.Abs(uxvz))
                  + Math.Abs(wz) * (Math.Abs(uxvy) + Math.Abs(uyvx));
            under += Math.Abs(wx) + Math.Abs(wy) + Math.Abs(wz) + 1.0;
        }

        private static int EvaluateVolumeSign(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            int[] tids,
            int count,
            double sum,
            double perm,
            double under,
            double absSum)
        {
            double g = ExactPredicates.VolumeBoundG(count);
            double bound = ExactPredicates.VolumeBound(perm, under, absSum, g);
            if (ExactPredicates.VolumeBoundUsable(sum, bound, g)) {
                int fast = ExactPredicates.SignOfBoundedSum(sum, bound);
                if (fast != 0)
                    return fast;
            }

            // Filter undecided: delegate to ExactPredicates.VolumeSign on the component's scaled coordinates.
            var localToComp = new Dictionary<int, int>();
            var xyz = new List<double>();
            var corners = new int[3 * count];
            for (int i = 0; i < count; ++i) {
                Index3i tv = mesh.GetTriangle(tids[i]);
                for (int k = 0; k < 3; ++k) {
                    int lv = vidToLocal[tv[k]];
                    if (!localToComp.TryGetValue(lv, out int id)) {
                        id = xyz.Count / 3;
                        localToComp[lv] = id;
                        Vector3d p = scaledPts[lv];
                        xyz.Add(p.x);
                        xyz.Add(p.y);
                        xyz.Add(p.z);
                    }
                    corners[3 * i + k] = id;
                }
            }
            return ExactPredicates.VolumeSign(xyz.ToArray(), corners);
        }
    }
}
