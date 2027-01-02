#nullable enable
using System;
using System.Collections.Generic;

namespace g3
{
    public sealed partial class MeshSlicer
    {
        // Area-weighted surface-sample borders classifying a closed negative-volume component:
        //   outsideFraction >= ClearTurnedPartOutsideFraction (0.75, >= 48/64): clearly outside other solids -> turn outward
        //   outsideFraction <= ClearCavityOutsideFraction    (0.375, <= 24/64): clearly a cavity (incl. through-hole cavities) -> keep inward
        //   in between (0.375, 0.75): unclear (e.g., half-in, half-out box at 0.50) -> leave unchanged and warn
        internal const double ClearTurnedPartOutsideFraction = 0.75;
        internal const double ClearCavityOutsideFraction = 0.375;
        private const int OrientationSampleCount = 64;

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
            public int[]? EdgeCanonVLo;       // [maxEid] -> canonical local vertex lo for bit-identical seam interpolation
            public int[]? EdgeCanonVHi;       // [maxEid] -> canonical local vertex hi
            public bool[]? TriFlipped;        // [maxTid] -> true if triangle orientation was reversed for slicing
            public int TurnedPartCount;
            public int UnclearOrientationCount;
        }

        private static long MakeUndirectedKey(int a, int b)
        {
            return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        }

        private bool AnalyzeSeamsAndOrientation(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            out SeamAndOrientationResult result)
        {
            result = new SeamAndOrientationResult();
            int maxTid = mesh.MaxTriangleID;
            int maxEid = mesh.MaxEdgeID;
            int triCount = mesh.TriangleCount;

            // Step 0: Single pass over edges to detect any boundary edge while building connected components
            // via 1-based zero-initialized flat-array Union-Find (0 means root; stored value is parent + 1).
            int[] ufParent = new int[maxTid];

            int FindUf(int x)
            {
                int p = ufParent[x];
                while (p != 0) {
                    int r = p - 1;
                    int gp = ufParent[r];
                    if (gp == 0)
                        return r;
                    ufParent[x] = gp;
                    x = gp - 1;
                    p = ufParent[x];
                }
                return x;
            }

            bool compactE = mesh.EdgeCount == maxEid;
            bool hasBoundaryEdge = false;
            int compCount = triCount;
            int cancelTicks = 0;
            for (int eid = 0; eid < maxEid; ++eid) {
                if (!compactE && !mesh.IsEdge(eid))
                    continue;
                if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
                    return false;
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) {
                    hasBoundaryEdge = true;
                    break;
                }
                if (et.a != DMesh3.InvalidID) {
                    int ra = FindUf(et.a);
                    int rb = FindUf(et.b);
                    if (ra != rb) {
                        ufParent[rb] = ra + 1;
                        compCount--;
                    }
                }
            }

            if (IsCancelled(null))
                return false;

            if (!hasBoundaryEdge) {
                return AnalyzeClosedMeshOrientation(mesh, vidToLocal, scaledPts, ufParent, compCount, maxTid, triCount, result);
            }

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
            int[]? edgeCanonVLo = null;
            int[]? edgeCanonVHi = null;
            Dictionary<int, int>? seamMateOfEdge = null; // boundary eid -> paired mate tid

            void PairSeamEdges(SeamEdgeInfo first, SeamEdgeInfo second)
            {
                if (edgeRemap == null) {
                    edgeRemap = new int[maxEid];
                    edgeCanonVLo = new int[maxEid];
                    edgeCanonVHi = new int[maxEid];
                    for (int i = 0; i < maxEid; ++i) {
                        edgeRemap[i] = i;
                        edgeCanonVLo[i] = -1;
                        edgeCanonVHi[i] = -1;
                    }
                    seamMateOfEdge = new Dictionary<int, int>();
                }
                // Deterministic canonical edge ID = smaller of the two edge IDs.
                int canonEid = first.Eid < second.Eid ? first.Eid : second.Eid;
                Index2i canonEv = mesh.GetEdgeV(canonEid);
                int lv0 = vidToLocal[canonEv.a];
                int lv1 = vidToLocal[canonEv.b];
                int lo = lv0 < lv1 ? lv0 : lv1;
                int hi = lv0 < lv1 ? lv1 : lv0;

                edgeRemap[first.Eid] = canonEid;
                edgeRemap[second.Eid] = canonEid;
                edgeCanonVLo![first.Eid] = lo;
                edgeCanonVHi![first.Eid] = hi;
                edgeCanonVLo[second.Eid] = lo;
                edgeCanonVHi[second.Eid] = hi;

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
            result.EdgeCanonVLo = edgeCanonVLo;
            result.EdgeCanonVHi = edgeCanonVHi;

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
            SeamAndOrientationResult result)
        {
            if (triCount == 0)
                return true;

            bool compactT = triCount == maxTid;
            int cancelTicks = 0;
            if (compCount == 1) {
                // Single closed manifold component: filtered volume sign check (parallelized on large meshes).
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
                        if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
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
                            if ((++localTicks & 4095) == 0 && (volCancelled.Value || IsCancelled(volCancelLock))) {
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
                    if (volCancelled.Value || IsCancelled(null))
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
                    // Single standalone closed negative-volume body -> 100% outside other solids -> clearly turned.
                    var flipped = new bool[maxTid];
                    for (int i = 0; i < triCount; ++i)
                        flipped[tids[i]] = true;
                    result.TriFlipped = flipped;
                    result.TurnedPartCount = 1;
                }
                return true;
            }

            // Multiple closed components: single pass over triangles using the already-computed 1-based Union-Find roots.
            // If every component has provably positive volume, return immediately without area/box/BFS allocations.
            int[] rootToCid = new int[maxTid];
            for (int i = 0; i < maxTid; ++i)
                rootToCid[i] = -1;
            var sums = new double[compCount];
            var perms = new double[compCount];
            var unders = new double[compCount];
            var absSums = new double[compCount];
            var counts = new int[compCount];
            var origins = new Vector3d[compCount];
            int nextCid = 0;

            for (int t = 0; t < maxTid; ++t) {
                if (!compactT && !mesh.IsTriangle(t))
                    continue;
                if ((++cancelTicks & 4095) == 0 && IsCancelled(null))
                    return false;
                int r = t;
                int p = ufParent[r];
                while (p != 0) {
                    int pr = p - 1;
                    int gp = ufParent[pr];
                    if (gp == 0) {
                        r = pr;
                        break;
                    }
                    ufParent[r] = gp;
                    r = gp - 1;
                    p = ufParent[r];
                }
                int cid = rootToCid[r];
                Index3i tv = mesh.GetTriangle(t);
                Vector3d pa = scaledPts[vidToLocal[tv.a]];
                if (cid < 0) {
                    cid = nextCid++;
                    rootToCid[r] = cid;
                    origins[cid] = pa;
                }
                counts[cid]++;
                AccumulateScaledVolTerm(pa, scaledPts[vidToLocal[tv.b]], scaledPts[vidToLocal[tv.c]],
                    origins[cid], ref sums[cid], ref perms[cid], ref unders[cid], ref absSums[cid]);
            }

            bool allProvablyPositive = true;
            for (int c = 0; c < nextCid; ++c) {
                double g = ExactPredicates.VolumeBoundG(counts[c]);
                double bound = ExactPredicates.VolumeBound(perms[c], unders[c], absSums[c], g);
                if (!ExactPredicates.VolumeBoundUsable(sums[c], bound, g) ||
                    ExactPredicates.SignOfBoundedSum(sums[c], bound) <= 0) {
                    allProvablyPositive = false;
                    break;
                }
            }
            if (allProvablyPositive)
                return true;

            // At least one closed component is negative or filter-undecided: run full Stage 2 orientation analysis.
            return AnalyzeComponentsAndOrient(mesh, vidToLocal, scaledPts, maxTid, triCount, null, result);
        }

        private sealed class CompData
        {
            public int[] Tids = Array.Empty<int>();
            public bool IsClosed;
            public int RawSign;      // exact +1, 0, or -1 (0 for open or zero-volume)
            public int EffSign;      // effective orientation after Stage 2 (+1 or -1)
            public bool Flipped;
            public double AbsScaledVol;
            public double ScaledArea;
            public AxisAlignedBox3d ScaledBox;
            public int MinTid;
            public DMeshAABBTree3? SubTree;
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
                double areaSum = 0.0;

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
                    areaSum += 0.5 * (pb - pa).Cross(pc - pa).Length;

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
                    ScaledArea = areaSum,
                    ScaledBox = box,
                    MinTid = minTid
                });
            }

            if (!anyClosedNeg)
                return true;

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
            bool hasAmbientMesh = false;
            for (int i = 0; i < comps.Count; ++i) {
                if (comps[i].IsClosed && comps[i].RawSign != 0)
                    closedOrder.Add(i);
                if ((comps[i].IsClosed && comps[i].RawSign > 0) || !comps[i].IsClosed)
                    hasAmbientMesh = true;
            }
            closedOrder.Sort((a, b) => {
                int c = comps[b].AbsScaledVol.CompareTo(comps[a].AbsScaledVol);
                return c != 0 ? c : comps[a].MinTid.CompareTo(comps[b].MinTid);
            });

            // Build an exact-winding tree over all positive closed components (plus any open components)
            // in scaled coordinates [-2, 2]^3 so all winding queries are bit-identical under 2^k scaling.
            DMeshAABBTree3? posAndOpenTree = null;
            bool posTreeHasOpen = openCount > 0;
            if (hasAmbientMesh) {
                DMesh3 ambientMesh = BuildScaledSubmesh(mesh, vidToLocal, scaledPts, comps, c => (c.IsClosed && c.RawSign > 0) || !c.IsClosed);
                if (IsCancelled(null))
                    return false;
                posAndOpenTree = new DMeshAABBTree3(ambientMesh, true);
                posAndOpenTree.WindingNumber(Vector3d.Zero); // initialize ExactWindingCache before queries
            }

            var decidedNegCavities = new List<int>();   // indices into comps with EffSign < 0 (kept cavities or flipped positive cavities)
            var decidedFlippedPos = new List<int>();    // indices into comps with RawSign < 0 && EffSign > 0
            var decidedFlippedCav = new List<int>();    // indices into comps with RawSign > 0 && EffSign < 0 (was in posAndOpenTree as +1, now -1)
            bool anyFlipped = false;

            for (int oi = 0; oi < closedOrder.Count; ++oi) {
                if (IsCancelled(null))
                    return false;
                int ci = closedOrder[oi];
                CompData comp = comps[ci];

                if (comp.RawSign < 0) {
                    // Closed negative-volume component: measure the area-weighted fraction of its surface
                    // that lies outside unflipped positive/open solids (minus any strictly larger enclosing cavities).
                    // Already-flipped negative components (decidedFlippedPos) are NOT treated as solid obstacles
                    // against other raw-negative components, so overlapping, nested, or doubled turned solids all flip cleanly.
                    if (posAndOpenTree == null) {
                        // No positive or open ambient solids exist -> 100% outside.
                        comp.EffSign = 1;
                        comp.Flipped = true;
                        anyFlipped = true;
                        result.TurnedPartCount++;
                        decidedFlippedPos.Add(ci);
                        continue;
                    }

                    // Sort component triangles by Tid for deterministic area-weighted sampling.
                    Array.Sort(comp.Tids);
                    List<SurfaceSample> samples = BuildSurfaceSamples(mesh, vidToLocal, scaledPts, comp, inwardIsPlusN: true);
                    if (samples.Count == 0)
                        continue;

                    // Pre-filter already-decided strictly-larger enclosing raw-negative cavities (box containment,
                    // strictly larger volume so doubled cavities never cancel each other, and >90% enclosure)
                    // so an inside-out island inside a real cavity sees ambient 0.
                    List<int>? enclosingRawNegCavities = FindStrictlyEnclosingComponents(mesh, vidToLocal, scaledPts, comp, comps, decidedNegCavities, samples, out bool cancelled);
                    if (cancelled)
                        return false;

                    // Collect already-flipped raw-positive cavities (which are still in posAndOpenTree as +1)
                    // whose box intersects this component so their stale +1 contribution is removed.
                    List<int>? overlappingFlippedCav = null;
                    for (int k = 0; k < decidedFlippedCav.Count; ++k) {
                        int fk = decidedFlippedCav[k];
                        if (comps[fk].ScaledBox.Intersects(comp.ScaledBox)) {
                            overlappingFlippedCav ??= new List<int>();
                            overlappingFlippedCav.Add(fk);
                        }
                    }

                    int outsideCount = 0;
                    for (int si = 0; si < samples.Count; ++si) {
                        if ((si & 15) == 0 && IsCancelled(null))
                            return false;
                        SurfaceSample s = samples[si];
                        double w = QueryAmbientWinding(posAndOpenTree, posTreeHasOpen, comp, mesh, vidToLocal, scaledPts, s);

                        if (overlappingFlippedCav != null) {
                            for (int k = 0; k < overlappingFlippedCav.Count; ++k) {
                                CompData ck = comps[overlappingFlippedCav[k]];
                                if (!ck.ScaledBox.Contains(s.Point) && !ck.ScaledBox.Contains(s.InsidePoint))
                                    continue;
                                DMeshAABBTree3 ctree = GetOrBuildSubTree(mesh, vidToLocal, scaledPts, ck);
                                // ck was originally positive (in posAndOpenTree as +1) and flipped to a cavity of an
                                // inside-out host (not in posAndOpenTree), so remove ck's stale +1 from posAndOpenTree.
                                w -= QueryAmbientWinding(ctree, false, comp, mesh, vidToLocal, scaledPts, s);
                            }
                        }

                        if (enclosingRawNegCavities != null) {
                            for (int k = 0; k < enclosingRawNegCavities.Count; ++k) {
                                CompData ck = comps[enclosingRawNegCavities[k]];
                                if (ck.RawSign > 0)
                                    continue; // handled via overlappingFlippedCav above
                                DMeshAABBTree3 ctree = GetOrBuildSubTree(mesh, vidToLocal, scaledPts, ck);
                                w += QueryAmbientWinding(ctree, false, comp, mesh, vidToLocal, scaledPts, s);
                            }
                        }

                        if (w <= 0.5)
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
                    // Positive-volume closed component when at least one larger negative host was flipped:
                    // check whether this positive shell is the cavity of a flipped inside-out solid
                    // (e.g. an inside-out hollow box, where raw ambient < 0 and oriented ambient > 0).
                    List<int>? overlappingFlipped = null;
                    for (int k = 0; k < decidedFlippedPos.Count; ++k) {
                        int fk = decidedFlippedPos[k];
                        if (comps[fk].ScaledBox.Intersects(comp.ScaledBox)) {
                            overlappingFlipped ??= new List<int>();
                            overlappingFlipped.Add(fk);
                        }
                    }
                    if (overlappingFlipped == null)
                        continue;

                    Array.Sort(comp.Tids);
                    List<SurfaceSample> samples = BuildSurfaceSamples(mesh, vidToLocal, scaledPts, comp, inwardIsPlusN: false);
                    if (samples.Count == 0)
                        continue;

                    // Also gather other strictly-larger components whose boxes overlap comp so raw vs oriented ambient
                    // is exact even for 3-4 level deep reversed nested solids (skip equal-volume coincident duplicates).
                    List<int>? overlappingOtherPos = null;
                    for (int prev = 0; prev < oi; ++prev) {
                        int pk = closedOrder[prev];
                        if (comps[pk].RawSign > 0 &&
                            comps[pk].AbsScaledVol > comp.AbsScaledVol * (1.0 + 1e-6) &&
                            comps[pk].ScaledBox.Intersects(comp.ScaledBox)) {
                            overlappingOtherPos ??= new List<int>();
                            overlappingOtherPos.Add(pk);
                        }
                    }
                    List<int>? overlappingUnflippedNeg = null;
                    for (int k = 0; k < decidedNegCavities.Count; ++k) {
                        int nk = decidedNegCavities[k];
                        if (comps[nk].RawSign < 0 && comps[nk].ScaledBox.Intersects(comp.ScaledBox)) {
                            overlappingUnflippedNeg ??= new List<int>();
                            overlappingUnflippedNeg.Add(nk);
                        }
                    }

                    int cavityOfFlippedCount = 0;
                    for (int si = 0; si < samples.Count; ++si) {
                        if ((si & 15) == 0 && IsCancelled(null))
                            return false;
                        SurfaceSample s = samples[si];
                        double rawEnv = 0.0;
                        double newEnv = 0.0;

                        for (int k = 0; k < overlappingFlipped.Count; ++k) {
                            CompData fk = comps[overlappingFlipped[k]];
                            if (!fk.ScaledBox.Contains(s.Point) && !fk.ScaledBox.Contains(s.InsidePoint))
                                continue;
                            double w = QueryAmbientWinding(GetOrBuildSubTree(mesh, vidToLocal, scaledPts, fk), false, comp, mesh, vidToLocal, scaledPts, s);
                            rawEnv += w;   // raw was -1 inside fk
                            newEnv -= w;   // oriented is +1 inside fk
                        }
                        if (overlappingOtherPos != null) {
                            for (int k = 0; k < overlappingOtherPos.Count; ++k) {
                                CompData pk = comps[overlappingOtherPos[k]];
                                if (!pk.ScaledBox.Contains(s.Point) && !pk.ScaledBox.Contains(s.InsidePoint))
                                    continue;
                                double w = QueryAmbientWinding(GetOrBuildSubTree(mesh, vidToLocal, scaledPts, pk), false, comp, mesh, vidToLocal, scaledPts, s);
                                rawEnv += w;
                                newEnv += pk.Flipped ? -w : w;
                            }
                        }
                        if (overlappingUnflippedNeg != null) {
                            for (int k = 0; k < overlappingUnflippedNeg.Count; ++k) {
                                CompData nk = comps[overlappingUnflippedNeg[k]];
                                if (!nk.ScaledBox.Contains(s.Point) && !nk.ScaledBox.Contains(s.InsidePoint))
                                    continue;
                                double w = QueryAmbientWinding(GetOrBuildSubTree(mesh, vidToLocal, scaledPts, nk), false, comp, mesh, vidToLocal, scaledPts, s);
                                rawEnv += w;
                                newEnv += w;
                            }
                        }

                        if (rawEnv <= -0.5 && newEnv >= 0.5)
                            cavityOfFlippedCount++;
                    }

                    double insideFlippedFrac = (double)cavityOfFlippedCount / samples.Count;
                    if (insideFlippedFrac >= 1.0 - ClearCavityOutsideFraction) {
                        comp.EffSign = -1;
                        comp.Flipped = true;
                        result.TurnedPartCount++;
                        decidedNegCavities.Add(ci);
                        decidedFlippedCav.Add(ci);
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

        private struct SurfaceSample
        {
            public Vector3d Point;
            public Vector3d InsidePoint;
            public Vector3d NormalIn;
            public double Delta;
        }

        private static List<SurfaceSample> BuildSurfaceSamples(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            CompData comp,
            bool inwardIsPlusN)
        {
            int n = comp.Tids.Length;
            var upTo = new double[n];
            double totalArea = 0.0;
            for (int k = 0; k < n; ++k) {
                Index3i tv = mesh.GetTriangle(comp.Tids[k]);
                Vector3d a = scaledPts[vidToLocal[tv.a]];
                Vector3d b = scaledPts[vidToLocal[tv.b]];
                Vector3d c = scaledPts[vidToLocal[tv.c]];
                double area2 = (b - a).Cross(c - a).Length;
                if (area2 > 0.0 && MathUtil.IsFinite(area2))
                    totalArea += area2;
                upTo[k] = totalArea;
            }
            if (!(totalArea > 0.0))
                return new List<SurfaceSample>();

            double diag = comp.ScaledBox.DiagonalLength;
            double thickness = comp.ScaledArea > 0.0 ? (0.25 * comp.AbsScaledVol / comp.ScaledArea) : 0.0;
            double delta = Math.Min(1e-4 * diag, thickness);
            if (!(delta > 0.0))
                delta = 1e-6 * diag;

            var samples = new List<SurfaceSample>(OrientationSampleCount);
            for (int asked = 1; asked <= OrientationSampleCount; ++asked) {
                // Bit-reversed low-discrepancy index across cumulative area, plus deterministic interior barycentrics
                // (same low-discrepancy strategy as ExactMeshBoolean.InsideOut.cs).
                int place = 0;
                for (int bit = 1, i = asked - 1; bit < OrientationSampleCount; bit <<= 1, i >>= 1)
                    place = (place << 1) | (i & 1);
                double target = (place + 0.5) / OrientationSampleCount * totalArea;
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

        private static double QueryAmbientWinding(
            DMeshAABBTree3 tree,
            bool treeHasOpen,
            CompData selfComp,
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            in SurfaceSample s)
        {
            // Evaluate both right on the triangle interior (immune to stepping across arbitrarily thin walls)
            // and slightly inside selfComp (immune to 0.5-ULP rounding of barycentric points on coincident/flush faces).
            double wOn = tree.WindingNumber(s.Point);
            double wIn = QueryInwardWinding(tree, selfComp, mesh, vidToLocal, scaledPts, s);

            if (Math.Abs(wOn - wIn) <= 0.1)
                return !treeHasOpen ? Math.Round(wIn) : wIn;

            // They disagree: either s.Point lies on/within rounding of a coincident or flush face of tree (use wIn),
            // or s.InsidePoint stepped across a thin wall thinner than s.Delta (use wOn).
            double nearDistSq;
            int nearTid = tree.FindNearestTriangle(s.Point, out nearDistSq, 1e-12);
            if (nearTid != DMesh3.InvalidID && nearDistSq <= 1e-26)
                return !treeHasOpen ? Math.Round(wIn) : wIn;

            return !treeHasOpen ? Math.Round(wOn) : wOn;
        }

        private static double QueryInwardWinding(
            DMeshAABBTree3 tree,
            CompData selfComp,
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            in SurfaceSample s)
        {
            DMeshAABBTree3 selfTree = GetOrBuildSubTree(mesh, vidToLocal, scaledPts, selfComp);
            double expectedSign = selfComp.RawSign < 0 ? -1.0 : 1.0;
            double step = s.Delta;
            for (int attempt = 0; attempt < 3; ++attempt) {
                Vector3d pIn = attempt == 0 ? s.InsidePoint : (s.Point + step * s.NormalIn);
                if (selfTree.WindingNumber(pIn) * expectedSign > 0.5)
                    return tree.WindingNumber(pIn);
                step *= 0.015625; // 2^-6
            }
            return tree.WindingNumber(s.InsidePoint);
        }

        private List<int>? FindStrictlyEnclosingComponents(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            CompData comp,
            List<CompData> allComps,
            List<int> candidates,
            List<SurfaceSample> samples,
            out bool cancelled)
        {
            cancelled = false;
            List<int>? enclosing = null;
            for (int k = 0; k < candidates.Count; ++k) {
                if (IsCancelled(null)) {
                    cancelled = true;
                    return null;
                }
                int ci = candidates[k];
                CompData cand = allComps[ci];
                if (!(cand.AbsScaledVol > comp.AbsScaledVol * (1.0 + 1e-6)))
                    continue;
                if (!ContainsBox3(cand.ScaledBox, comp.ScaledBox))
                    continue;
                DMeshAABBTree3 ctree = GetOrBuildSubTree(mesh, vidToLocal, scaledPts, cand);
                int insideCnt = 0;
                for (int si = 0; si < samples.Count; ++si) {
                    double w = QueryAmbientWinding(ctree, false, comp, mesh, vidToLocal, scaledPts, samples[si]);
                    if (Math.Abs(w) >= 0.5)
                        insideCnt++;
                }
                if (insideCnt * 10 >= samples.Count * 9) {
                    enclosing ??= new List<int>();
                    enclosing.Add(ci);
                }
            }
            return enclosing;
        }

        private static bool ContainsBox3(in AxisAlignedBox3d outer, in AxisAlignedBox3d inner)
        {
            return inner.Min.x >= outer.Min.x && inner.Max.x <= outer.Max.x &&
                   inner.Min.y >= outer.Min.y && inner.Max.y <= outer.Max.y &&
                   inner.Min.z >= outer.Min.z && inner.Max.z <= outer.Max.z;
        }

        private static DMeshAABBTree3 GetOrBuildSubTree(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            CompData comp)
        {
            if (comp.SubTree != null)
                return comp.SubTree;
            DMesh3 sub = BuildScaledSubmeshForTids(mesh, vidToLocal, scaledPts, comp.Tids);
            var tree = new DMeshAABBTree3(sub, true);
            tree.WindingNumber(Vector3d.Zero);
            comp.SubTree = tree;
            return tree;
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

        private static DMesh3 BuildScaledSubmeshForTids(
            DMesh3 mesh,
            int[] vidToLocal,
            Vector3d[] scaledPts,
            int[] tids)
        {
            var sub = new DMesh3(MeshComponents.None);
            var localToSub = new Dictionary<int, int>(tids.Length);
            for (int k = 0; k < tids.Length; ++k) {
                Index3i tv = mesh.GetTriangle(tids[k]);
                int a = GetOrAddSubVert(sub, localToSub, vidToLocal[tv.a], scaledPts);
                int b = GetOrAddSubVert(sub, localToSub, vidToLocal[tv.b], scaledPts);
                int c = GetOrAddSubVert(sub, localToSub, vidToLocal[tv.c], scaledPts);
                if (a != b && b != c && c != a)
                    sub.AppendTriangle(a, b, c);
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
