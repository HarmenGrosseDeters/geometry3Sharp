// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;

namespace g3
{
    public partial class MeshSkinWeights
    {
        class BranchInfo
        {
            public int Id;
            public List<int> Bones;
            public int FirstBone;
            public int NextBone;      // -1 if leaf after FirstBone
            public int FirstOuterJ;   // outer joint of FirstBone
            public Vector3d RootPt;
            public Vector3d AttachPt;
            public double S;          // arc-length along candidate backbone
            public double Gap;
            public double ChainLen;
            public Vector3d FirstDir; // unit vector leaving RootPt along FirstBone
            public Vector3d LatVec;   // lateral component perpendicular to backbone (dimensionless)
            public double LatLen;
            public bool Connected;
        }

        class GirdleInfo
        {
            public BranchInfo A, B;
            public bool IsBridge;
            public Vector3d CornerA, CornerB;
            public double S;
            public double Width;
            public double MeanChainLen;
            public Vector3d LatAxis;  // unit vector from B to A perpendicular to backbone
            public double SymScore;
        }

        void ResolveDerivedHints(ref IReadOnlyList<int> useGroups, ref IReadOnlyList<IReadOnlyList<Triangle3d>> useAreas)
        {
            bool callerGaveGroups = useGroups != null;
            bool callerGaveAreas = useAreas != null;
            if (callerGaveGroups && callerGaveAreas) {
                DerivedHintsReason = "caller supplied BoneGroups and BoneAreas";
                return;
            }
            if (callerGaveGroups && !HasMultipleGroups(useGroups)) {
                DerivedHintsReason = "caller supplied single-group BoneGroups";
                return;
            }

            if (!DeriveHintsFromBones(Bones, out int[] derivedGroups, out IReadOnlyList<Triangle3d>[] derivedAreas, out int[] areaIndices, out string reason)) {
                DerivedHintsReason = reason;
                return;
            }

            bool appliedGroups = false;
            bool appliedAreas = false;
            if (!callerGaveGroups) {
                useGroups = derivedGroups;
                DerivedBoneGroups = Array.AsReadOnly(derivedGroups);
                appliedGroups = true;
            }
            if (!callerGaveAreas && derivedAreas != null && areaIndices.Length > 0) {
                useAreas = derivedAreas;
                DerivedBoneAreaIndices = Array.AsReadOnly(areaIndices);
                appliedAreas = true;
            }

            if (!appliedGroups && !appliedAreas) {
                DerivedHintsReason = "caller supplied BoneGroups; skeleton has no trunk width";
            }
        }

        static bool HasMultipleGroups(IReadOnlyList<int> groups)
        {
            if (groups == null || groups.Count < 2) return false;
            int first = groups[0];
            for (int i = 1; i < groups.Count; i++) {
                if (groups[i] != first) return true;
            }
            return false;
        }

        /// <summary>
        /// Derives limb <see cref="BoneGroups"/> and trunk-width <see cref="BoneAreas"/> from bone segments alone,
        /// without bone names or coordinate-axis assumptions. Abstains cleanly if the skeleton does not show a clear
        /// central backbone with two separated bilateral limb pairs.
        /// </summary>
        internal static bool DeriveHintsFromBones(
            IReadOnlyList<Segment3d> bones,
            out int[] derivedGroups,
            out IReadOnlyList<Triangle3d>[] derivedAreas,
            out int[] areaIndices,
            out string reason)
        {
            derivedGroups = null;
            derivedAreas = null;
            areaIndices = null;
            reason = "";
            if (bones == null || bones.Count < 5) { reason = "fewer than five bones"; return false; }

            int nb = bones.Count;
            var ep = new Vector3d[2 * nb];
            var blen = new double[nb];
            var box = AxisAlignedBox3d.Empty;
            int validBones = 0;
            for (int b = 0; b < nb; b++) {
                ep[2 * b] = bones[b].P0;
                ep[2 * b + 1] = bones[b].P1;
                blen[b] = bones[b].Length;
                if (blen[b] > 0) {
                    validBones++;
                    box.Contain(ep[2 * b]);
                    box.Contain(ep[2 * b + 1]);
                }
            }
            double skelDiag = box.DiagonalLength;
            if (validBones < 5 || !(skelDiag > 0)) { reason = "fewer than five non-zero-length bones"; return false; }

            // --- Stage 1: Tight exact/near-exact joint welding (symmetric, never collapses a bone into a self-loop) ---
            var weldPairs = new List<(double d2, int a, int b)>();
            for (int b1 = 0; b1 < nb; b1++) {
                if (!(blen[b1] > 1e-12 * skelDiag)) continue;
                for (int b2 = b1 + 1; b2 < nb; b2++) {
                    if (!(blen[b2] > 1e-12 * skelDiag)) continue;
                    double tol = Math.Min(0.005 * skelDiag, 0.25 * Math.Min(blen[b1], blen[b2]));
                    double tol2 = tol * tol;
                    for (int k1 = 0; k1 < 2; k1++) {
                        for (int k2 = 0; k2 < 2; k2++) {
                            double d2 = ep[2 * b1 + k1].DistanceSquared(ep[2 * b2 + k2]);
                            if (d2 <= tol2) weldPairs.Add((d2, 2 * b1 + k1, 2 * b2 + k2));
                        }
                    }
                }
            }
            weldPairs.Sort((x, y) => {
                int c = x.d2.CompareTo(y.d2);
                if (c != 0) return c;
                return CompareEndpointPair(ep[x.a], ep[x.b], ep[y.a], ep[y.b]);
            });

            var uf = new int[2 * nb];
            for (int i = 0; i < uf.Length; i++) uf[i] = i;
            Func<int, int> ufFind = (int x) => { while (uf[x] != x) x = uf[x] = uf[uf[x]]; return x; };
            var clMembers = new List<int>[2 * nb];
            for (int i = 0; i < 2 * nb; i++) clMembers[i] = new List<int> { i };
            foreach (var wp in weldPairs) {
                int ra = ufFind(wp.a), rb = ufFind(wp.b);
                if (ra == rb) continue;
                int small = clMembers[ra].Count <= clMembers[rb].Count ? ra : rb;
                int big = small == ra ? rb : ra;
                bool wouldCollapse = false;
                foreach (int idx in clMembers[small]) {
                    if (ufFind(idx ^ 1) == big) { wouldCollapse = true; break; }
                }
                if (wouldCollapse) continue;
                uf[small] = big;
                clMembers[big].AddRange(clMembers[small]);
                clMembers[small] = null;
            }

            // Build initial joint table with order-independent coordinate averaging
            var rootToJ = new Dictionary<int, int>();
            var jPts = new List<List<Vector3d>>();
            var bJ0 = new int[nb];
            var bJ1 = new int[nb];
            for (int b = 0; b < nb; b++) {
                if (!(blen[b] > 1e-12 * skelDiag)) { bJ0[b] = bJ1[b] = -1; continue; }
                for (int k = 0; k < 2; k++) {
                    int r = ufFind(2 * b + k);
                    int j;
                    if (!rootToJ.TryGetValue(r, out j)) {
                        j = jPts.Count;
                        rootToJ[r] = j;
                        jPts.Add(new List<Vector3d>());
                    }
                    jPts[j].Add(ep[2 * b + k]);
                    if (k == 0) bJ0[b] = j; else bJ1[b] = j;
                }
            }
            int nj = jPts.Count;
            var jPos = new Vector3d[nj];
            for (int j = 0; j < nj; j++) jPos[j] = MeanSorted(jPts[j]);

            // --- Stage 2: Close small collinear broken-joint gaps between unambiguous mutually nearest degree-1 tips ---
            var adj0 = BuildAdj(nj, nb, bJ0, bJ1);
            var compId0 = FindJointComps(nj, adj0);
            var bestTip = new int[nj];
            var bestDist = new double[nj];
            var secondDist = new double[nj];
            for (int j = 0; j < nj; j++) { bestTip[j] = -1; bestDist[j] = double.MaxValue; secondDist[j] = double.MaxValue; }
            for (int u = 0; u < nj; u++) {
                if (adj0[u].Count != 1) continue;
                int bA = adj0[u][0].b;
                int uOther = adj0[u][0].v;
                Vector3d dirA = SafeUnit(jPos[u] - jPos[uOther]);
                for (int v = 0; v < nj; v++) {
                    if (u == v || adj0[v].Count != 1) continue;
                    int bB = adj0[v][0].b;
                    if (bA == bB || compId0[u] == compId0[v]) continue;
                    double d = jPos[u].Distance(jPos[v]);
                    double dMax = Math.Min(0.06 * skelDiag, 0.45 * Math.Min(blen[bA], blen[bB]));
                    if (!(d > 0) || d > dMax) continue;
                    int vOther = adj0[v][0].v;
                    Vector3d dirB = SafeUnit(jPos[vOther] - jPos[v]);
                    Vector3d g = (jPos[v] - jPos[u]) / d;
                    if (dirA.Dot(g) <= 0.65 || dirB.Dot(g) <= 0.65 || dirA.Dot(dirB) <= 0.35) continue;
                    // Guard against bridging across a third bone sitting between u and v
                    Vector3d mid = 0.5 * (jPos[u] + jPos[v]);
                    double guard2 = (0.75 * d) * (0.75 * d);
                    bool blocked = false;
                    for (int bC = 0; bC < nb; bC++) {
                        if (bC == bA || bC == bB || bJ0[bC] < 0) continue;
                        if (bones[bC].DistanceSquared(mid) < guard2) { blocked = true; break; }
                    }
                    if (blocked) continue;
                    if (d < bestDist[u] || (d == bestDist[u] && bestTip[u] >= 0 && CompareVec(jPos[v], jPos[bestTip[u]]) < 0)) {
                        secondDist[u] = bestDist[u];
                        bestDist[u] = d;
                        bestTip[u] = v;
                    } else if (d < secondDist[u]) {
                        secondDist[u] = d;
                    }
                }
            }
            var juf = new int[nj];
            for (int j = 0; j < nj; j++) juf[j] = j;
            Func<int, int> jFind = (int x) => { while (juf[x] != x) x = juf[x] = juf[juf[x]]; return x; };
            for (int u = 0; u < nj; u++) {
                int v = bestTip[u];
                if (v > u && bestTip[v] == u) {
                    // Reject ambiguous bifurcation hubs (e.g. hips equidistant to left and right thighs)
                    if (secondDist[u] < 1.35 * bestDist[u] || secondDist[v] < 1.35 * bestDist[v]) continue;
                    int ru = jFind(u), rv = jFind(v);
                    if (ru != rv) juf[rv] = ru;
                }
            }
            // Compact joints after gap closing
            var jMap = new Dictionary<int, int>();
            var jPts2 = new List<List<Vector3d>>();
            for (int j = 0; j < nj; j++) {
                int r = jFind(j);
                int idx;
                if (!jMap.TryGetValue(r, out idx)) { idx = jPts2.Count; jMap[r] = idx; jPts2.Add(new List<Vector3d>()); }
                jPts2[idx].Add(jPos[j]);
            }
            nj = jPts2.Count;
            jPos = new Vector3d[nj];
            for (int j = 0; j < nj; j++) jPos[j] = MeanSorted(jPts2[j]);
            for (int b = 0; b < nb; b++) {
                if (bJ0[b] < 0) continue;
                bJ0[b] = jMap[jFind(bJ0[b])];
                bJ1[b] = jMap[jFind(bJ1[b])];
            }

            // Build cycle-free spanning forest (handles parallel twist/duplicate bones and tight hand clusters)
            var treeBones = new bool[nb];
            var parallelHost = new int[nb];
            for (int b = 0; b < nb; b++) parallelHost[b] = -1;
            var edgeOrder = new List<int>();
            for (int b = 0; b < nb; b++) if (bJ0[b] >= 0 && bJ0[b] != bJ1[b]) edgeOrder.Add(b);
            edgeOrder.Sort((a, b) => {
                int c = blen[b].CompareTo(blen[a]);
                if (c != 0) return c;
                return CompareVec(bones[a].Center, bones[b].Center);
            });
            var tuf = new int[nj];
            for (int j = 0; j < nj; j++) tuf[j] = j;
            Func<int, int> tFind = (int x) => { while (tuf[x] != x) x = tuf[x] = tuf[tuf[x]]; return x; };
            var edgeByPair = new Dictionary<Index2i, int>();
            foreach (int b in edgeOrder) {
                int u = bJ0[b], v = bJ1[b];
                var key = new Index2i(Math.Min(u, v), Math.Max(u, v));
                int ru = tFind(u), rv = tFind(v);
                if (ru != rv) {
                    tuf[rv] = ru;
                    treeBones[b] = true;
                    edgeByPair[key] = b;
                } else if (edgeByPair.TryGetValue(key, out int host)) {
                    parallelHost[b] = host;
                }
            }

            var adj = BuildAdjFiltered(nj, nb, bJ0, bJ1, treeBones);
            var compId = FindJointComps(nj, adj);

            var compJoints = new Dictionary<int, List<int>>();
            var compBones = new Dictionary<int, List<int>>();
            for (int j = 0; j < nj; j++) {
                int c = compId[j];
                List<int> list;
                if (!compJoints.TryGetValue(c, out list)) compJoints[c] = list = new List<int>();
                list.Add(j);
            }
            for (int b = 0; b < nb; b++) {
                if (bJ0[b] < 0) continue;
                int c = compId[bJ0[b]];
                List<int> list;
                if (!compBones.TryGetValue(c, out list)) compBones[c] = list = new List<int>();
                list.Add(b);
            }

            // --- Stage 3: Generate candidate central backbone polylines ---
            var candidates = new List<(List<int> verts, List<int> pathBones, int comp)>();
            foreach (var kv in compJoints) {
                int c = kv.Key;
                var verts = kv.Value;
                List<int> cBones;
                if (!compBones.TryGetValue(c, out cBones) || cBones.Count < 2) continue;

                var junctions = new List<int>();
                var tips = new List<int>();
                foreach (int v in verts) {
                    if (adj[v].Count >= 3) junctions.Add(v);
                    else if (adj[v].Count == 1) tips.Add(v);
                }
                junctions.Sort((a, b) => CompareVec(jPos[a], jPos[b]));
                tips.Sort((a, b) => CompareVec(jPos[a], jPos[b]));

                if (junctions.Count == 0 && tips.Count == 2) {
                    var path = TreePath(tips[0], tips[1], adj);
                    if (path.pathBones.Count >= 2)
                        candidates.Add((path.verts, path.pathBones, c));
                } else if (junctions.Count >= 2) {
                    var majorJ = junctions.Count <= 16 ? junctions
                        : junctions.OrderByDescending(j => adj[j].Count).ThenBy(j => j).Take(16).ToList();
                    for (int i = 0; i < majorJ.Count; i++) {
                        for (int k = i + 1; k < majorJ.Count; k++) {
                            var path = TreePath(majorJ[i], majorJ[k], adj);
                            var ext = ExtendAxially(path.verts, path.pathBones, adj, jPos);
                            candidates.Add((ext.verts, ext.pathBones, c));
                        }
                    }
                    if (tips.Count > 0) {
                        int dA = FarthestVertex(tips[0], adj, jPos);
                        int dB = FarthestVertex(dA, adj, jPos);
                        var diam = TreePath(dA, dB, adj);
                        if (diam.pathBones.Count >= 2)
                            candidates.Add((diam.verts, diam.pathBones, c));
                    }
                } else if (junctions.Count == 1 && tips.Count >= 2) {
                    var useTips = tips.Count <= 8 ? tips
                        : tips.OrderByDescending(t => jPos[t].Distance(jPos[junctions[0]])).ThenBy(t => t).Take(8).ToList();
                    for (int i = 0; i < useTips.Count; i++) {
                        for (int k = i + 1; k < useTips.Count; k++) {
                            var path = TreePath(useTips[i], useTips[k], adj);
                            if (path.pathBones.Count >= 2)
                                candidates.Add((path.verts, path.pathBones, c));
                        }
                    }
                }
            }

            if (candidates.Count == 0) { reason = "no central backbone found"; return false; }

            // Order-independent skeleton centroid for centrality preference
            Vector3d skelCenter = Vector3d.Zero;
            double totalLen = 0;
            foreach (int b in edgeOrder) {
                skelCenter += bones[b].Center * blen[b];
                totalLen += blen[b];
            }
            if (totalLen > 0) skelCenter /= totalLen;

            // --- Stage 4: Score every candidate backbone by its two main bilateral limb girdles ---
            double bestScore = -1;
            List<int> winVerts = null, winBones = null;
            double[] winCum = null;
            int winComp = -1;
            GirdleInfo winG1 = null, winG2 = null;

            foreach (var cand in candidates) {
                var cVerts = cand.verts;
                var cBones = cand.pathBones;
                int p = cBones.Count;
                var cum = new double[p + 1];
                for (int i = 0; i < p; i++) cum[i + 1] = cum[i] + jPos[cVerts[i]].Distance(jPos[cVerts[i + 1]]);
                double Lc = cum[p];
                if (!(Lc > 0.05 * skelDiag)) continue;

                var onBackboneVert = new HashSet<int>(cVerts);
                var onBackboneBone = new HashSet<int>(cBones);
                var branches = new List<BranchInfo>();

                // (a) Directly connected off-path subtrees along backbone
                for (int i = 0; i < cVerts.Count; i++) {
                    int v = cVerts[i];
                    foreach (var edge in adj[v]) {
                        if (onBackboneBone.Contains(edge.b)) continue;
                        var subBones = CollectSubtree(v, edge.b, onBackboneVert, adj, jPos, out double chainLen);
                        if (subBones.Count == 0) continue;
                        int outer = edge.v;
                        int nextB = FindPrimaryNextBone(outer, edge.b, adj, jPos);
                        Vector3d fDir = SafeUnit(jPos[outer] - jPos[v]);
                        Vector3d tVec = PolyTangent(cVerts, jPos, cum, cum[i]);
                        Vector3d lat = fDir - fDir.Dot(tVec) * tVec;
                        branches.Add(new BranchInfo {
                            Id = branches.Count,
                            Bones = subBones,
                            FirstBone = edge.b,
                            NextBone = nextB,
                            FirstOuterJ = outer,
                            RootPt = jPos[v],
                            AttachPt = jPos[v],
                            S = cum[i],
                            Gap = 0,
                            ChainLen = chainLen,
                            FirstDir = fDir,
                            LatVec = lat,
                            LatLen = lat.Length,
                            Connected = true
                        });
                    }
                }

                // (b) Disconnected components K != cand.comp
                foreach (var kv in compJoints) {
                    if (kv.Key == cand.comp) continue;
                    List<int> kBones;
                    if (!compBones.TryGetValue(kv.Key, out kBones) || kBones.Count == 0) continue;
                    var kTips = new List<int>();
                    foreach (int v in kv.Value) if (adj[v].Count == 1) kTips.Add(v);
                    if (kTips.Count == 0) continue;
                    kTips.Sort((a, b) => CompareVec(jPos[a], jPos[b]));

                    int rootJ = -1;
                    double minGap = double.MaxValue, maxTipDist = 0, bestS = 0;
                    Vector3d bestAttach = Vector3d.Zero;
                    foreach (int tip in kTips) {
                        ProjectOnPoly(cVerts, jPos, cum, jPos[tip], out double s, out double d, out Vector3d ap);
                        if (d > maxTipDist) maxTipDist = d;
                        if (d < minGap) { minGap = d; rootJ = tip; bestS = s; bestAttach = ap; }
                    }
                    if (rootJ < 0 || minGap > 0.35 * skelDiag) continue;
                    if (kTips.Count >= 2 && maxTipDist <= minGap + 0.02 * skelDiag) continue;

                    // Reject distal satellites (fingers, detached hands, twist bones) sitting right on another limb component
                    if (minGap > 0.04 * skelDiag) {
                        double minOtherD2 = double.MaxValue;
                        Vector3d rp = jPos[rootJ];
                        foreach (var okv in compBones) {
                            if (okv.Key == cand.comp || okv.Key == kv.Key) continue;
                            foreach (int ob in okv.Value) {
                                double d2 = bones[ob].DistanceSquared(rp);
                                if (d2 < minOtherD2) minOtherD2 = d2;
                            }
                        }
                        double minOtherD = Math.Sqrt(minOtherD2);
                        if (minOtherD < 0.04 * skelDiag && minOtherD < 0.35 * minGap) continue;
                    }

                    int firstB = adj[rootJ][0].b;
                    int outer = adj[rootJ][0].v;
                    int nextB = FindPrimaryNextBone(outer, firstB, adj, jPos);
                    Vector3d fDir = SafeUnit(jPos[outer] - jPos[rootJ]);
                    double chainLen = LongestPathFrom(rootJ, -1, adj, jPos);
                    Vector3d tVec = PolyTangent(cVerts, jPos, cum, bestS);
                    Vector3d lat;
                    if (minGap > 0.02 * skelDiag) {
                        Vector3d offDir = SafeUnit(jPos[rootJ] - bestAttach);
                        lat = offDir - offDir.Dot(tVec) * tVec;
                    } else {
                        lat = fDir - fDir.Dot(tVec) * tVec;
                    }
                    branches.Add(new BranchInfo {
                        Id = branches.Count,
                        Bones = new List<int>(kBones),
                        FirstBone = firstB,
                        NextBone = nextB,
                        FirstOuterJ = outer,
                        RootPt = jPos[rootJ],
                        AttachPt = bestAttach,
                        S = bestS,
                        Gap = minGap,
                        ChainLen = chainLen,
                        FirstDir = fDir,
                        LatVec = lat,
                        LatLen = lat.Length,
                        Connected = false
                    });
                }

                // Pair branches into bilateral opposite-side girdles
                var pairCands = new List<GirdleInfo>();
                double sTol = Math.Max(0.15 * Lc, 0.06 * skelDiag);
                for (int i = 0; i < branches.Count; i++) {
                    var ba = branches[i];
                    if (ba.LatLen < 1e-6 || ba.ChainLen < 0.06 * skelDiag) continue;
                    Vector3d ha = ba.LatVec / ba.LatLen;
                    for (int k = i + 1; k < branches.Count; k++) {
                        var bb = branches[k];
                        if (bb.LatLen < 1e-6 || bb.ChainLen < 0.06 * skelDiag) continue;
                        if (Math.Abs(ba.S - bb.S) > sTol) continue;
                        Vector3d hb = bb.LatVec / bb.LatLen;
                        double opp = ha.Dot(hb);
                        // Dorsal spines offset both limbs ventrally: mirror pairs across the sagittal plane
                        // satisfy opening angle >= 60 deg (opp <= 0.5), and shared ventral offset cancels in (ha - hb).
                        if (opp > 0.5) continue;
                        double lenRatio = Math.Min(ba.ChainLen, bb.ChainLen) / Math.Max(ba.ChainLen, bb.ChainLen);
                        if (lenRatio < 0.5) continue;
                        double gapRatio = 1.0;
                        if (!ba.Connected && !bb.Connected && ba.Gap > 0.02 * skelDiag && bb.Gap > 0.02 * skelDiag) {
                            gapRatio = Math.Min(ba.Gap, bb.Gap) / Math.Max(ba.Gap, bb.Gap);
                            if (gapRatio < 0.5) continue;
                        }
                        Vector3d uLat = SafeUnit(ha - hb);

                        // Check symmetric collar / hip bridge bone on both branches
                        bool bridge = IsBridgeBone(ba, uLat, cVerts, jPos, cum, blen, skelDiag, adj)
                                   && IsBridgeBone(bb, uLat, cVerts, jPos, cum, blen, skelDiag, adj);
                        Vector3d cA = bridge ? jPos[ba.FirstOuterJ] : ba.RootPt;
                        Vector3d cB = bridge ? jPos[bb.FirstOuterJ] : bb.RootPt;
                        ProjectOnPoly(cVerts, jPos, cum, cA, out double sA, out _, out _);
                        ProjectOnPoly(cVerts, jPos, cum, cB, out double sB, out _, out _);
                        double sMid = 0.5 * (sA + sB);
                        Vector3d tMid = PolyTangent(cVerts, jPos, cum, sMid);
                        Vector3d spanVec = cA - cB;
                        spanVec = spanVec - spanVec.Dot(tMid) * tMid;
                        Vector3d gAxis = spanVec.Length > 1e-6 * skelDiag ? SafeUnit(spanVec) : uLat;

                        double symScore = Math.Abs(ba.S - bb.S) / Lc + 0.5 * (1.0 + opp) + (1.0 - lenRatio) + (1.0 - gapRatio);
                        pairCands.Add(new GirdleInfo {
                            A = ba, B = bb,
                            IsBridge = bridge,
                            CornerA = cA, CornerB = cB,
                            S = sMid,
                            Width = cA.Distance(cB),
                            MeanChainLen = 0.5 * (ba.ChainLen + bb.ChainLen),
                            LatAxis = gAxis,
                            SymScore = symScore
                        });
                    }
                }
                pairCands.Sort((x, y) => {
                    int c = x.SymScore.CompareTo(y.SymScore);
                    if (c != 0) return c;
                    return CompareEndpointPair(x.CornerA, x.CornerB, y.CornerA, y.CornerB);
                });
                var usedBranch = new HashSet<int>();
                var girdles = new List<GirdleInfo>();
                foreach (var g in pairCands) {
                    if (usedBranch.Contains(g.A.Id) || usedBranch.Contains(g.B.Id)) continue;
                    usedBranch.Add(g.A.Id); usedBranch.Add(g.B.Id);
                    girdles.Add(g);
                }
                if (girdles.Count < 2) continue;

                double maxLimbLen = girdles.Max(g => g.MeanChainLen);
                var major = girdles.Where(g => g.MeanChainLen >= 0.25 * maxLimbLen).ToList();
                if (major.Count < 2) continue;

                // Pick best separated pair of major girdles with consistent coronal plane
                GirdleInfo best1 = null, best2 = null;
                double bestPairVal = -1;
                for (int i = 0; i < major.Count; i++) {
                    for (int k = i + 1; k < major.Count; k++) {
                        var g1 = major[i].S <= major[k].S ? major[i] : major[k];
                        var g2 = major[i].S <= major[k].S ? major[k] : major[i];
                        double sep = g2.S - g1.S;
                        if (sep < 0.08 * skelDiag) continue;
                        double meanW = 0.5 * (g1.Width + g2.Width);
                        if (meanW > 0 && sep < 0.30 * meanW) continue;
                        if (Math.Abs(g1.LatAxis.Dot(g2.LatAxis)) < 0.5) continue;
                        double val = (g1.MeanChainLen + g2.MeanChainLen) * sep;
                        if (val > bestPairVal) { bestPairVal = val; best1 = g1; best2 = g2; }
                    }
                }
                if (best1 == null) continue;

                // Score by geometric reach of the two main limb girdles and centrality of C (immune to hair/skirt bone subdivision)
                ProjectOnPoly(cVerts, jPos, cum, skelCenter, out _, out double centerDist, out _);
                double centrality = 1.0 / (1.0 + 4.0 * centerDist / skelDiag);
                double symBonus = 1.0 / (1.0 + 0.5 * (best1.SymScore + best2.SymScore));
                double score = (bestPairVal / (skelDiag * skelDiag)) * centrality * symBonus;
                if (score > bestScore) {
                    bestScore = score;
                    winVerts = cVerts; winBones = cBones; winCum = cum;
                    winComp = cand.comp;
                    winG1 = best1; winG2 = best2;
                }
            }

            if (winG1 == null) { reason = "no two separated limb pairs"; return false; }

            // --- Stage 5: Assign BoneGroups (trunk = 0, the 4 main limbs = 1..4) + propagate to satellite fingers/twists ---
            var groups = new int[nb]; // all 0 (trunk) by default
            var isProtectedTrunk = new bool[nb];
            foreach (int b in winBones) isProtectedTrunk[b] = true;

            var limbBranches = new List<(BranchInfo br, bool skipFirst)> {
                (winG1.A, winG1.IsBridge),
                (winG1.B, winG1.IsBridge),
                (winG2.A, winG2.IsBridge),
                (winG2.B, winG2.IsBridge),
            };
            int nextGroup = 1;
            var assignedComps = new HashSet<int> { winComp };
            foreach (var item in limbBranches) {
                int gid = nextGroup++;
                foreach (int b in item.br.Bones) {
                    if (item.skipFirst && b == item.br.FirstBone) { isProtectedTrunk[b] = true; continue; }
                    groups[b] = gid;
                    if (bJ0[b] >= 0) assignedComps.Add(compId[bJ0[b]]);
                }
            }
            // Non-tree cycle/duplicate bones whose endpoints touch a single limb group inherit that group
            for (int b = 0; b < nb; b++) {
                if (groups[b] != 0 || isProtectedTrunk[b] || bJ0[b] < 0) continue;
                int g0 = JointLimbGroup(bJ0[b], adj, groups);
                int g1 = JointLimbGroup(bJ1[b], adj, groups);
                if (g0 > 0 && (g1 == 0 || g1 == g0)) groups[b] = g0;
                else if (g1 > 0 && g0 == 0) groups[b] = g1;
            }

            // Stage 5b: Attach unassigned disconnected satellite components (detached fingers, hands, toes, twist bones)
            var trunkAnchorBones = new List<int>();
            for (int b = 0; b < nb; b++) if (isProtectedTrunk[b]) trunkAnchorBones.Add(b);
            bool changed = true;
            for (int iter = 0; iter < 6 && changed; iter++) {
                changed = false;
                foreach (var kv in compBones) {
                    if (assignedComps.Contains(kv.Key)) continue;
                    var uBones = kv.Value;
                    if (uBones.Count == 0) continue;
                    double minLimbD2 = double.MaxValue, minTrunkD2 = double.MaxValue;
                    int bestLimbG = 0;
                    foreach (int ub in uBones) {
                        for (int k = 0; k < 2; k++) {
                            Vector3d pt = k == 0 ? bones[ub].P0 : bones[ub].P1;
                            foreach (int tb in trunkAnchorBones) {
                                double d2 = bones[tb].DistanceSquared(pt);
                                if (d2 < minTrunkD2) minTrunkD2 = d2;
                            }
                            for (int lb = 0; lb < nb; lb++) {
                                if (groups[lb] <= 0) continue;
                                double d2 = bones[lb].DistanceSquared(pt);
                                if (d2 < minLimbD2) { minLimbD2 = d2; bestLimbG = groups[lb]; }
                            }
                        }
                    }
                    double minLimbD = Math.Sqrt(minLimbD2);
                    double minTrunkD = Math.Sqrt(minTrunkD2);
                    bool tightTwist = false;
                    if (uBones.Count <= 2 && bestLimbG > 0 && minLimbD <= 0.03 * skelDiag) {
                        double maxEndD2 = 0;
                        foreach (int ub in uBones) {
                            for (int k = 0; k < 2; k++) {
                                Vector3d pt = k == 0 ? bones[ub].P0 : bones[ub].P1;
                                double bestE = double.MaxValue;
                                for (int lb = 0; lb < nb; lb++) {
                                    if (groups[lb] != bestLimbG) continue;
                                    double d2 = bones[lb].DistanceSquared(pt);
                                    if (d2 < bestE) bestE = d2;
                                }
                                if (bestE > maxEndD2) maxEndD2 = bestE;
                            }
                        }
                        if (Math.Sqrt(maxEndD2) <= 0.035 * skelDiag && minLimbD < minTrunkD) tightTwist = true;
                    }
                    if (bestLimbG > 0 && ((minLimbD <= 0.07 * skelDiag && minLimbD < 0.55 * minTrunkD) || tightTwist)) {
                        foreach (int ub in uBones) groups[ub] = bestLimbG;
                        assignedComps.Add(kv.Key);
                        changed = true;
                    }
                }
            }

            // Canonicalize non-zero group IDs by first appearance in Bones (invariant to rotations and endpoint reversal)
            var remap = new Dictionary<int, int> { [0] = 0 };
            int nextCanon = 1;
            for (int b = 0; b < nb; b++) {
                int g = groups[b];
                if (!remap.TryGetValue(g, out int cg)) { cg = nextCanon++; remap[g] = cg; }
                groups[b] = cg;
            }
            derivedGroups = groups;

            // --- Stage 6: Build trunk-width BoneAreas with tail/neck fringe snap ---
            var areaIndexList = new List<int>();
            if (winG1.Width >= 0.02 * skelDiag && winG2.Width >= 0.02 * skelDiag) {
                Vector3d l1 = winG1.CornerA, r1 = winG1.CornerB;
                Vector3d l2 = winG2.CornerA, r2 = winG2.CornerB;
                Vector3d m1 = 0.5 * (l1 + r1), m2 = 0.5 * (l2 + r2);
                if ((l1 - m1).Dot(l2 - m2) < 0) { var tmp = l2; l2 = r2; r2 = tmp; }

                double s1 = winG1.S, s2 = winG2.S;
                double span = s2 - s1;
                var spans = new List<(int boneIdx, double a, double b)>();
                for (int i = 0; i < winBones.Count; i++) {
                    double a = Math.Max(winCum[i], s1);
                    double b = Math.Min(winCum[i + 1], s2);
                    double ov = b - a;
                    if (ov <= 1e-6 * span) continue;
                    double segL = winCum[i + 1] - winCum[i];
                    // Drop tiny fringe overhangs so a hip/collar bridge does not spill onto a tail base or neck bone
                    if (ov < 0.20 * span && ov < 0.40 * segL) continue;
                    spans.Add((winBones[i], a, b));
                }
                if (spans.Count > 0) {
                    double effS1 = spans[0].a;
                    double effS2 = spans[spans.Count - 1].b;
                    double effSpan = effS2 - effS1;
                    if (effSpan > 1e-6 * skelDiag) {
                        var areas = new IReadOnlyList<Triangle3d>[nb];
                        foreach (var sp in spans) {
                            double t0 = (sp.a - effS1) / effSpan;
                            double t1 = (sp.b - effS1) / effSpan;
                            Vector3d pA = Vector3d.Lerp(l1, l2, t0);
                            Vector3d pB = Vector3d.Lerp(r1, r2, t0);
                            Vector3d pD = Vector3d.Lerp(l1, l2, t1);
                            Vector3d pC = Vector3d.Lerp(r1, r2, t1);
                            // Symmetric 4-triangle centroid fan avoids diagonal-choice bias under reversal or mirror ordering
                            Vector3d pM = 0.25 * (pA + pB + pC + pD);
                            areas[sp.boneIdx] = new[] {
                                new Triangle3d(pM, pA, pB),
                                new Triangle3d(pM, pB, pC),
                                new Triangle3d(pM, pC, pD),
                                new Triangle3d(pM, pD, pA)
                            };
                            areaIndexList.Add(sp.boneIdx);
                        }
                        // Duplicate spine bones sharing the same welded joint pair receive the same area
                        for (int b = 0; b < nb; b++) {
                            if (areas[b] == null && parallelHost[b] >= 0 && areas[parallelHost[b]] != null) {
                                areas[b] = areas[parallelHost[b]];
                                areaIndexList.Add(b);
                            }
                        }
                        if (areaIndexList.Count > 0) {
                            areaIndexList.Sort();
                            derivedAreas = areas;
                        }
                    }
                }
            }
            areaIndices = areaIndexList.ToArray();
            return true;
        }

        static Vector3d SafeUnit(Vector3d v)
        {
            double maxAbs = v.MaxAbs;
            if (!(maxAbs > 0) || double.IsInfinity(maxAbs)) return Vector3d.Zero;
            Vector3d s = v / maxAbs;
            double len = s.Length;
            return len > 0 ? s / len : Vector3d.Zero;
        }

        static Vector3d MeanSorted(List<Vector3d> pts)
        {
            if (pts.Count == 1) return pts[0];
            pts.Sort(CompareVec);
            Vector3d sum = Vector3d.Zero;
            for (int i = 0; i < pts.Count; i++) sum += pts[i];
            return sum / pts.Count;
        }

        static int CompareVec(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x); if (c != 0) return c;
            c = a.y.CompareTo(b.y); if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }

        static int CompareEndpointPair(Vector3d a0, Vector3d a1, Vector3d b0, Vector3d b1)
        {
            if (CompareVec(a0, a1) > 0) { var tmp = a0; a0 = a1; a1 = tmp; }
            if (CompareVec(b0, b1) > 0) { var tmp = b0; b0 = b1; b1 = tmp; }
            int c = CompareVec(a0, b0);
            return c != 0 ? c : CompareVec(a1, b1);
        }

        static int JointLimbGroup(int j, List<(int v, int b)>[] adj, int[] groups)
        {
            int found = 0;
            foreach (var e in adj[j]) {
                int g = groups[e.b];
                if (g > 0) {
                    if (found == 0) found = g;
                    else if (found != g) return 0;
                }
            }
            return found;
        }

        static bool IsBridgeBone(
            BranchInfo br, Vector3d uLat,
            List<int> cVerts, Vector3d[] jPos, double[] cum, double[] blen, double skelDiag,
            List<(int v, int b)>[] adj)
        {
            if (br.NextBone < 0) return false;
            int remBones = br.Bones.Count - 1;
            if (remBones < 2) return false;
            double len0 = blen[br.FirstBone];
            double len1 = blen[br.NextBone];
            if (!(len0 > 0 && len1 > 0)) return false;
            if (br.Gap > 0.08 * skelDiag) return false;
            Vector3d pOut = jPos[br.FirstOuterJ];
            ProjectOnPoly(cVerts, jPos, cum, pOut, out _, out double dOut, out _);
            if (dOut <= br.Gap + 0.5 * len0) return false;
            if (Math.Abs(br.FirstDir.Dot(uLat)) <= 0.65) return false;
            int nextOuter = -1;
            foreach (var e in adj[br.FirstOuterJ]) if (e.b == br.NextBone) { nextOuter = e.v; break; }
            if (nextOuter < 0) return false;
            Vector3d dir1 = SafeUnit(jPos[nextOuter] - pOut);
            double bendDot = br.FirstDir.Dot(dir1);
            // Bent bridge (hip bridge, quadruped collar, A-pose or chest-anchored clavicle)
            if (bendDot < 0.94) {
                if (len0 < 0.95 * len1 && len0 < 0.35 * br.ChainLen) return true;
                // Broad-shouldered 4+ bone limb (collar -> upper arm -> forearm -> hand) with clear shoulder bend
                if (remBones >= 3 && bendDot < 0.92 && len0 < 0.45 * br.ChainLen) return true;
            }
            // Straight T-pose short clavicle: starts near spine, shorter than upper arm, >= 3 limb bones beyond it
            return br.Gap <= 0.06 * skelDiag && len0 < 0.75 * len1 && len0 < 0.35 * br.ChainLen && remBones >= 3;
        }

        static List<(int v, int b)>[] BuildAdj(int nj, int nb, int[] bJ0, int[] bJ1)
        {
            var adj = new List<(int v, int b)>[nj];
            for (int j = 0; j < nj; j++) adj[j] = new List<(int v, int b)>();
            for (int b = 0; b < nb; b++) {
                if (bJ0[b] < 0 || bJ0[b] == bJ1[b]) continue;
                adj[bJ0[b]].Add((bJ1[b], b));
                adj[bJ1[b]].Add((bJ0[b], b));
            }
            return adj;
        }

        static List<(int v, int b)>[] BuildAdjFiltered(int nj, int nb, int[] bJ0, int[] bJ1, bool[] keep)
        {
            var adj = new List<(int v, int b)>[nj];
            for (int j = 0; j < nj; j++) adj[j] = new List<(int v, int b)>();
            for (int b = 0; b < nb; b++) {
                if (!keep[b] || bJ0[b] < 0 || bJ0[b] == bJ1[b]) continue;
                adj[bJ0[b]].Add((bJ1[b], b));
                adj[bJ1[b]].Add((bJ0[b], b));
            }
            return adj;
        }

        static int FarthestVertex(int start, List<(int v, int b)>[] adj, Vector3d[] jPos)
        {
            var dist = new Dictionary<int, double> { [start] = 0 };
            var stack = new Stack<int>();
            stack.Push(start);
            int bestV = start;
            double bestD = 0;
            while (stack.Count > 0) {
                int u = stack.Pop();
                double du = dist[u];
                if (du > bestD || (du == bestD && CompareVec(jPos[u], jPos[bestV]) < 0)) { bestD = du; bestV = u; }
                foreach (var e in adj[u]) {
                    if (dist.ContainsKey(e.v)) continue;
                    dist[e.v] = du + jPos[u].Distance(jPos[e.v]);
                    stack.Push(e.v);
                }
            }
            return bestV;
        }

        static int[] FindJointComps(int nj, List<(int v, int b)>[] adj)
        {
            var cid = new int[nj];
            for (int j = 0; j < nj; j++) cid[j] = -1;
            int next = 0;
            var q = new Queue<int>();
            for (int j = 0; j < nj; j++) {
                if (cid[j] >= 0) continue;
                cid[j] = next;
                q.Enqueue(j);
                while (q.Count > 0) {
                    int u = q.Dequeue();
                    foreach (var e in adj[u]) if (cid[e.v] < 0) { cid[e.v] = next; q.Enqueue(e.v); }
                }
                next++;
            }
            return cid;
        }

        static (List<int> verts, List<int> pathBones) TreePath(int start, int goal, List<(int v, int b)>[] adj)
        {
            var prevV = new Dictionary<int, int> { [start] = -1 };
            var prevB = new Dictionary<int, int> { [start] = -1 };
            var q = new Queue<int>();
            q.Enqueue(start);
            while (q.Count > 0) {
                int u = q.Dequeue();
                if (u == goal) break;
                foreach (var e in adj[u]) {
                    if (prevV.ContainsKey(e.v)) continue;
                    prevV[e.v] = u; prevB[e.v] = e.b;
                    q.Enqueue(e.v);
                }
            }
            var verts = new List<int>();
            var bones = new List<int>();
            if (!prevV.ContainsKey(goal)) return (verts, bones);
            for (int cur = goal; cur != -1; cur = prevV[cur]) {
                verts.Add(cur);
                if (prevB[cur] >= 0) bones.Add(prevB[cur]);
            }
            verts.Reverse();
            bones.Reverse();
            return (verts, bones);
        }

        static (List<int> verts, List<int> pathBones) ExtendAxially(
            List<int> verts, List<int> bones, List<(int v, int b)>[] adj, Vector3d[] jPos)
        {
            var vList = new List<int>(verts);
            var bList = new List<int>(bones);
            var used = new HashSet<int>(vList);
            ExtendOneEnd(vList, bList, used, adj, jPos);
            vList.Reverse(); bList.Reverse();
            ExtendOneEnd(vList, bList, used, adj, jPos);
            vList.Reverse(); bList.Reverse();
            return (vList, bList);
        }

        static void ExtendOneEnd(List<int> vList, List<int> bList, HashSet<int> used, List<(int v, int b)>[] adj, Vector3d[] jPos)
        {
            while (vList.Count >= 2) {
                int tip = vList[vList.Count - 1];
                int prev = vList[vList.Count - 2];
                Vector3d outDir = SafeUnit(jPos[tip] - jPos[prev]);
                var nexts = adj[tip].Where(e => !used.Contains(e.v)).ToList();
                if (nexts.Count == 0) break;
                if (nexts.Count == 1) {
                    vList.Add(nexts[0].v); bList.Add(nexts[0].b); used.Add(nexts[0].v);
                    continue;
                }
                int bestIdx = -1;
                double bestDot = 0.5, secondDot = -1;
                for (int i = 0; i < nexts.Count; i++) {
                    double dot = SafeUnit(jPos[nexts[i].v] - jPos[tip]).Dot(outDir);
                    if (dot > bestDot) { secondDot = bestDot; bestDot = dot; bestIdx = i; }
                    else if (dot > secondDot) secondDot = dot;
                }
                if (bestIdx >= 0 && bestDot - secondDot > 0.25) {
                    vList.Add(nexts[bestIdx].v); bList.Add(nexts[bestIdx].b); used.Add(nexts[bestIdx].v);
                } else break;
            }
        }

        static List<int> CollectSubtree(int root, int firstBone, HashSet<int> blockedVerts, List<(int v, int b)>[] adj, Vector3d[] jPos, out double longestLen)
        {
            var outBones = new List<int>();
            int firstV = -1;
            foreach (var e in adj[root]) if (e.b == firstBone) { firstV = e.v; break; }
            if (firstV < 0 || blockedVerts.Contains(firstV)) { longestLen = 0; return outBones; }
            outBones.Add(firstBone);
            var visited = new HashSet<int>(blockedVerts) { root, firstV };
            var stack = new Stack<(int v, double dist)>();
            double d0 = jPos[root].Distance(jPos[firstV]);
            longestLen = d0;
            stack.Push((firstV, d0));
            while (stack.Count > 0) {
                var cur = stack.Pop();
                if (cur.dist > longestLen) longestLen = cur.dist;
                foreach (var e in adj[cur.v]) {
                    if (visited.Contains(e.v)) continue;
                    visited.Add(e.v);
                    outBones.Add(e.b);
                    stack.Push((e.v, cur.dist + jPos[cur.v].Distance(jPos[e.v])));
                }
            }
            return outBones;
        }

        static double LongestPathFrom(int u, int parent, List<(int v, int b)>[] adj, Vector3d[] jPos)
        {
            double best = 0;
            foreach (var e in adj[u]) {
                if (e.v == parent) continue;
                double d = jPos[u].Distance(jPos[e.v]) + LongestPathFrom(e.v, u, adj, jPos);
                if (d > best) best = d;
            }
            return best;
        }

        static int FindPrimaryNextBone(int joint, int incomingBone, List<(int v, int b)>[] adj, Vector3d[] jPos)
        {
            int bestBone = -1;
            double bestLen = -1;
            foreach (var e in adj[joint]) {
                if (e.b == incomingBone) continue;
                double len = jPos[joint].Distance(jPos[e.v]) + LongestPathFrom(e.v, joint, adj, jPos);
                if (len > bestLen) { bestLen = len; bestBone = e.b; }
            }
            return bestBone;
        }

        static void ProjectOnPoly(List<int> verts, Vector3d[] jPos, double[] cum, Vector3d p, out double bestS, out double bestDist, out Vector3d bestPt)
        {
            bestDist = double.MaxValue; bestS = 0; bestPt = jPos[verts[0]];
            for (int i = 0; i < verts.Count - 1; i++) {
                Vector3d a = jPos[verts[i]], b = jPos[verts[i + 1]];
                Vector3d ab = b - a;
                double l2 = ab.LengthSquared;
                double t = l2 > 0 ? MathUtil.Clamp((p - a).Dot(ab) / l2, 0.0, 1.0) : 0.0;
                Vector3d q = a + t * ab;
                double d = p.Distance(q);
                if (d < bestDist) {
                    bestDist = d;
                    bestS = cum[i] + t * Math.Sqrt(l2);
                    bestPt = q;
                }
            }
        }

        static Vector3d PolyTangent(List<int> verts, Vector3d[] jPos, double[] cum, double s)
        {
            int seg = 0;
            for (int i = 0; i < verts.Count - 1; i++) {
                seg = i;
                if (s <= cum[i + 1]) break;
            }
            return SafeUnit(jPos[verts[seg + 1]] - jPos[verts[seg]]);
        }
    }
}
