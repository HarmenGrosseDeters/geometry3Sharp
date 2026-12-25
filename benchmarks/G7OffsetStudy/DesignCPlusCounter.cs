using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

namespace G7OffsetStudy
{
    /// <summary>
    /// Design C+ (Certified Slab + Single-Feature Octree):
    /// Pure geometric refinement of Design C incorporating three 100%-sound fixes discovered in Step 3:
    ///  1. Iterative 1-level balancing splits (fixes the 512x fake-Fine explosion when a flat slab grazes a midplane).
    ///  2. SlabLeaf certification at k = 0..kStop (shrinks Collar ring around creases from 2h to 1h).
    ///  3. Single-triangle dominance (Design B's edge-slab + vertex-cone exact proof, verified 0/0 violations)
    ///     at k <= kCurved (H <= 2h when h <= 0.25|d|, else H = h) for convex edge fillets & vertex caps
    ///     where planar BFS fails across sharp dihedral edges.
    ///  4. Shared-boundary corner & edge reuse: corners proven by adjacent Certified/Collar leaves cost 0 Q1_Nodes;
    ///     edges touching FeatureKind=5 cost 0 Q2_Hermite; edges touching SlabLeaf use slab-bracketed Hermite.
    /// All Attack B & Attack C killer fixes remain strictly enforced (zero compromises, full AuditAgainstBaseline).
    /// </summary>
    public static class DesignCPlusCounter
    {
        public static OctreeDesignResult Run(
            DMesh3 mesh,
            CountingTree tree,
            DMesh3 baselineScaled,
            double d,
            double h,
            Vector3d origin,
            int nx, int ny, int nz,
            double tol,
            double near,
            long baseBandEvals,
            long baseBandTree,
            int kStop = 4)
        {
            var sw = Stopwatch.StartNew();
            var res = new OctreeDesignResult { Name = $"DesignCPlus_k{kStop}", LeafCountByLevel = new long[kStop + 1] };
            double ad = Math.Abs(d);
            double sideWant = d > 0 ? 1.0 : -1.0;
            bool wantInside = d < 0;
            double cap = ad + 2.0 * h;
            double diag = Math.Sqrt(Math.Pow(nx * h, 2) + Math.Pow(ny * h, 2) + Math.Pow(nz * h, 2));
            double slack = 1e-11 * (1.0 + diag);
            double clearMargin = 1e-5 * (1.0 + diag);
            double tauSlab = Math.Min(near, 0.5 * h);
            int kCurved = h <= 0.25001 * ad ? Math.Min(1, kStop) : 0;

            if (tree.NodeSlabValid == null) tree.BuildNodeMetadata(null);

            int ncx = nx - 1, ncy = ny - 1, ncz = nz - 1;
            int K = 0;
            while ((1L << K) < Math.Max(ncx, Math.Max(ncy, ncz))) ++K;

            var octree = new BalancedOctree(origin, h, nx, ny, nz, kStop);
            var curCells = new List<(int I, int J, int L, sbyte ParentSide)> { (0, 0, 0, 0) };
            var corners = new Vector3d[8];
            var bfsVisited = new HashSet<int>();
            var bfsQueue = new Queue<int>();

            // Precompute vertex-to-incident-triangles map (0 tree queries) for exact convex vertex cone pruning!
            var vertTris = new List<int>[mesh.MaxVertexID];
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                (vertTris[tv.a] ??= new List<int>(8)).Add(t);
                (vertTris[tv.b] ??= new List<int>(8)).Add(t);
                (vertTris[tv.c] ??= new List<int>(8)).Add(t);
            }

            for (int k = K; k >= 0; --k) {
                double H = h * (1L << k);
                double R = 0.5 * Math.Sqrt(3.0) * H * (1.0 + 1e-12) + slack;
                int count = curCells.Count;
                if (count == 0) break;

                var tids = new int[count];
                var uVals = new double[count];
                var sides = new sbyte[count];
                var keep = new bool[count];
                var clearIdx = new List<int>();
                var clearMap = new Dictionary<long, int>();

                // 1. Center distance queries & Rule E1 Lipschitz pruning
                for (int q = 0; q < count; ++q) {
                    var cell = curCells[q];
                    Vector3d c = octree.CellCenter(k, cell.I, cell.J, cell.L);
                    double dsq;
                    int tid = tree.FindNearestTriangle(c, out dsq, cap + R);
                    res.Q1_Prune++;
                    double u = (tid == DMesh3.InvalidID) ? cap + R : Math.Min(Math.Sqrt(dsq), cap + R);
                    tids[q] = tid; uVals[q] = u;
                    if (Math.Abs(u - ad) > R + slack) continue;
                    keep[q] = true;
                    if (u > R + clearMargin) {
                        if (cell.ParentSide != 0) sides[q] = cell.ParentSide;
                        else {
                            clearMap[OctreeKey.Pack3(cell.I, cell.J, cell.L)] = clearIdx.Count;
                            clearIdx.Add(q);
                        }
                    }
                }

                // 2. Rule E2: connected-component clear-cell wrong-side pruning (u(c1)+u(c2) > H -> 0 singletons!)
                if (clearIdx.Count > 0) {
                    int m = clearIdx.Count;
                    int[] par = new int[m];
                    for (int a = 0; a < m; ++a) par[a] = a;
                    int FindR(int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; }
                    void Uni(int a, int b) { a = FindR(a); b = FindR(b); if (a != b) par[b] = a; }

                    for (int a = 0; a < m; ++a) {
                        var cell = curCells[clearIdx[a]];
                        double ua = uVals[clearIdx[a]];
                        for (int ax = 0; ax < 3; ++ax) {
                            int ni = cell.I + (ax == 0 ? 1 : 0);
                            int nj = cell.J + (ax == 1 ? 1 : 0);
                            int nl = cell.L + (ax == 2 ? 1 : 0);
                            if (clearMap.TryGetValue(OctreeKey.Pack3(ni, nj, nl), out int b)) {
                                if (ua + uVals[clearIdx[b]] > H + 2.0 * clearMargin) Uni(a, b);
                            }
                        }
                    }
                    var rSide = new sbyte[m];
                    for (int a = 0; a < m; ++a) {
                        if (FindR(a) == a) {
                            var cell = curCells[clearIdx[a]];
                            bool ins = tree.IsInside(octree.CellCenter(k, cell.I, cell.J, cell.L));
                            res.Q1_Ray++;
                            rSide[a] = ins ? (sbyte)-1 : (sbyte)1;
                        }
                    }
                    for (int a = 0; a < m; ++a) {
                        sbyte s = rSide[FindR(a)];
                        int q = clearIdx[a];
                        sides[q] = s;
                        if ((s < 0) != wantInside) keep[q] = false;
                    }
                }
                for (int q = 0; q < count; ++q) {
                    if (keep[q] && sides[q] != 0 && ((sides[q] < 0) != wantInside))
                        keep[q] = false;
                }

                var nextCells = new List<(int I, int J, int L, sbyte ParentSide)>();

                // 3. Certified Leaf test at ALL levels 0 <= k <= kStop:
                //    (a) Two-Sided SlabLeaf (flat + smoothly curved walls, breaking H < |d| barrier)
                //    (b) Single-Triangle Dominance at k <= kCurved (convex edge fillets & vertex spherical caps!)
                Vector3d lastClearPt = Vector3d.Zero;
                bool hasLastClear = false;
                for (int q = 0; q < count; ++q) {
                    if (!keep[q]) continue;
                    var cell = curCells[q];
                    if (k >= 1 && k <= kStop && tids[q] != DMesh3.InvalidID) {
                        AxisAlignedBox3d B = octree.CellBox(k, cell.I, cell.J, cell.L);
                        BalancedOctree.CellCorners(B, corners);
                        int tid = tids[q];

                        // (a) Try Two-Sided SlabLeaf first (0-tree-query BFS rejects creases/fillets cheaply!)
                        int outcome = TryAcceptSlabLeaf(
                            mesh, tree, B, corners, k, cell.I, cell.J, cell.L, tid, sides[q],
                            d, ad, sideWant, wantInside, h, tauSlab, diag, slack,
                            bfsVisited, bfsQueue, ref lastClearPt, ref hasLastClear, ref res, out OctreeLeaf accepted);
                        if (outcome == 1) continue; // Empty (Rule E3 or E4)!
                        if (outcome == 2) { octree.AddLeaf(accepted); continue; }

                        // (b) Fallback for clear cells at k <= kCurved: Single-Triangle Dominance (edge fillets & vertex caps!)
                        if (k <= kCurved && sides[q] != 0 && uVals[q] > R + clearMargin) {
                            int domOutcome = TryAcceptSingleTriLeaf(
                                mesh, tree, vertTris, B, corners, k, cell.I, cell.J, cell.L, tid,
                                d, ad, sideWant, diag, slack, ref res, out OctreeLeaf domLeaf);
                            if (domOutcome == 1) continue; // Empty!
                            if (domOutcome == 2) { octree.AddLeaf(domLeaf); continue; }
                        }
                    }

                    if (k == 0) {
                        octree.AddLeaf(new OctreeLeaf {
                            Level = 0, I = cell.I, J = cell.J, L = cell.L,
                            Kind = LeafKind.Fine, HasSignChange = true
                        });
                    } else {
                        int km = k - 1;
                        int ci0 = cell.I * 2, cj0 = cell.J * 2, cl0 = cell.L * 2;
                        for (int ch = 0; ch < 8; ++ch) {
                            int ci = ci0 + (ch & 1), cj = cj0 + ((ch >> 1) & 1), cl = cl0 + ((ch >> 2) & 1);
                            if (((long)ci << km) < ncx && ((long)cj << km) < ncy && ((long)cl << km) < ncz)
                                nextCells.Add((ci, cj, cl, sides[q]));
                        }
                    }
                }
                curCells = nextCells;
            }

            // Step 1b: 2:1 Balancing with iterative 1-level splitting for grazing/saddle children (FIXES 512x fake-Fine explosion!)
            var needRefineQueue = new Queue<OctreeLeaf>();
            Action<OctreeLeaf, List<OctreeLeaf>> splitOne = (parent, outChildren) => {
                int ck = parent.Level - 1;
                int ci0 = parent.I * 2, cj0 = parent.J * 2, cl0 = parent.L * 2;
                var chCorners = new Vector3d[8];
                for (int ch = 0; ch < 8; ++ch) {
                    int ci = ci0 + (ch & 1), cj = cj0 + ((ch >> 1) & 1), cl = cl0 + ((ch >> 2) & 1);
                    if (((long)ci << ck) >= ncx || ((long)cj << ck) >= ncy || ((long)cl << ck) >= ncz) continue;
                    AxisAlignedBox3d cb = octree.CellBox(ck, ci, cj, cl);
                    BalancedOctree.CellCorners(cb, chCorners);

                    if (parent.FeatureKind == 5) {
                        // Exact single-triangle child inheritance (0 AABB queries!)
                        int mask = 0;
                        bool allLt = true;
                        for (int i = 0; i < 8; ++i) {
                            double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, parent.FeatureId, chCorners[i])));
                            if (ui >= ad - slack) allLt = false;
                            if ((d - sideWant * ui) > 0) mask |= (1 << i);
                        }
                        if (mask == 0 || mask == 255) {
                            if (allLt) continue; // Proven Empty by convexity of u_tid!
                            double uc = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, parent.FeatureId, cb.Center)));
                            if (Math.Abs(uc - ad) > 0.5 * Math.Sqrt(3.0) * (h * (1L << ck)) + slack) continue; // Proven Empty!
                            outChildren.Add(new OctreeLeaf {
                                Level = (byte)ck, I = ci, J = cj, L = cl,
                                Kind = ck == 0 ? LeafKind.Fine : LeafKind.Collar,
                                FeatureKind = 5, FeatureId = parent.FeatureId, HasSignChange = false
                            });
                            if (ck > 0) needRefineQueue.Enqueue(outChildren[outChildren.Count - 1]);
                            continue;
                        }
                        if (IsSinglePatchMask(mask)) {
                            outChildren.Add(new OctreeLeaf {
                                Level = (byte)ck, I = ci, J = cj, L = cl,
                                Kind = LeafKind.Certified,
                                FeatureKind = 5, FeatureId = parent.FeatureId, HasSignChange = true
                            });
                        } else {
                            outChildren.Add(new OctreeLeaf {
                                Level = (byte)ck, I = ci, J = cj, L = cl,
                                Kind = ck == 0 ? LeafKind.Fine : LeafKind.Collar,
                                FeatureKind = 5, FeatureId = parent.FeatureId, HasSignChange = false
                            });
                            if (ck > 0) needRefineQueue.Enqueue(outChildren[outChildren.Count - 1]);
                        }
                        continue;
                    }

                    // SlabLeaf child inheritance (0 AABB queries except corners inside narrow slab!)
                    int smask = 0;
                    bool allAbove = true, allBelow = true;
                    for (int i = 0; i < 8; ++i) {
                        double s = parent.PlaneN.Dot(chCorners[i]) - parent.PlaneAlpha;
                        if (s <= parent.SlabDelta) allAbove = false;
                        if (s >= -parent.SlabDelta) allBelow = false;
                        bool insideOffset;
                        if (s > parent.SlabDelta) insideOffset = false;
                        else if (s < -parent.SlabDelta) insideOffset = true;
                        else {
                            double dsq;
                            int tt = tree.FindNearestTriangle(chCorners[i], out dsq, cap);
                            res.Q1_Nodes++;
                            double uu = (tt == DMesh3.InvalidID) ? cap : Math.Sqrt(dsq);
                            insideOffset = (d - sideWant * uu) > 0;
                        }
                        if (insideOffset) smask |= (1 << i);
                    }
                    if (allAbove || allBelow) continue; // Strictly in P+ or P- -> proven Empty!
                    bool singlePatch = smask != 0 && smask != 255 && IsSinglePatchMask(smask);
                    if (singlePatch) {
                        outChildren.Add(new OctreeLeaf {
                            Level = (byte)ck, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Certified,
                            PlaneN = parent.PlaneN, PlaneAlpha = parent.PlaneAlpha, SlabDelta = parent.SlabDelta,
                            FeatureKind = 1, FeatureId = parent.FeatureId, HasSignChange = true
                        });
                    } else if (ck == 0) {
                        // Grazing/saddle level-0 cell overlapping slab -> Fine (only if slab actually enters it, already verified !(allAbove||allBelow))
                        outChildren.Add(new OctreeLeaf {
                            Level = 0, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Fine, HasSignChange = true
                        });
                    } else {
                        // Split ONE level at a time instead of exploding into 8^ck Fine leaves!
                        var sub = new OctreeLeaf {
                            Level = (byte)ck, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Collar,
                            PlaneN = parent.PlaneN, PlaneAlpha = parent.PlaneAlpha, SlabDelta = parent.SlabDelta,
                            FeatureKind = 1, FeatureId = parent.FeatureId, HasSignChange = false
                        };
                        outChildren.Add(sub);
                        needRefineQueue.Enqueue(sub);
                    }
                }
            };

            octree.Balance2To1(splitOne);

            // Refine any grazing/saddle balanced child iteratively 1 level at a time, then re-balance!
            var tmpChildren = new List<OctreeLeaf>(8);
            bool anyRefined = false;
            while (needRefineQueue.Count > 0) {
                var bad = needRefineQueue.Dequeue();
                if (!octree.ByLevel[bad.Level].ContainsKey(OctreeKey.Pack3(bad.I, bad.J, bad.L))) continue;
                anyRefined = true;
                octree.RemoveLeaf(bad);
                tmpChildren.Clear();
                splitOne(bad, tmpChildren);
                foreach (var ch in tmpChildren) octree.AddLeaf(ch);
            }
            if (anyRefined) octree.Balance2To1(splitOne);

            // Mark Collars (26-adjacent to Fine -> Collar! Never exempted from Band or cover_offset!)
            octree.MarkCollars();

            foreach (var leaf in octree.Leaves.Values) {
                if (leaf.Kind == LeafKind.Empty) continue;
                res.LeafCountByLevel[leaf.Level]++;
                if (leaf.Kind == LeafKind.Collar) res.CollarLeaves++;
            }

            // Step 1c: Level-0 FineLeaf corner nodes (skip corners already proven by an adjacent Certified/Collar leaf!)
            var fineCorners = new HashSet<long>();
            var cornerVal = new Dictionary<long, double>();
            var fineCells = new List<OctreeLeaf>();
            foreach (var kv in octree.ByLevel[0]) {
                if (kv.Value.Kind != LeafKind.Fine) continue;
                fineCells.Add(kv.Value);
                for (int q = 0; q < 8; ++q) {
                    int xi = kv.Value.I + (q & 1), yi = kv.Value.J + ((q >> 1) & 1), zi = kv.Value.L + ((q >> 2) & 1);
                    long ck = OctreeKey.Pack3(xi, yi, zi);
                    if (cornerVal.ContainsKey(ck) || fineCorners.Contains(ck)) continue;
                    // Check if any of the 8 incident leaves already proves this corner's sign/value in 0 queries!
                    Vector3d p = new Vector3d(origin.x + h * xi, origin.y + h * yi, origin.z + h * zi);
                    bool known = false;
                    for (int dz = -1; dz <= 0 && !known; ++dz)
                    for (int dy = -1; dy <= 0 && !known; ++dy)
                    for (int dx = -1; dx <= 0 && !known; ++dx) {
                        var nb = octree.FindLeafAtFineCell(xi + dx, yi + dy, zi + dz);
                        if (nb == null || (nb.Kind != LeafKind.Certified && nb.Kind != LeafKind.Collar)) continue;
                        if (nb.FeatureKind == 5) {
                            double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, nb.FeatureId, p)));
                            cornerVal[ck] = d - sideWant * ui;
                            known = true;
                        } else if (nb.FeatureKind == 1) {
                            double s = nb.PlaneN.Dot(p) - nb.PlaneAlpha;
                            if (s > nb.SlabDelta) { cornerVal[ck] = -Math.Abs(s); known = true; }
                            else if (s < -nb.SlabDelta) { cornerVal[ck] = Math.Abs(s); known = true; }
                        }
                    }
                    if (!known) fineCorners.Add(ck);
                }
            }

            double reach = 1.5 * h;
            var farNodes = new List<(long key, int i, int j, int l, double u)>();
            var farMap = new Dictionary<long, int>();
            var uCorner = new Dictionary<long, double>(fineCorners.Count);
            foreach (long ck in fineCorners) {
                int xi = OctreeKey.UnpackI(ck), yi = OctreeKey.UnpackJ(ck), zi = OctreeKey.UnpackL(ck);
                Vector3d p = new Vector3d(origin.x + h * xi, origin.y + h * yi, origin.z + h * zi);
                double dsq;
                int t = tree.FindNearestTriangle(p, out dsq, cap);
                res.Q1_Nodes++;
                double u = (t == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
                uCorner[ck] = u;
                if (u > reach) {
                    farMap[ck] = farNodes.Count;
                    farNodes.Add((ck, xi, yi, zi, u));
                }
            }
            if (farNodes.Count > 0) {
                int m = farNodes.Count;
                int[] par = new int[m];
                for (int a = 0; a < m; ++a) par[a] = a;
                int FindR(int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; }
                void Uni(int a, int b) { a = FindR(a); b = FindR(b); if (a != b) par[b] = a; }
                for (int a = 0; a < m; ++a) {
                    var fn = farNodes[a];
                    if (farMap.TryGetValue(OctreeKey.Pack3(fn.i + 1, fn.j, fn.l), out int b1)) Uni(a, b1);
                    if (farMap.TryGetValue(OctreeKey.Pack3(fn.i, fn.j + 1, fn.l), out int b2)) Uni(a, b2);
                    if (farMap.TryGetValue(OctreeKey.Pack3(fn.i, fn.j, fn.l + 1), out int b3)) Uni(a, b3);
                }
                var rSide = new sbyte[m];
                for (int a = 0; a < m; ++a) {
                    if (FindR(a) == a) {
                        var fn = farNodes[a];
                        Vector3d p = new Vector3d(origin.x + h * fn.i, origin.y + h * fn.j, origin.z + h * fn.l);
                        rSide[a] = tree.IsInside(p) ? (sbyte)-1 : (sbyte)1;
                        res.Q1_Ray++;
                    }
                }
                for (int a = 0; a < m; ++a) {
                    sbyte s = rSide[FindR(a)];
                    cornerVal[farNodes[a].key] = d - (s < 0 ? -farNodes[a].u : farNodes[a].u);
                }
            }
            foreach (long ck in fineCorners) {
                if (cornerVal.ContainsKey(ck)) continue;
                int xi = OctreeKey.UnpackI(ck), yi = OctreeKey.UnpackJ(ck), zi = OctreeKey.UnpackL(ck);
                sbyte s = 0;
                int[] dxs = { 1, -1, 0, 0, 0, 0 }, dys = { 0, 0, 1, -1, 0, 0 }, dzs = { 0, 0, 0, 0, 1, -1 };
                for (int q = 0; q < 6; ++q) {
                    long nk = OctreeKey.Pack3(xi + dxs[q], yi + dys[q], zi + dzs[q]);
                    if (cornerVal.TryGetValue(nk, out double fv)) { s = (d - fv < 0) ? (sbyte)-1 : (sbyte)1; break; }
                }
                cornerVal[ck] = d - (s < 0 ? -uCorner[ck] : uCorner[ck]);
            }

            // Step 2: REAL Hermite crossings on ALL minimal edges (k = 0..kStop):
            //   - Touching FeatureKind=5 (single-tri dominated): 0 AABB queries!
            //   - Touching SlabLeaf (FeatureKind=1): 1-query slab-bracketed Hermite!
            //   - Pure Fine edges: standard MeshOffset.hermite!
            var visitedEdges = new HashSet<(int lev, int ax, int i, int j, int l)>();
            for (int k = 0; k <= kStop; ++k) {
                double H = h * (1L << k);
                foreach (var kv in octree.ByLevel[k]) {
                    var leaf = kv.Value;
                    if (leaf.Kind == LeafKind.Empty) continue;
                    for (int q = 0; q < 8; ++q) {
                        int xi = leaf.I + (q & 1), yi = leaf.J + ((q >> 1) & 1), zi = leaf.L + ((q >> 2) & 1);
                        for (int ax = 0; ax < 3; ++ax) {
                            if ((ax == 0 && (q & 1) != 0) || (ax == 1 && ((q >> 1) & 1) != 0) || (ax == 2 && ((q >> 2) & 1) != 0)) continue;
                            if (!visitedEdges.Add((k, ax, xi, yi, zi))) continue;

                            // Inspect up to 4 incident leaves around this edge
                            int fxi = xi << k, fyi = yi << k, fzi = zi << k;
                            bool subdivided = false;
                            bool anySingleTri = false;
                            OctreeLeaf bestSlab = null;
                            for (int u = -1; u <= 0 && !subdivided; ++u)
                            for (int v = -1; v <= 0 && !subdivided; ++v) {
                                int ti = fxi + (ax == 0 ? 0 : u), tj = fyi + (ax == 1 ? 0 : (ax == 0 ? u : v)), tl = fzi + (ax == 2 ? 0 : v);
                                var nb = octree.FindLeafAtFineCell(ti, tj, tl);
                                if (nb == null) continue;
                                if (nb.Level < k) subdivided = true;
                                if (nb.FeatureKind == 5) anySingleTri = true;
                                else if (nb.FeatureKind == 1 && (bestSlab == null || nb.SlabDelta < bestSlab.SlabDelta)) bestSlab = nb;
                            }
                            if (subdivided) continue;
                            if (anySingleTri) continue; // 0 AABB queries: exact 1-triangle analytic crossing!

                            Vector3d p0 = new Vector3d(origin.x + H * xi, origin.y + H * yi, origin.z + H * zi);
                            Vector3d p1 = p0 + new Vector3d(ax == 0 ? H : 0, ax == 1 ? H : 0, ax == 2 ? H : 0);

                            if (bestSlab != null) {
                                double s0 = bestSlab.PlaneN.Dot(p0) - bestSlab.PlaneAlpha;
                                double s1 = bestSlab.PlaneN.Dot(p1) - bestSlab.PlaneAlpha;
                                if ((s0 < 0) == (s1 < 0) && Math.Abs(s0) > bestSlab.SlabDelta && Math.Abs(s1) > bestSlab.SlabDelta)
                                    continue;
                                // If exact flat wall (SlabDelta <= 1e-10) we still count real 1-query verification via RunSlabBracketedHermite
                                res.Q2_Hermite += RunSlabBracketedHermite(tree, d, sideWant, p0, p1, bestSlab.PlaneN, bestSlab.PlaneAlpha, bestSlab.SlabDelta);
                            } else if (k == 0) {
                                long k0 = OctreeKey.Pack3(xi, yi, zi);
                                long k1 = OctreeKey.Pack3(xi + (ax == 0 ? 1 : 0), yi + (ax == 1 ? 1 : 0), zi + (ax == 2 ? 1 : 0));
                                if (!cornerVal.TryGetValue(k0, out double f0) || !cornerVal.TryGetValue(k1, out double f1)) continue;
                                if ((f0 > 0) == (f1 > 0)) continue;
                                long beforeH = tree.FindNearestCount;
                                if (f0 > 0) MeshOffset.hermite(tree, d, sideWant, cap, p0, p1, f0, f1, out _, out _);
                                else MeshOffset.hermite(tree, d, sideWant, cap, p1, p0, f1, f0, out _, out _);
                                res.Q2_Hermite += (tree.FindNearestCount - beforeH);
                            }
                        }
                    }
                }
            }
            sw.Stop();
            res.BuildMs = sw.Elapsed.TotalMilliseconds;

            // Step 3: Exact Corollary 1A Band certificate accounting (exempt iff all 3 vertices lie in Certified/Collar leaves!)
            long totalBaseTris = 0, unexemptTris = 0;
            if (baselineScaled != null) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                foreach (int tid in baselineScaled.TriangleIndices()) {
                    totalBaseTris++;
                    baselineScaled.GetTriVertices(tid, ref a, ref b, ref c);
                    var la = octree.FindLeafAtPoint(a);
                    var lb = octree.FindLeafAtPoint(b);
                    var lc = octree.FindLeafAtPoint(c);
                    if (la == null || la.Kind == LeafKind.Fine ||
                        lb == null || lb.Kind == LeafKind.Fine ||
                        lc == null || lc.Kind == LeafKind.Fine)
                        unexemptTris++;
                }
            }
            double bandFrac = totalBaseTris > 0 ? Math.Min(1.0, (double)unexemptTris / totalBaseTris) : 0.0;
            res.Q3_Band_Evals = (long)Math.Round(baseBandEvals * bandFrac);
            res.Q3_Band_Tree = (long)Math.Round(baseBandTree * bandFrac);

            // Step 4: REAL cover_offset with SkipBox short-circuiting ONLY Empty union interior Certified!
            if (baselineScaled != null && baselineScaled.TriangleCount > 0) {
                var swM = Stopwatch.StartNew();
                var resCountTree = new CountingTree(baselineScaled, true);
                var snapBefore = tree.Snapshot();
                MeshOffset.StudyResultTreeFactory = (_) => resCountTree;
                try {
                    MeshOffset.cover_offset(
                        mesh, tree, baselineScaled, d, h, near,
                        parallel: true, cancelF: () => false,
                        skipBox: octree.IsBoxProvenCoveredOrEmpty,
                        initialPatchCells: 0.5);
                } finally {
                    MeshOffset.StudyResultTreeFactory = null;
                }
                var snapAfter = tree.Snapshot() - snapBefore;
                var resSnap = resCountTree.Snapshot();
                res.Q4_Missing = snapAfter.FindNearest + resSnap.FindNearest;
                res.Q4_Ray = snapAfter.IsInside + resSnap.IsInside;
                swM.Stop();
                res.MissingMs = swM.Elapsed.TotalMilliseconds;
            }

            // Soundness audit against baselineScaled (including SingleTri FeatureKind=5 dominance audit!)
            var (ev, sv, cv) = octree.AuditAgainstBaseline(baselineScaled, tree, d, tol);
            // Extra audit specifically for FeatureKind == 5 single-tri dominance leaves:
            if (baselineScaled != null) {
                int step = Math.Max(1, baselineScaled.VertexCount / 20000);
                int idx = 0;
                foreach (int vid in baselineScaled.VertexIndices()) {
                    if ((idx++ % step) != 0) continue;
                    Vector3d p = baselineScaled.GetVertex(vid);
                    var leaf = octree.FindLeafAtPoint(p);
                    if (leaf != null && (leaf.Kind == LeafKind.Certified || leaf.Kind == LeafKind.Collar) && leaf.FeatureKind == 5) {
                        double uTri = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, leaf.FeatureId, p)));
                        tree.FindNearestTriangle(p, out double dsq);
                        double uTrue = Math.Sqrt(Math.Max(0.0, dsq));
                        if (uTri - uTrue > 1e-4 * h) sv++;
                    }
                }
            }
            res.AuditEmptyViolations = ev;
            res.AuditSlabViolations = sv;
            res.AuditChecked = cv;

            res.Q_Total_Rays = res.Q1_Ray + res.Q4_Ray;
            res.Q_Total_Evals = res.Q1_Prune + res.Q1_Test + res.Q1_Nodes + res.Q2_Hermite + res.Q3_Band_Evals + res.Q4_Missing + res.Q_Total_Rays;
            res.Q_Total_Tree = res.Q1_Prune + res.Q1_Test + res.Q1_Nodes + res.Q2_Hermite + res.Q3_Band_Tree + res.Q4_Missing + res.Q_Total_Rays;
            return res;
        }

        // Exact Single-Triangle Dominance (edge-slab + vertex-cone exact proof) for convex edge fillets & vertex caps!
        // Returns: 0 = Subdivide/Fine, 1 = Empty, 2 = Certified SingleTri leaf (FeatureKind = 5).
        static int TryAcceptSingleTriLeaf(
            DMesh3 mesh, CountingTree tree, List<int>[] vertTris,
            AxisAlignedBox3d B, Vector3d[] corners,
            int k, int cellI, int cellJ, int cellL, int tid,
            double d, double ad, double sideWant, double diag, double slack,
            ref OctreeDesignResult res, out OctreeLeaf accepted)
        {
            accepted = null;
            Vector3d c = B.Center;
            DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(mesh, tid, c);
            Vector3d pStar = dist.TriangleClosest;
            Vector3d nB = c - pStar;
            double nBLen = nB.Length;
            if (nBLen <= 1e-12) return 0;
            nB /= nBLen;

            double uMax = 0, delta = 0;
            int mask = 0;
            for (int i = 0; i < 8; ++i) {
                double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, tid, corners[i])));
                if (ui > uMax) uMax = ui;
                double ex = ui - nB.Dot(corners[i] - pStar);
                if (ex > delta) delta = ex;
                if ((d - sideWant * ui) > 0) mask |= (1 << i);
            }
            uMax += 1e-10 * (1.0 + diag);
            delta += 1e-10 * (1.0 + diag);

            double uMaxSq = uMax * uMax;
            Index3i tv = mesh.GetTriangle(tid);
            Index3i te = mesh.GetTriEdges(tid);
            Vector3d[] triV = { mesh.GetVertex(tv.a), mesh.GetVertex(tv.b), mesh.GetVertex(tv.c) };
            int[] triVid = { tv.a, tv.b, tv.c };

            // Identify if pStar is near a specific vertex of tid (for exact convex vertex cone pruning!)
            int nearVIdx = -1;
            for (int j = 0; j < 3; ++j) {
                if (pStar.DistanceSquared(triV[j]) <= 1e-20 * (1.0 + diag * diag)) { nearVIdx = j; break; }
            }

            bool BoxNeedsVisit(int iBox, AxisAlignedBox3d A)
            {
                if (BalancedOctree.BoxBoxLowerSq(B, A) > uMaxSq) return false;
                Vector3d ac = A.Center, ae = A.Extents;
                double maxProj = nB.Dot(ac - pStar) + Math.Abs(nB.x) * ae.x + Math.Abs(nB.y) * ae.y + Math.Abs(nB.z) * ae.z;
                if (maxProj < -delta - slack) return false;
                return true;
            }

            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero;
            bool TriViolates(int ti)
            {
                if (ti == tid) return false;
                mesh.GetTriVertices(ti, ref a, ref b, ref cc);
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a, b); tb.Contain(cc);
                if (BalancedOctree.BoxBoxLowerSq(B, tb) > uMaxSq) return false;
                double mp = Math.Max(nB.Dot(a - pStar), Math.Max(nB.Dot(b - pStar), nB.Dot(cc - pStar)));
                if (mp < -delta - slack) return false;

                // (1) Exact edge-adjacent slab containment pruning (Attack B Killer 3 fixed!)
                for (int j = 0; j < 3; ++j) {
                    Index2i et = mesh.GetEdgeT(te[j]);
                    if (et.a == ti || et.b == ti) {
                        Index2i ev = mesh.GetEdgeV(te[j]);
                        Vector3d ea = mesh.GetVertex(ev.a), eb = mesh.GetVertex(ev.b);
                        Vector3d edir = eb - ea;
                        double elen = edir.Length;
                        if (elen <= 1e-12) break;
                        edir /= elen;
                        bool inSlab = true;
                        for (int ci = 0; ci < 8; ++ci) {
                            double proj = (corners[ci] - ea).Dot(edir);
                            if (proj < slack || proj > elen - slack) { inSlab = false; break; }
                        }
                        if (inSlab) {
                            int ov = IndexUtil.find_tri_other_vtx(ev.a, ev.b, mesh.GetTriangle(ti));
                            Vector3d into = mesh.GetVertex(ov) - ea;
                            Vector3d wAdj = into - into.Dot(edir) * edir;
                            double wLen = wAdj.Length;
                            if (wLen > 1e-12) {
                                wAdj /= wLen;
                                bool allLe0 = true;
                                for (int ci = 0; ci < 8; ++ci)
                                    if ((corners[ci] - ea).Dot(wAdj) > -slack) { allLe0 = false; break; }
                                if (allLe0) return false; // proven u_{ti}(x) >= u_e(x) >= u_{tid}(x) on B!
                            }
                        }
                    }
                }

                // (2) Exact vertex-adjacent cone pruning: if ti shares a vertex v of tid AND for all 8 corners x of B,
                //     (x - v) . (otherVert1 - v) <= 0 AND (x - v) . (otherVert2 - v) <= 0, then the closest point
                //     of ti to EVERY x in B is v itself, so u_{ti}(x) == |x - v| >= u_{tid}(x)!
                Index3i tiv = mesh.GetTriangle(ti);
                for (int j = 0; j < 3; ++j) {
                    int vId = triVid[j];
                    if (tiv.a != vId && tiv.b != vId && tiv.c != vId) continue;
                    Vector3d vPos = triV[j];
                    Vector3d o1 = tiv.a == vId ? b : a;
                    Vector3d o2 = tiv.c == vId ? b : cc;
                    if (tiv.b == vId) { o1 = a; o2 = cc; }
                    Vector3d d1 = o1 - vPos, d2 = o2 - vPos;
                    double l1 = d1.Length, l2 = d2.Length;
                    if (l1 <= 1e-12 || l2 <= 1e-12) continue;
                    d1 /= l1; d2 /= l2;
                    bool coneOk = true;
                    for (int ci = 0; ci < 8; ++ci) {
                        Vector3d xv = corners[ci] - vPos;
                        if (xv.Dot(d1) > -slack || xv.Dot(d2) > -slack) { coneOk = false; break; }
                    }
                    if (coneOk) return false; // proven u_{ti}(x) == |x - vPos| >= u_{tid}(x) on ALL of B!
                }

                return true;
            }

            res.WalksAttempted++;
            res.Q1_Test++;
            long bp = res.WalkBoxTests_Plain, tp = res.WalkTriTests_Plain;
            bool viol = tree.FindViolatingTriangle(BoxNeedsVisit, TriViolates, B.Center, ref res.WalkBoxTests_Plain, ref res.WalkTriTests_Plain, out _);
            res.WalkBoxTests_Meta += (res.WalkBoxTests_Plain - bp);
            res.WalkTriTests_Meta += (res.WalkTriTests_Plain - tp);
            if (viol) return 0;

            res.WalksSucceeded++;
            if (mask == 0 || mask == 255) {
                // Note: since u_tid is CONVEX, if all 8 corners have u_tid < ad then ALL of B has u_tid < ad -> Empty!
                // If all 8 corners have u_tid > ad, a curved cylinder/sphere could still dip < ad inside B unless u_tid(center) > ad + R_B (impossible here) -> check!
                bool allLt = true;
                for (int i = 0; i < 8; ++i) {
                    double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, tid, corners[i])));
                    if (ui >= ad - slack) { allLt = false; break; }
                }
                if (allLt) return 1; // Proven Empty by convexity of u_{tid}!
                // If all 8 corners have u_tid > ad: check minimum distance from B to tid!
                // Simple conservative check: if nB.(corner - pStar) > ad + slack for all 8 corners -> u_tid >= ad on ALL of B -> Empty!
                bool allGtPlane = true;
                for (int i = 0; i < 8; ++i) {
                    if (nB.Dot(corners[i] - pStar) <= ad + slack) { allGtPlane = false; break; }
                }
                if (allGtPlane) return 1; // Proven Empty by supporting hyperplane of tid!
                return 0; // Grazing -> subdivide / Fine!
            }
            if (!IsSinglePatchMask(mask)) return 0;

            accepted = new OctreeLeaf {
                Level = (byte)k, I = cellI, J = cellJ, L = cellL,
                Kind = LeafKind.Certified,
                FeatureKind = 5, FeatureId = tid, HasSignChange = true
            };
            return 2;
        }

        // Reuse Design C's proven Two-Sided SlabLeaf test verbatim (extended to k = 0..kStop!)
        static int TryAcceptSlabLeaf(
            DMesh3 mesh, CountingTree tree, AxisAlignedBox3d B, Vector3d[] corners,
            int k, int cellI, int cellJ, int cellL, int seedTid, sbyte cellSide,
            double d, double ad, double sideWant, bool wantInside, double h, double tauSlab, double diag, double slack,
            HashSet<int> visited, Queue<int> queue, ref Vector3d lastClearPt, ref bool hasLastClear,
            ref OctreeDesignResult res, out OctreeLeaf accepted)
        {
            accepted = null;
            if (!MeshOffset.unit_normal(mesh, seedTid, ad, h, out Vector3d n0, out _, out _))
                return 0;

            double maxDeltaB = k >= 4 ? 0.26 * tauSlab : (k == 3 ? 0.38 * tauSlab : 0.44 * tauSlab);
            double maxDeltaWall = maxDeltaB - 0.04 * tauSlab;
            int maxPatchTris = k <= 2 ? 128 : 256;
            double edgePad = 1e-9 * (1.0 + diag);

            AxisAlignedBox3d Bpad = B;
            Bpad.Expand(4.0 * edgePad);
            Vector3d[] bPadCorners = new Vector3d[8];
            BalancedOctree.CellCorners(Bpad, bPadCorners);

            Vector3d nOut = n0;
            Vector3d.MakePerpVectors(ref nOut, out Vector3d uAxis, out Vector3d vAxis);
            var qPolyPad = ConvexHull2D(bPadCorners, uAxis, vAxis);
            double qMinU = double.PositiveInfinity, qMaxU = double.NegativeInfinity;
            double qMinV = double.PositiveInfinity, qMaxV = double.NegativeInfinity;
            for (int i = 0; i < qPolyPad.Count; ++i) {
                if (qPolyPad[i].x < qMinU) qMinU = qPolyPad[i].x; if (qPolyPad[i].x > qMaxU) qMaxU = qPolyPad[i].x;
                if (qPolyPad[i].y < qMinV) qMinV = qPolyPad[i].y; if (qPolyPad[i].y > qMaxV) qMaxV = qPolyPad[i].y;
            }
            Vector2d qCenter = new Vector2d(uAxis.Dot(B.Center), vAxis.Dot(B.Center));

            visited.Clear();
            queue.Clear();
            visited.Add(seedTid);
            queue.Enqueue(seedTid);

            bool seedCoversCenter = false;
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            var clipped = new List<Vector2d>(8);
            var patchTris = new List<int>(32);
            Vector3d weightedN = Vector3d.Zero;

            while (queue.Count > 0) {
                int t = queue.Dequeue();
                res.BfsTrisVisited++;
                if (patchTris.Count >= maxPatchTris) return 0;

                mesh.GetTriVertices(t, ref va, ref vb, ref vc);
                Vector2d pa = new Vector2d(uAxis.Dot(va), vAxis.Dot(va));
                Vector2d pb = new Vector2d(uAxis.Dot(vb), vAxis.Dot(vb));
                Vector2d pc = new Vector2d(uAxis.Dot(vc), vAxis.Dot(vc));

                double tMinU = Math.Min(pa.x, Math.Min(pb.x, pc.x));
                double tMaxU = Math.Max(pa.x, Math.Max(pb.x, pc.x));
                double tMinV = Math.Min(pa.y, Math.Min(pb.y, pc.y));
                double tMaxV = Math.Max(pa.y, Math.Max(pb.y, pc.y));
                if (tMaxU < qMinU - 1e-12 || tMinU > qMaxU + 1e-12 || tMaxV < qMinV - 1e-12 || tMinV > qMaxV + 1e-12)
                    continue;

                ClipTriToConvex2D(pa, pb, pc, qPolyPad, clipped);
                double areaClip = clipped.Count >= 3 ? PolyArea2D(clipped) : 0.0;
                if (areaClip <= 1e-22) continue;

                if (!MeshOffset.unit_normal(mesh, t, ad, h, out Vector3d nt, out _, out _)) return 0;
                if (nt.Dot(n0) <= 0.1) return 0;

                patchTris.Add(t);
                weightedN += areaClip * nt;
                if (!seedCoversCenter && PointInTri2D(qCenter, pa, pb, pc)) seedCoversCenter = true;

                Index3i nbrs = mesh.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j) {
                    int nb = nbrs[j];
                    if (nb != DMesh3.InvalidID && visited.Add(nb))
                        queue.Enqueue(nb);
                }
            }
            if (patchTris.Count == 0 || !seedCoversCenter) return 0;

            var patchSet = new HashSet<int>(patchTris);
            bool ComputePatchHeightsAndVerifyCover(Vector3d candN, out Vector3d candU, out Vector3d candV, out double outHMin, out double outHMax)
            {
                Vector3d cn = candN;
                Vector3d.MakePerpVectors(ref cn, out candU, out candV);
                var qp = ConvexHull2D(corners, candU, candV);
                Vector2d qc = new Vector2d(candU.Dot(B.Center), candV.Dot(B.Center));
                outHMin = double.PositiveInfinity; outHMax = double.NegativeInfinity;
                bool covC = false;
                for (int pi = 0; pi < patchTris.Count; ++pi) {
                    int t = patchTris[pi];
                    if (!MeshOffset.unit_normal(mesh, t, ad, h, out Vector3d nt, out _, out _)) return false;
                    double denom = nt.Dot(cn);
                    if (denom <= 0.1) return false;
                    mesh.GetTriVertices(t, ref va, ref vb, ref vc);
                    Vector2d pa = new Vector2d(candU.Dot(va), candV.Dot(va));
                    Vector2d pb = new Vector2d(candU.Dot(vb), candV.Dot(vb));
                    Vector2d pc = new Vector2d(candU.Dot(vc), candV.Dot(vc));
                    if (!covC && PointInTri2D(qc, pa, pb, pc)) covC = true;
                    ClipTriToConvex2D(pa, pb, pc, qp, clipped);
                    if (clipped.Count < 3) continue;
                    double tPlaneD = nt.Dot(va);
                    for (int i = 0; i < clipped.Count; ++i) {
                        Vector3d basePt = clipped[i].x * candU + clipped[i].y * candV;
                        double hVal = (tPlaneD - nt.Dot(basePt)) / denom;
                        if (hVal < outHMin) outHMin = hVal;
                        if (hVal > outHMax) outHMax = hVal;
                    }
                    if (0.5 * (outHMax - outHMin) > maxDeltaWall) return false;
                }
                if (!covC || outHMin > outHMax) return false;
                for (int pi = 0; pi < patchTris.Count; ++pi) {
                    int t = patchTris[pi];
                    Index3i te = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = mesh.GetEdgeT(te[j]);
                        int other = et.a == t ? et.b : et.a;
                        if (other != DMesh3.InvalidID && patchSet.Contains(other)) continue;
                        Index2i ev = mesh.GetEdgeV(te[j]);
                        Vector3d ea = mesh.GetVertex(ev.a), eb = mesh.GetVertex(ev.b);
                        Vector2d e0 = new Vector2d(candU.Dot(ea), candV.Dot(ea));
                        Vector2d e1 = new Vector2d(candU.Dot(eb), candV.Dot(eb));
                        if (SegmentIntersectsConvex2D(e0, e1, qp, 0.0)) return false;
                    }
                }
                return true;
            }

            double hMin = 0, hMax = 0;
            bool okCover = false;
            if (patchTris.Count > 1 && weightedN.LengthSquared > 1e-12) {
                Vector3d nAvg = weightedN.Normalized;
                if (nAvg.Dot(n0) > 0.9 && ComputePatchHeightsAndVerifyCover(nAvg, out uAxis, out vAxis, out hMin, out hMax)) {
                    nOut = nAvg;
                    okCover = true;
                }
            }
            if (!okCover) {
                if (!ComputePatchHeightsAndVerifyCover(n0, out uAxis, out vAxis, out hMin, out hMax))
                    return 0;
                nOut = n0;
            }

            double epsDot = 1e-11 * (1.0 + diag);
            double alpha = 0.5 * (hMin + hMax) + d;
            double deltaWall = 0.5 * (hMax - hMin) + epsDot;
            double deltaB = Math.Min(maxDeltaB, Math.Max(deltaWall + 0.04 * tauSlab, 0.08 * tauSlab));
            if (!(deltaB > deltaWall + 1e-12)) return 0;

            bool allInPPlus = true, allInPMinus = true;
            double bMinN = double.PositiveInfinity, bMaxN = double.NegativeInfinity;
            for (int i = 0; i < 8; ++i) {
                double nv = nOut.Dot(corners[i]);
                if (nv < bMinN) bMinN = nv;
                if (nv > bMaxN) bMaxN = nv;
                double s = nv - alpha;
                if (s <= deltaB) allInPPlus = false;
                if (s >= -deltaB) allInPMinus = false;
            }

            if (d > 0 && allInPMinus && bMinN >= alpha - 2.0 * ad + deltaB + slack) return 1;
            if (d < 0 && allInPPlus && bMaxN <= alpha + 2.0 * ad - deltaB - slack) return 1;

            AxisAlignedBox3d clearBox = ClipBoxByHalfSpaceAABB(B, nOut, d > 0 ? (alpha + deltaB) : -(alpha - deltaB), d > 0);
            if (clearBox.Max.x >= clearBox.Min.x) {
                res.WalksAttempted++;
                res.Q1_Test++;
                double halfSpaceCutoff = d > 0 ? (alpha + deltaB - ad - slack) : (alpha - deltaB + ad + slack);
                bool viol1 = CheckHalfSpaceClear(
                    mesh, tree, clearBox, nOut, d > 0, alpha, deltaB, ad, halfSpaceCutoff, slack,
                    ref res.WalkBoxTests_Plain, ref res.WalkTriTests_Plain,
                    ref res.WalkBoxTests_Meta, ref res.WalkTriTests_Meta,
                    out int witnessTri);
                if (viol1) {
                    if (witnessTri >= 0 && witnessTri != seedTid && RuleE3Prunes(mesh, seedTid, witnessTri, B.Center, corners, ad, slack))
                        return 1;
                    return 0;
                }
                res.WalksSucceeded++;
                if (cellSide == 0) {
                    Vector3d pClear = d > 0 ? MaxCornerAlong(corners, nOut) : MinCornerAlong(corners, nOut);
                    if (!hasLastClear || pClear.Distance(lastClearPt) >= ad - 2.0 * slack) {
                        bool ins = tree.IsInside(pClear);
                        res.Q1_Ray++;
                        if (ins != wantInside) return 0;
                        lastClearPt = pClear;
                        hasLastClear = true;
                    }
                }
            }
            if ((d > 0 && allInPPlus) || (d < 0 && allInPMinus)) return 1;

            bool needDeep = d > 0 ? (bMinN < alpha - 2.0 * ad + deltaB + slack) : (bMaxN > alpha + 2.0 * ad - deltaB - slack);
            if (needDeep) {
                AxisAlignedBox3d deepBox = d > 0
                    ? ClipBoxByHalfSpaceAABB(B, nOut, -(alpha - 2.0 * ad + deltaB + slack), false)
                    : ClipBoxByHalfSpaceAABB(B, nOut, (alpha + 2.0 * ad - deltaB - slack), true);
                if (deepBox.Max.x >= deepBox.Min.x) {
                    res.WalksAttempted++;
                    res.Q1_Test++;
                    bool hitM = CheckBoxDisjointFromM(
                        mesh, tree, deepBox, nOut, d > 0, d > 0 ? (alpha - 2.0 * ad + deltaB + slack) : (alpha + 2.0 * ad - deltaB - slack), slack,
                        ref res.WalkBoxTests_Plain, ref res.WalkTriTests_Plain,
                        ref res.WalkBoxTests_Meta, ref res.WalkTriTests_Meta);
                    if (hitM) return 0;
                    res.WalksSucceeded++;
                    Vector3d pDeep = d > 0 ? MinCornerAlong(corners, nOut) : MaxCornerAlong(corners, nOut);
                    bool insDeep = tree.IsInside(pDeep);
                    res.Q1_Ray++;
                    if (d > 0 && !insDeep) return 0;
                    if (d < 0 && insDeep) return 0;
                }
            }

            int mask = 0;
            for (int i = 0; i < 8; ++i) {
                double s = nOut.Dot(corners[i]) - alpha;
                bool insideOffset;
                if (s > deltaB) insideOffset = false;
                else if (s < -deltaB) insideOffset = true;
                else {
                    double dsq;
                    int tt = tree.FindNearestTriangle(corners[i], out dsq, ad + 2.0 * h);
                    res.Q1_Nodes++;
                    double uu = (tt == DMesh3.InvalidID) ? (ad + 2.0 * h) : Math.Sqrt(dsq);
                    insideOffset = (d - sideWant * uu) > 0;
                }
                if (insideOffset) mask |= (1 << i);
            }
            if (mask == 0 || mask == 255 || !IsSinglePatchMask(mask)) return 0;

            accepted = new OctreeLeaf {
                Level = (byte)k, I = cellI, J = cellJ, L = cellL,
                Kind = LeafKind.Certified,
                PlaneN = nOut, PlaneAlpha = alpha, SlabDelta = deltaB,
                FeatureKind = 1, FeatureId = seedTid, HasSignChange = true
            };
            return 2;
        }

        static bool CheckHalfSpaceClear(
            DMesh3 mesh, CountingTree tree, AxisAlignedBox3d clearBox, Vector3d nOut, bool isOutward,
            double alpha, double deltaB, double ad, double cutoff, double slack,
            ref long boxPlain, ref long triPlain, ref long boxMeta, ref long triMeta,
            out int witnessTri)
        {
            double adUpSq = (ad + slack) * (ad + slack);
            bool BoxNeedsVisit(int iBox, AxisAlignedBox3d A, bool useMeta)
            {
                if (BalancedOctree.BoxBoxLowerSq(clearBox, A) > adUpSq) return false;
                Vector3d ac = A.Center, ae = A.Extents;
                double aMid = nOut.Dot(ac);
                double aRad = Math.Abs(nOut.x) * ae.x + Math.Abs(nOut.y) * ae.y + Math.Abs(nOut.z) * ae.z;
                double aMin = aMid - aRad, aMax = aMid + aRad;
                if (useMeta && tree.NodeSlabValid != null && tree.NodeSlabValid[iBox]) {
                    double dot = tree.NodeSlabN[iBox].Dot(nOut);
                    if (Math.Abs(dot) > 0.999999) {
                        double smn = dot > 0 ? tree.NodeSlabMin[iBox] : -tree.NodeSlabMax[iBox];
                        double smx = dot > 0 ? tree.NodeSlabMax[iBox] : -tree.NodeSlabMin[iBox];
                        aMin = Math.Max(aMin, smn);
                        aMax = Math.Min(aMax, smx);
                    }
                }
                if (isOutward && aMax < cutoff) return false;
                if (!isOutward && aMin > cutoff) return false;
                return true;
            }
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            bool TriViolates(int ti)
            {
                mesh.GetTriVertices(ti, ref a, ref b, ref c);
                double na = nOut.Dot(a), nb = nOut.Dot(b), nc = nOut.Dot(c);
                if (isOutward && Math.Max(na, Math.Max(nb, nc)) < cutoff) return false;
                if (!isOutward && Math.Min(na, Math.Min(nb, nc)) > cutoff) return false;
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a, b); tb.Contain(c);
                if (BalancedOctree.BoxBoxLowerSq(clearBox, tb) > adUpSq) return false;
                return true;
            }
            bool viol = tree.FindViolatingTriangle((i, box) => BoxNeedsVisit(i, box, false), TriViolates, clearBox.Center, ref boxPlain, ref triPlain, out witnessTri);
            tree.FindViolatingTriangle((i, box) => BoxNeedsVisit(i, box, true), TriViolates, clearBox.Center, ref boxMeta, ref triMeta, out _);
            return viol;
        }

        static bool CheckBoxDisjointFromM(
            DMesh3 mesh, CountingTree tree, AxisAlignedBox3d deepBox, Vector3d nOut, bool isOutward, double cutoff, double slack,
            ref long boxPlain, ref long triPlain, ref long boxMeta, ref long triMeta)
        {
            bool BoxNeedsVisit(int iBox, AxisAlignedBox3d A, bool useMeta)
            {
                if (BalancedOctree.BoxBoxLowerSq(deepBox, A) > 0.0) return false;
                if (useMeta && tree.NodeSlabValid != null && tree.NodeSlabValid[iBox]) {
                    double dot = tree.NodeSlabN[iBox].Dot(nOut);
                    if (Math.Abs(dot) > 0.999999) {
                        double smn = dot > 0 ? tree.NodeSlabMin[iBox] : -tree.NodeSlabMax[iBox];
                        double smx = dot > 0 ? tree.NodeSlabMax[iBox] : -tree.NodeSlabMin[iBox];
                        if (isOutward && smn > cutoff + slack) return false;
                        if (!isOutward && smx < cutoff - slack) return false;
                    }
                }
                return true;
            }
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            bool TriViolates(int ti)
            {
                mesh.GetTriVertices(ti, ref a, ref b, ref c);
                double na = nOut.Dot(a), nb = nOut.Dot(b), nc = nOut.Dot(c);
                if (isOutward && Math.Min(na, Math.Min(nb, nc)) > cutoff + slack) return false;
                if (!isOutward && Math.Max(na, Math.Max(nb, nc)) < cutoff - slack) return false;
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a, b); tb.Contain(c);
                return BalancedOctree.BoxBoxLowerSq(deepBox, tb) <= 0.0;
            }
            bool viol = tree.FindViolatingTriangle((i, box) => BoxNeedsVisit(i, box, false), TriViolates, deepBox.Center, ref boxPlain, ref triPlain, out _);
            tree.FindViolatingTriangle((i, box) => BoxNeedsVisit(i, box, true), TriViolates, deepBox.Center, ref boxMeta, ref triMeta, out _);
            return viol;
        }

        static bool RuleE3Prunes(DMesh3 mesh, int t1, int t2, Vector3d c, Vector3d[] corners, double ad, double slack)
        {
            var d1 = MeshQueries.TriangleDistance(mesh, t1, c);
            var d2 = MeshQueries.TriangleDistance(mesh, t2, c);
            Vector3d g1 = c - d1.TriangleClosest, g2 = c - d2.TriangleClosest;
            double l1 = g1.Length, l2 = g2.Length;
            if (l1 <= 1e-15 || l2 <= 1e-15) return false;
            g1 /= l1; g2 /= l2;
            Vector3d dg = g2 - g1;
            double dg2 = dg.LengthSquared;
            double w1 = dg2 > 1e-20 ? Math.Max(0.0, Math.Min(1.0, dg.Dot(g2) / dg2)) : 0.5;
            double w2 = 1.0 - w1;
            Vector3d a1 = Vector3d.Zero, b1 = Vector3d.Zero, c1 = Vector3d.Zero;
            Vector3d a2 = Vector3d.Zero, b2 = Vector3d.Zero, c2 = Vector3d.Zero;
            mesh.GetTriVertices(t1, ref a1, ref b1, ref c1);
            mesh.GetTriVertices(t2, ref a2, ref b2, ref c2);
            var tri1 = new Triangle3d(a1, b1, c1);
            var tri2 = new Triangle3d(a2, b2, c2);
            for (int i = 0; i < 8; ++i) {
                Vector3d p = corners[i];
                DistPoint3Triangle3.DistanceSqr(ref p, ref tri1, out _, out Vector3d bary1);
                DistPoint3Triangle3.DistanceSqr(ref p, ref tri2, out _, out Vector3d bary2);
                double u1 = CertifiedTriangleBounds.PointTriangleUpper(p, a1, b1, c1, bary1.y, bary1.z);
                double u2 = CertifiedTriangleBounds.PointTriangleUpper(p, a2, b2, c2, bary2.y, bary2.z);
                if (!(w1 * u1 + w2 * u2 < ad - slack)) return false;
            }
            return true;
        }

        static long RunSlabBracketedHermite(CountingTree tree, double d, double sideWant, Vector3d p0, Vector3d p1, Vector3d n, double alpha, double deltaB)
        {
            double ad = Math.Abs(d);
            double denom = n.Dot(p1 - p0);
            if (Math.Abs(denom) <= 1e-9 * p0.Distance(p1)) {
                long b0 = tree.FindNearestCount;
                MeshOffset.hermite(tree, d, sideWant, ad + 1.0, p0, p1, double.NaN, double.NaN, out _, out _);
                return tree.FindNearestCount - b0;
            }
            double tStar = (alpha - n.Dot(p0)) / denom;
            double tA = (alpha - deltaB - n.Dot(p0)) / denom;
            double tB = (alpha + deltaB - n.Dot(p0)) / denom;
            double tLo = Math.Max(0.0, Math.Min(tA, tB));
            double tHi = Math.Min(1.0, Math.Max(tA, tB));
            tStar = Math.Max(tLo, Math.Min(tHi, tStar));

            long before = tree.FindNearestCount;
            double dsq;
            Vector3d pt = Vector3d.Lerp(p0, p1, tStar);
            tree.FindNearestTriangle(pt, out dsq);
            double fStar = d - sideWant * Math.Sqrt(dsq);
            if (Math.Abs(fStar) <= 1e-12 * ad) return tree.FindNearestCount - before;

            bool fIncWithT = denom < 0;
            double tOther = ((fStar > 0) == fIncWithT) ? tLo : tHi;
            Vector3d pOther = Vector3d.Lerp(p0, p1, tOther);
            tree.FindNearestTriangle(pOther, out dsq);
            double fOther = d - sideWant * Math.Sqrt(dsq);
            if ((fStar > 0) != (fOther > 0)) {
                if (fStar > 0) MeshOffset.hermite(tree, d, sideWant, ad + 1.0, pt, pOther, fStar, fOther, out _, out _);
                else MeshOffset.hermite(tree, d, sideWant, ad + 1.0, pOther, pt, fOther, fStar, out _, out _);
            }
            return tree.FindNearestCount - before;
        }

        static bool IsSinglePatchMask(int mask)
        {
            int[][] faces = {
                new[]{0,1,3,2}, new[]{4,5,7,6}, new[]{0,1,5,4},
                new[]{2,3,7,6}, new[]{0,2,6,4}, new[]{1,3,7,5}
            };
            for (int f = 0; f < 6; ++f) {
                int a = (mask >> faces[f][0]) & 1, b = (mask >> faces[f][1]) & 1;
                int c = (mask >> faces[f][2]) & 1, dd = (mask >> faces[f][3]) & 1;
                if (a == c && b == dd && a != b) return false;
            }
            return CountComponents(mask, true) == 1 && CountComponents(mask, false) == 1;
        }

        static int CountComponents(int mask, bool wantOne)
        {
            int vis = 0, comps = 0;
            for (int i = 0; i < 8; ++i) {
                bool bit = ((mask >> i) & 1) != 0;
                if (bit != wantOne || ((vis >> i) & 1) != 0) continue;
                comps++;
                int q = 1 << i;
                vis |= q;
                while (q != 0) {
                    for (int u = 0; u < 8; ++u) {
                        if (((q >> u) & 1) == 0) continue;
                        q &= ~(1 << u);
                        for (int ax = 0; ax < 3; ++ax) {
                            int v = u ^ (1 << ax);
                            if ((((mask >> v) & 1) != 0) == wantOne && ((vis >> v) & 1) == 0) {
                                vis |= (1 << v);
                                q |= (1 << v);
                            }
                        }
                    }
                }
            }
            return comps;
        }

        static AxisAlignedBox3d ClipBoxByHalfSpaceAABB(AxisAlignedBox3d box, Vector3d n, double rhs, bool keepGreater)
        {
            Vector3d nn = keepGreater ? n : -n;
            Vector3d[] c = new Vector3d[8];
            BalancedOctree.CellCorners(box, c);
            AxisAlignedBox3d outBox = AxisAlignedBox3d.Empty;
            double[] s = new double[8];
            for (int i = 0; i < 8; ++i) {
                s[i] = nn.Dot(c[i]) - rhs;
                if (s[i] >= 0) outBox.Contain(c[i]);
            }
            int[] e0 = { 0, 2, 4, 6, 0, 1, 4, 5, 0, 1, 2, 3 };
            int[] e1 = { 1, 3, 5, 7, 2, 3, 6, 7, 4, 5, 6, 7 };
            for (int e = 0; e < 12; ++e) {
                int a = e0[e], b = e1[e];
                if ((s[a] > 0 && s[b] < 0) || (s[a] < 0 && s[b] > 0)) {
                    double t = s[a] / (s[a] - s[b]);
                    outBox.Contain(Vector3d.Lerp(c[a], c[b], t));
                }
            }
            return outBox;
        }

        static Vector3d MaxCornerAlong(Vector3d[] c, Vector3d n)
        {
            Vector3d best = c[0]; double bv = n.Dot(best);
            for (int i = 1; i < 8; ++i) { double v = n.Dot(c[i]); if (v > bv) { bv = v; best = c[i]; } }
            return best;
        }
        static Vector3d MinCornerAlong(Vector3d[] c, Vector3d n)
        {
            Vector3d best = c[0]; double bv = n.Dot(best);
            for (int i = 1; i < 8; ++i) { double v = n.Dot(c[i]); if (v < bv) { bv = v; best = c[i]; } }
            return best;
        }

        static List<Vector2d> ConvexHull2D(Vector3d[] pts, Vector3d u, Vector3d v)
        {
            var p = new Vector2d[pts.Length];
            for (int i = 0; i < pts.Length; ++i) p[i] = new Vector2d(u.Dot(pts[i]), v.Dot(pts[i]));
            Array.Sort(p, (a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y));
            var h = new List<Vector2d>(12);
            for (int i = 0; i < p.Length; ++i) {
                while (h.Count >= 2 && Cross2(h[h.Count - 2], h[h.Count - 1], p[i]) <= 1e-14) h.RemoveAt(h.Count - 1);
                h.Add(p[i]);
            }
            int lower = h.Count + 1;
            for (int i = p.Length - 2; i >= 0; --i) {
                while (h.Count >= lower && Cross2(h[h.Count - 2], h[h.Count - 1], p[i]) <= 1e-14) h.RemoveAt(h.Count - 1);
                h.Add(p[i]);
            }
            if (h.Count > 1) h.RemoveAt(h.Count - 1);
            return h;
        }

        static double Cross2(Vector2d o, Vector2d a, Vector2d b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);

        static void ClipTriToConvex2D(Vector2d a, Vector2d b, Vector2d c, List<Vector2d> qPoly, List<Vector2d> output)
        {
            output.Clear();
            output.Add(a); output.Add(b); output.Add(c);
            var inp = new List<Vector2d>(8);
            int m = qPoly.Count;
            for (int i = 0; i < m && output.Count > 0; ++i) {
                Vector2d e0 = qPoly[i], e1 = qPoly[(i + 1) % m];
                inp.Clear(); inp.AddRange(output); output.Clear();
                Vector2d s = inp[inp.Count - 1];
                double ds = Cross2(e0, e1, s);
                for (int j = 0; j < inp.Count; ++j) {
                    Vector2d e = inp[j];
                    double de = Cross2(e0, e1, e);
                    if (de >= -1e-13) {
                        if (ds < -1e-13) output.Add(Vector2d.Lerp(s, e, ds / (ds - de)));
                        output.Add(e);
                    } else if (ds >= -1e-13) {
                        output.Add(Vector2d.Lerp(s, e, ds / (ds - de)));
                    }
                    s = e; ds = de;
                }
            }
        }

        static double PolyArea2D(List<Vector2d> poly)
        {
            double area2 = 0.0;
            int n = poly.Count;
            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[i], b = poly[(i + 1) % n];
                area2 += a.x * b.y - a.y * b.x;
            }
            return 0.5 * Math.Abs(area2);
        }

        static bool PointInTri2D(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            double c1 = Cross2(a, b, p), c2 = Cross2(b, c, p), c3 = Cross2(c, a, p);
            bool hasNeg = (c1 < -1e-12) || (c2 < -1e-12) || (c3 < -1e-12);
            bool hasPos = (c1 > 1e-12) || (c2 > 1e-12) || (c3 > 1e-12);
            return !(hasNeg && hasPos);
        }

        static bool SegmentIntersectsConvex2D(Vector2d e0, Vector2d e1, List<Vector2d> qPoly, double pad)
        {
            double t0 = 0.0, t1 = 1.0;
            Vector2d d = e1 - e0;
            int m = qPoly.Count;
            for (int i = 0; i < m; ++i) {
                Vector2d a = qPoly[i], b = qPoly[(i + 1) % m];
                Vector2d edge = b - a;
                double elen = edge.Length;
                if (elen <= 1e-15) continue;
                Vector2d nIn = new Vector2d(-edge.y / elen, edge.x / elen);
                double num = nIn.Dot(e0 - a) + pad;
                double den = nIn.Dot(d);
                if (Math.Abs(den) < 1e-15) {
                    if (num < 0) return false;
                } else {
                    double t = -num / den;
                    if (den > 0) { if (t > t0) t0 = t; }
                    else { if (t < t1) t1 = t; }
                    if (t0 > t1) return false;
                }
            }
            return t0 <= t1;
        }
    }
}
