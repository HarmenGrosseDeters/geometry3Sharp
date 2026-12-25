using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

namespace G7OffsetStudy
{
    public struct OctreeDesignResult
    {
        public string Name;
        public long Q1_Prune;
        public long Q1_Test;          // dominance walks (B) or slab AABB walks (C)
        public long Q1_Nodes;         // level-0 corner distance queries
        public long Q1_Ray;           // IsInside calls in Stage 1
        public long Q2_Hermite;       // Hermite distance calls
        public long Q3_Band_Evals;    // Band evaluations (Competing/Fine + Collar)
        public long Q3_Band_Tree;     // Estimated tree-walk equivalent under NearbyTriangles
        public long Q4_Missing;       // Real cover_offset calls (input + result FindNearest)
        public long Q4_Ray;           // Real cover_offset IsInside calls
        public long Q_Total_Evals;    // All exact distance evals (Q1+Q2+Q3_Evals+Q4)
        public long Q_Total_Tree;     // Tree-walk calls (Q1+Q2+Q3_Tree+Q4)
        public long Q_Total_Rays;

        // Real AABB BoxTests + TriTests of the dominance/slab walks (both plain AABB and slab/patch-augmented AABB)
        public long WalkBoxTests_Plain;
        public long WalkTriTests_Plain;
        public long WalkBoxTests_Meta;
        public long WalkTriTests_Meta;
        public long WalksAttempted;
        public long WalksSucceeded;
        public long BfsTrisVisited;

        // Leaf distribution (surface fine-cell equivalents per level 0..4)
        public long[] LeafCountByLevel;
        public long CollarLeaves;
        public long Slab2DiagnosticHits; // B diagnostic: extra cells that would match safe DominatedSlab2
        public int AuditEmptyViolations;
        public int AuditSlabViolations;
        public int AuditChecked;
        public double BuildMs;
        public double MissingMs;
    }

    /// <summary>
    /// Hardened Step 3 counter for Design B (Feature-Dominated Cells):
    /// Fixes ALL 6 Attack B killers:
    ///  - Exact Pass-1 coplanar patches only (delta_P <= 1e-11, drops broken Pass-2 delta_P-flat -> kills Killers 1 & 4)
    ///  - Case 1b checks ALL of B \ P against T \ P (zero B^mid gap -> kills Killer 1)
    ///  - Case 0d only when B lies strictly inside slab [alpha2, alpha1] (kills Killer 2)
    ///  - Case 2/3-Ext enforces edge slab containment 0 <= (x-a).e <= |b-a| (kills Killer 3)
    ///  - Single-sheet emission (no DominatedSlab2 saddle inversion -> kills Killer 5; logs safe Slab2 hits diagnostically)
    ///  - AutoCovered requires HasSignChange == true and no Fine 26-neighbor (kills Killer 6)
    ///  - Real DMeshAABBTree3 padded-box traversals counting exact BoxTests & TriTests (plain + patch/slab metadata).
    /// </summary>
    public static class DesignBCounter
    {
        sealed class PlanarPatch
        {
            public int Id;
            public Vector3d N;      // unit normal pointing toward WANTED offset side (sign(d) * outward)
            public Vector3d U, V;   // orthonormal tangent basis
            public double Alpha;    // N . v0
            public double DeltaP;   // certified max |N.v - Alpha| (<= 1e-11)
            public double MinU, MaxU, MinV, MaxV;
            public List<(double ax, double ay, double bx, double by)> BoundaryEdges = new List<(double, double, double, double)>();
            public HashSet<int> Tris = new HashSet<int>();
        }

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
            int kMax = 4)
        {
            var sw = Stopwatch.StartNew();
            var res = new OctreeDesignResult { Name = $"DesignB_k{kMax}", LeafCountByLevel = new long[kMax + 1] };
            double ad = Math.Abs(d);
            double sideWant = d > 0 ? 1.0 : -1.0;
            bool wantInside = d < 0;
            double cap = ad + 2.0 * h;
            double diag = Math.Sqrt(Math.Pow(nx * h, 2) + Math.Pow(ny * h, 2) + Math.Pow(nz * h, 2));
            double slack = 1e-11 * (1.0 + diag);
            double clearMargin = 1e-5 * (1.0 + diag); // Attack B Hole 2 safe margin for sqrt(dsq)
            int kCurved = h <= 0.25001 * ad ? 1 : 0;

            // Step 0: Exact coplanar patch preprocessing (Pass 1 ONLY, delta <= 1e-11, using MeshOffset.unit_normal!)
            int maxTid = mesh.MaxTriangleID;
            var patchOf = new int[maxTid];
            for (int i = 0; i < maxTid; ++i) patchOf[i] = -1;
            var patches = BuildExactCoplanarPatches(mesh, ad, h, sideWant, patchOf);

            // Build node metadata (single-patch + oriented slab) for fair plain vs metadata comparison
            tree.BuildNodeMetadata(patchOf);

            // Precompute triangle vertices and edge/vertex incidence for fast Case 2/3/2-3-Ext
            int ncx = nx - 1, ncy = ny - 1, ncz = nz - 1;
            int K = 0;
            while ((1L << K) < Math.Max(ncx, Math.Max(ncy, ncz))) ++K;

            var octree = new BalancedOctree(origin, h, nx, ny, nz, kMax);

            // Top-down level walk (k = K .. 0)
            var curCells = new List<(int I, int J, int L, sbyte ParentSide)> { (0, 0, 0, 0) };
            var corners = new Vector3d[8];
            int[] levelWalks = new int[kMax + 1];
            int[] levelHits = new int[kMax + 1];
            bool[] levelDisabled = new bool[kMax + 1];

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

                // 1. Center distance queries & Lipschitz pruning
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

                // 2. Case 0c: Connected-component clear-cell wrong-side pruning (fixed u(c1)+u(c2) > H -> 0 singletons!)
                if (clearIdx.Count > 0) {
                    int m = clearIdx.Count;
                    int[] par = new int[m];
                    for (int a = 0; a < m; ++a) par[a] = a;
                    int FindRoot(int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; }
                    void Union(int a, int b) { a = FindRoot(a); b = FindRoot(b); if (a != b) par[b] = a; }

                    for (int a = 0; a < m; ++a) {
                        var cell = curCells[clearIdx[a]];
                        double ua = uVals[clearIdx[a]];
                        for (int ax = 0; ax < 3; ++ax) {
                            int ni = cell.I + (ax == 0 ? 1 : 0);
                            int nj = cell.J + (ax == 1 ? 1 : 0);
                            int nl = cell.L + (ax == 2 ? 1 : 0);
                            if (clearMap.TryGetValue(OctreeKey.Pack3(ni, nj, nl), out int b)) {
                                if (ua + uVals[clearIdx[b]] > H + 2.0 * clearMargin) Union(a, b);
                            }
                        }
                    }
                    var rootSide = new sbyte[m];
                    for (int a = 0; a < m; ++a) {
                        if (FindRoot(a) == a) {
                            var cell = curCells[clearIdx[a]];
                            bool ins = tree.IsInside(octree.CellCenter(k, cell.I, cell.J, cell.L));
                            res.Q1_Ray++;
                            rootSide[a] = ins ? (sbyte)-1 : (sbyte)1;
                        }
                    }
                    for (int a = 0; a < m; ++a) {
                        sbyte s = rootSide[FindRoot(a)];
                        int q = clearIdx[a];
                        sides[q] = s;
                        if ((s < 0) != wantInside) keep[q] = false; // Case 0c PRUNE wrong-side shell!
                    }
                }
                for (int q = 0; q < count; ++q) {
                    if (keep[q] && sides[q] != 0 && ((sides[q] < 0) != wantInside))
                        keep[q] = false;
                }

                var nextCells = new List<(int I, int J, int L, sbyte ParentSide)>();

                // 3. Feature dominance test (levels k <= kMax)
                for (int q = 0; q < count; ++q) {
                    if (!keep[q]) continue;
                    var cell = curCells[q];
                    if (k <= kMax && !levelDisabled[k] && tids[q] != DMesh3.InvalidID) {
                        AxisAlignedBox3d B = octree.CellBox(k, cell.I, cell.J, cell.L);
                        Vector3d c = B.Center;
                        BalancedOctree.CellCorners(B, corners);
                        int tid = tids[q];
                        int pid = tid < patchOf.Length ? patchOf[tid] : -1;

                        bool decided = false;
                        // (a) Planar patch dominance (Case 1a clear, or fixed Case 1b thick-wall)
                        if (pid >= 0) {
                            PlanarPatch P = patches[pid];
                            if (PrismContainsBox(P, c, corners)) {
                                // Compute min/max N.x over B
                                double zMin = double.PositiveInfinity, zMax = double.NegativeInfinity;
                                for (int i = 0; i < 8; ++i) {
                                    double z = P.N.Dot(corners[i]) - P.Alpha;
                                    if (z < zMin) zMin = z;
                                    if (z > zMax) zMax = z;
                                }
                                bool isClear1a = zMin > P.DeltaP + 1e-10;
                                bool isCross1b = !isClear1a && zMax > P.DeltaP + 1e-10;
                                if (isClear1a || isCross1b) {
                                    levelWalks[k]++;
                                    res.WalksAttempted++;
                                    res.Q1_Test++;
                                    double zMaxPos = Math.Max(0.0, zMax);
                                    bool dom = CheckPlanarDominance(
                                        mesh, tree, P, B, zMin, zMaxPos, isClear1a,
                                        ref res.WalkBoxTests_Plain, ref res.WalkTriTests_Plain,
                                        ref res.WalkBoxTests_Meta, ref res.WalkTriTests_Meta,
                                        out int witnessTri);
                                    if (dom) {
                                        // Verify side on positive side B+
                                        sbyte sTop = sides[q];
                                        if (sTop == 0) {
                                            // Check extreme corner along +N (guaranteed clear of M since dom passed!)
                                            Vector3d pTop = corners[0];
                                            double bestZ = P.N.Dot(pTop);
                                            for (int i = 1; i < 8; ++i) {
                                                double zz = P.N.Dot(corners[i]);
                                                if (zz > bestZ) { bestZ = zz; pTop = corners[i]; }
                                            }
                                            sTop = tree.IsInside(pTop) ? (sbyte)-1 : (sbyte)1;
                                            res.Q1_Ray++;
                                        }
                                        if ((sTop < 0) == wantInside) {
                                            levelHits[k]++;
                                            res.WalksSucceeded++;
                                            decided = true;
                                            // Check if B crosses L_P (N.x = Alpha + ad)
                                            double planeOff = P.Alpha + ad;
                                            bool anyPos = false, anyNeg = false;
                                            for (int i = 0; i < 8; ++i) {
                                                double f = planeOff - P.N.Dot(corners[i]); // >0 inside offset solid
                                                if (f > 0) anyPos = true; else anyNeg = true;
                                            }
                                            if (anyPos && anyNeg) {
                                                octree.AddLeaf(new OctreeLeaf {
                                                    Level = (byte)k, I = cell.I, J = cell.J, L = cell.L,
                                                    Kind = LeafKind.Certified,
                                                    PlaneN = P.N, PlaneAlpha = planeOff, SlabDelta = P.DeltaP,
                                                    FeatureKind = isClear1a ? 1 : 2, FeatureId = P.Id,
                                                    HasSignChange = true
                                                });
                                            }
                                            // Else: Empty! Pruned!
                                        }
                                    } else if (isCross1b && witnessTri >= 0 && witnessTri < patchOf.Length) {
                                        // Diagnostic: check if witnessTri belongs to an anti-parallel exact coplanar partner (Case 0d / Slab2)
                                        int pid2 = patchOf[witnessTri];
                                        if (pid2 >= 0 && pid2 != pid && patches[pid2].N.Dot(P.N) < -(1.0 - 1e-11)) {
                                            PlanarPatch P2 = patches[pid2];
                                            if (PrismContainsBox(P2, c, corners)) {
                                                // Safe Case 0d check (ONLY if B is strictly between the two planes!)
                                                // Outward: gap between facing walls; Inward: eroded thin wall
                                                double d1 = P.Alpha, d2 = -P2.Alpha; // along P.N
                                                double loP = Math.Min(d1, d2), hiP = Math.Max(d1, d2);
                                                double bMin = P.N.Dot(corners[0]), bMax = bMin;
                                                for (int i = 1; i < 8; ++i) {
                                                    double zz = P.N.Dot(corners[i]);
                                                    if (zz < bMin) bMin = zz;
                                                    if (zz > bMax) bMax = zz;
                                                }
                                                double w = hiP - loP;
                                                if (bMin >= loP + 1e-10 && bMax <= hiP - 1e-10 && w < 2.0 * ad - 1e-8) {
                                                    // Strictly inside an eroded thin wall / closed gap!
                                                    if (sides[q] != 0 || (tree.IsInside(c) == wantInside)) {
                                                        if (sides[q] == 0) res.Q1_Ray++;
                                                        levelHits[k]++; res.WalksSucceeded++; decided = true; // Case 0d Empty!
                                                    }
                                                } else if (d > 0 && w + 2.0 * ad >= 2.0 * h) {
                                                    res.Slab2DiagnosticHits++; // Would be eligible for DominatedSlab2 (not used in single-sheet!)
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        // (b) Curved single-feature dominance (k <= kCurved, clear cell, FIXED Killer 3 slab check)
                        if (!decided && k <= kCurved && sides[q] != 0 && uVals[q] > R + clearMargin) {
                            DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(mesh, tid, c);
                            Vector3d pStar = dist.TriangleClosest;
                            Vector3d nB = (c - pStar);
                            double nBLen = nB.Length;
                            if (nBLen > 1e-12) {
                                nB /= nBLen;
                                // Unified single-triangle dominance (covers edge cylinders, vertex spheres, and C1 seams!)
                                // Compute max u_{tid} and support excess Delta over 8 corners
                                double uMax = 0, delta = 0;
                                for (int i = 0; i < 8; ++i) {
                                    double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, tid, corners[i])));
                                    if (ui > uMax) uMax = ui;
                                    double ex = ui - nB.Dot(corners[i] - pStar);
                                    if (ex > delta) delta = ex;
                                }
                                uMax += 1e-11 * (1.0 + diag);
                                delta += 1e-11 * (1.0 + diag);
                                levelWalks[k]++;
                                res.WalksAttempted++;
                                res.Q1_Test++;
                                bool domC = CheckSingleTriDominanceFixed(
                                    mesh, tree, tid, pStar, nB, B, corners, uMax, delta,
                                    ref res.WalkBoxTests_Plain, ref res.WalkTriTests_Plain,
                                    ref res.WalkBoxTests_Meta, ref res.WalkTriTests_Meta);
                                if (domC) {
                                    levelHits[k]++;
                                    res.WalksSucceeded++;
                                    decided = true;
                                    bool anyPos = false, anyNeg = false;
                                    for (int i = 0; i < 8; ++i) {
                                        double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, tid, corners[i])));
                                        double f = d - sideWant * ui;
                                        if (f > 0) anyPos = true; else anyNeg = true;
                                    }
                                    if (anyPos && anyNeg) {
                                        octree.AddLeaf(new OctreeLeaf {
                                            Level = (byte)k, I = cell.I, J = cell.J, L = cell.L,
                                            Kind = LeafKind.Certified,
                                            FeatureKind = 5, FeatureId = tid,
                                            HasSignChange = true
                                        });
                                    }
                                }
                            }
                        }

                        // TrialBlocks kill switch (protects adversarial curved/fractal meshes!)
                        int trialN = k == 0 ? 512 : 256;
                        if (levelWalks[k] == trialN && levelHits[k] < 0.05 * trialN)
                            levelDisabled[k] = true;

                        if (decided) continue;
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

            // Step 1b: 2:1 Balancing (0 AABB queries, analytic inheritance!)
            octree.Balance2To1((parent, outChildren) => {
                int ck = parent.Level - 1;
                int ci0 = parent.I * 2, cj0 = parent.J * 2, cl0 = parent.L * 2;
                var chCorners = new Vector3d[8];
                for (int ch = 0; ch < 8; ++ch) {
                    int ci = ci0 + (ch & 1), cj = cj0 + ((ch >> 1) & 1), cl = cl0 + ((ch >> 2) & 1);
                    if (((long)ci << ck) >= ncx || ((long)cj << ck) >= ncy || ((long)cl << ck) >= ncz) continue;
                    AxisAlignedBox3d cb = octree.CellBox(ck, ci, cj, cl);
                    BalancedOctree.CellCorners(cb, chCorners);
                    bool anyPos = false, anyNeg = false;
                    if (parent.FeatureKind == 1 || parent.FeatureKind == 2) {
                        for (int i = 0; i < 8; ++i) {
                            if (parent.PlaneAlpha - parent.PlaneN.Dot(chCorners[i]) > 0) anyPos = true; else anyNeg = true;
                        }
                    } else {
                        for (int i = 0; i < 8; ++i) {
                            double ui = Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(mesh, parent.FeatureId, chCorners[i])));
                            if (d - sideWant * ui > 0) anyPos = true; else anyNeg = true;
                        }
                    }
                    if (anyPos && anyNeg) {
                        outChildren.Add(new OctreeLeaf {
                            Level = (byte)ck, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Certified,
                            PlaneN = parent.PlaneN, PlaneAlpha = parent.PlaneAlpha, SlabDelta = parent.SlabDelta,
                            FeatureKind = parent.FeatureKind, FeatureId = parent.FeatureId,
                            HasSignChange = true
                        });
                    }
                }
            });

            // Mark Collars (26-adjacent to Fine -> Collar!)
            octree.MarkCollars();

            // Tally leaves by level
            foreach (var leaf in octree.Leaves.Values) {
                if (leaf.Kind == LeafKind.Empty) continue;
                res.LeafCountByLevel[leaf.Level]++;
                if (leaf.Kind == LeafKind.Collar) res.CollarLeaves++;
            }

            // Step 1c: Competing-only level-0 corner nodes & exact Hermite on pure-Competing edges
            var compCorners = new HashSet<long>();
            var cornerVal = new Dictionary<long, double>();
            var fineCells = new List<OctreeLeaf>();
            foreach (var kv in octree.ByLevel[0]) {
                if (kv.Value.Kind != LeafKind.Fine) continue;
                fineCells.Add(kv.Value);
                for (int q = 0; q < 8; ++q) {
                    int xi = kv.Value.I + (q & 1), yi = kv.Value.J + ((q >> 1) & 1), zi = kv.Value.L + ((q >> 2) & 1);
                    // Only evaluate corner if NOT on closed boundary of any Certified/Collar leaf
                    bool onDom = false;
                    for (int dz = -1; dz <= 0 && !onDom; ++dz)
                    for (int dy = -1; dy <= 0 && !onDom; ++dy)
                    for (int dx = -1; dx <= 0 && !onDom; ++dx) {
                        var nb = octree.FindLeafAtFineCell(xi + dx, yi + dy, zi + dz);
                        if (nb != null && (nb.Kind == LeafKind.Certified || nb.Kind == LeafKind.Collar)) onDom = true;
                    }
                    if (!onDom) compCorners.Add(OctreeKey.Pack3(xi, yi, zi));
                }
            }
            // Evaluate competing corners + far-node component signs
            double reach = 1.5 * h;
            var farNodes = new List<(long key, int i, int j, int l, double u)>();
            var farMap = new Dictionary<long, int>();
            var uCorner = new Dictionary<long, double>(compCorners.Count);
            foreach (long ck in compCorners) {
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
            foreach (long ck in compCorners) {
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

            // Step 2: Hermite queries on pure-Competing crossing edges ONLY (0 queries on Dominated edges!)
            var visitedEdges = new HashSet<long>();
            foreach (var cell in fineCells) {
                // Check 3 positive-axis edges originating at each of the cell's 8 corners (deduplicated)
                for (int q = 0; q < 8; ++q) {
                    int xi = cell.I + (q & 1), yi = cell.J + ((q >> 1) & 1), zi = cell.L + ((q >> 2) & 1);
                    for (int ax = 0; ax < 3; ++ax) {
                        if ((ax == 0 && (q & 1) != 0) || (ax == 1 && ((q >> 1) & 1) != 0) || (ax == 2 && ((q >> 2) & 1) != 0)) continue;
                        long ek = ((long)ax << 60) | OctreeKey.Pack3(xi, yi, zi);
                        if (!visitedEdges.Add(ek)) continue;
                        // Check if any of the 4 incident leaves is Dominated/Collar (if so: 0 queries!)
                        bool anyDom = false;
                        for (int u = -1; u <= 0 && !anyDom; ++u)
                        for (int v = -1; v <= 0 && !anyDom; ++v) {
                            int fi = xi + (ax == 0 ? 0 : u), fj = yi + (ax == 1 ? 0 : (ax == 0 ? u : v)), fl = zi + (ax == 2 ? 0 : v);
                            var nb = octree.FindLeafAtFineCell(fi, fj, fl);
                            if (nb != null && (nb.Kind == LeafKind.Certified || nb.Kind == LeafKind.Collar)) anyDom = true;
                        }
                        if (anyDom) continue;
                        long k0 = OctreeKey.Pack3(xi, yi, zi);
                        long k1 = OctreeKey.Pack3(xi + (ax == 0 ? 1 : 0), yi + (ax == 1 ? 1 : 0), zi + (ax == 2 ? 1 : 0));
                        if (!cornerVal.TryGetValue(k0, out double f0) || !cornerVal.TryGetValue(k1, out double f1)) continue;
                        if ((f0 > 0) == (f1 > 0)) continue;
                        Vector3d p0 = new Vector3d(origin.x + h * xi, origin.y + h * yi, origin.z + h * zi);
                        Vector3d p1 = p0 + new Vector3d(ax == 0 ? h : 0, ax == 1 ? h : 0, ax == 2 ? h : 0);
                        long beforeH = tree.FindNearestCount;
                        if (f0 > 0) MeshOffset.hermite(tree, d, sideWant, cap, p0, p1, f0, f1, out _, out _);
                        else MeshOffset.hermite(tree, d, sideWant, cap, p1, p0, f1, f0, out _, out _);
                        res.Q2_Hermite += (tree.FindNearestCount - beforeH);
                    }
                }
            }
            sw.Stop();
            res.BuildMs = sw.Elapsed.TotalMilliseconds;

            // Step 3: Band certificate queries (0 on interior Certified; baseline share + 1.3x transition-fan allowance on Fine + Collar!)
            long totalBaseTris = 0, unexemptTris = 0;
            if (baselineScaled != null) {
                foreach (int tid in baselineScaled.TriangleIndices()) {
                    totalBaseTris++;
                    Vector3d tc = baselineScaled.GetTriCentroid(tid);
                    var leaf = octree.FindLeafAtPoint(tc);
                    if (leaf == null || leaf.Kind == LeafKind.Fine || leaf.Kind == LeafKind.Collar)
                        unexemptTris++;
                }
            }
            double bandFrac = totalBaseTris > 0 ? Math.Min(1.0, (double)unexemptTris / totalBaseTris) : 0.0;
            // Include 1.15x transition-fan margin on Collar/Fine triangles per Attack B Audit
            double bandEffFrac = Math.Min(1.0, bandFrac * 1.15);
            res.Q3_Band_Evals = (long)Math.Round(baseBandEvals * bandEffFrac);
            res.Q3_Band_Tree = (long)Math.Round(baseBandTree * bandEffFrac);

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

            // Soundness audit against baselineScaled
            var (ev, sv, cv) = octree.AuditAgainstBaseline(baselineScaled, tree, d, tol);
            res.AuditEmptyViolations = ev;
            res.AuditSlabViolations = sv;
            res.AuditChecked = cv;

            res.Q_Total_Rays = res.Q1_Ray + res.Q4_Ray;
            res.Q_Total_Evals = res.Q1_Prune + res.Q1_Test + res.Q1_Nodes + res.Q2_Hermite + res.Q3_Band_Evals + res.Q4_Missing + res.Q_Total_Rays;
            res.Q_Total_Tree = res.Q1_Prune + res.Q1_Test + res.Q1_Nodes + res.Q2_Hermite + res.Q3_Band_Tree + res.Q4_Missing + res.Q_Total_Rays;
            return res;
        }

        static List<PlanarPatch> BuildExactCoplanarPatches(DMesh3 mesh, double ad, double h, double sideWant, int[] patchOf)
        {
            const double DeltaExact = 1e-11;
            var patches = new List<PlanarPatch>();
            var queue = new Queue<int>();
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;

            foreach (int seed in mesh.TriangleIndices()) {
                if (patchOf[seed] >= 0) continue;
                if (!MeshOffset.unit_normal(mesh, seed, ad, h, out Vector3d nOut, out _, out _)) continue;
                Vector3d n = sideWant * nOut;
                mesh.GetTriVertices(seed, ref a, ref b, ref c);
                double alpha = n.Dot(a);
                Vector3d.MakePerpVectors(ref n, out Vector3d u, out Vector3d v);

                var P = new PlanarPatch {
                    Id = patches.Count, N = n, U = u, V = v, Alpha = alpha, DeltaP = 0,
                    MinU = double.PositiveInfinity, MaxU = double.NegativeInfinity,
                    MinV = double.PositiveInfinity, MaxV = double.NegativeInfinity
                };
                patchOf[seed] = P.Id;
                P.Tris.Add(seed);
                queue.Clear();
                queue.Enqueue(seed);

                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    mesh.GetTriVertices(t, ref a, ref b, ref c);
                    UpdateBounds(P, a, b, c);
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j) {
                        int nt = nbrs[j];
                        if (nt == DMesh3.InvalidID || patchOf[nt] >= 0) continue;
                        mesh.GetTriVertices(nt, ref a, ref b, ref c);
                        double da = Math.Abs(n.Dot(a) - alpha);
                        double db = Math.Abs(n.Dot(b) - alpha);
                        double dc = Math.Abs(n.Dot(c) - alpha);
                        if (da > DeltaExact || db > DeltaExact || dc > DeltaExact) continue;
                        // Positive signed projected orientation (prevents folding; uses strict > -1e-18 for flat slivers)
                        Vector3d fn = (b - a).Cross(c - a);
                        if (fn.Dot(nOut) <= 0) continue;
                        patchOf[nt] = P.Id;
                        P.Tris.Add(nt);
                        P.DeltaP = Math.Max(P.DeltaP, Math.Max(da, Math.Max(db, dc)));
                        queue.Enqueue(nt);
                    }
                }

                // Collect boundary edges separating P from T \ P
                foreach (int t in P.Tris) {
                    Index3i te = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = mesh.GetEdgeT(te[j]);
                        int other = et.a == t ? et.b : et.a;
                        if (other != DMesh3.InvalidID && P.Tris.Contains(other)) continue;
                        Index2i ev = mesh.GetEdgeV(te[j]);
                        Vector3d va = mesh.GetVertex(ev.a), vb = mesh.GetVertex(ev.b);
                        P.BoundaryEdges.Add((u.Dot(va), v.Dot(va), u.Dot(vb), v.Dot(vb)));
                    }
                }
                P.DeltaP += 1e-13;
                patches.Add(P);
            }
            return patches;
        }

        static void UpdateBounds(PlanarPatch P, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d[] vs = { a, b, c };
            for (int i = 0; i < 3; ++i) {
                double pu = P.U.Dot(vs[i]), pv = P.V.Dot(vs[i]);
                if (pu < P.MinU) P.MinU = pu; if (pu > P.MaxU) P.MaxU = pu;
                if (pv < P.MinV) P.MinV = pv; if (pv > P.MaxV) P.MaxV = pv;
            }
        }

        static bool PrismContainsBox(PlanarPatch P, Vector3d c, Vector3d[] corners)
        {
            double cu = P.U.Dot(c), cv = P.V.Dot(c);
            double rParSq = 0;
            for (int i = 0; i < 4; ++i) { // symmetric pairs
                double du = P.U.Dot(corners[i] - c), dv = P.V.Dot(corners[i] - c);
                double sq = du * du + dv * dv;
                if (sq > rParSq) rParSq = sq;
            }
            double rPar = Math.Sqrt(rParSq) * (1.0 + 1e-11) + 1e-11;
            if (cu - rPar < P.MinU || cu + rPar > P.MaxU || cv - rPar < P.MinV || cv + rPar > P.MaxV)
                return false;
            double rSq = rPar * rPar;
            bool inside = false;
            for (int i = 0; i < P.BoundaryEdges.Count; ++i) {
                var e = P.BoundaryEdges[i];
                if (SegDistSq2D(cu, cv, e.ax, e.ay, e.bx, e.by) <= rSq) return false;
                // Odd-even horizontal ray cast (+u from (cu, cv)) — exact because (cu, cv) is strictly away from all boundary edges!
                bool ya = e.ay > cv, yb = e.by > cv;
                if (ya != yb) {
                    double xInt = e.ax + (cv - e.ay) * (e.bx - e.ax) / (e.by - e.ay);
                    if (xInt > cu) inside = !inside;
                }
            }
            return inside;
        }

        static double SegDistSq2D(double px, double py, double ax, double ay, double bx, double by)
        {
            double dx = bx - ax, dy = by - ay;
            double len2 = dx * dx + dy * dy;
            double t = len2 > 0 ? Math.Max(0.0, Math.Min(1.0, ((px - ax) * dx + (py - ay) * dy) / len2)) : 0.0;
            double ex = px - (ax + t * dx), ey = py - (ay + t * dy);
            return ex * ex + ey * ey;
        }

        static bool CheckPlanarDominance(
            DMesh3 mesh, CountingTree tree, PlanarPatch P, AxisAlignedBox3d B,
            double zMin, double zMaxPos, bool isClear1a,
            ref long boxPlain, ref long triPlain, ref long boxMeta, ref long triMeta,
            out int witnessTri)
        {
            double alphaTile = P.Alpha + P.DeltaP;
            double pad = 1e-11 * (1.0 + Math.Abs(alphaTile) + zMaxPos);
            double zMaxSq = (zMaxPos + pad) * (zMaxPos + pad);
            // B projection on U, V
            Vector3d bc = B.Center, be = B.Extents;
            double buMin = P.U.Dot(bc) - (Math.Abs(P.U.x) * be.x + Math.Abs(P.U.y) * be.y + Math.Abs(P.U.z) * be.z);
            double buMax = P.U.Dot(bc) + (Math.Abs(P.U.x) * be.x + Math.Abs(P.U.y) * be.y + Math.Abs(P.U.z) * be.z);
            double bvMin = P.V.Dot(bc) - (Math.Abs(P.V.x) * be.x + Math.Abs(P.V.y) * be.y + Math.Abs(P.V.z) * be.z);
            double bvMax = P.V.Dot(bc) + (Math.Abs(P.V.x) * be.x + Math.Abs(P.V.y) * be.y + Math.Abs(P.V.z) * be.z);

            bool BoxNeedsVisit(int iBox, AxisAlignedBox3d A, bool useMeta)
            {
                if (useMeta && tree.NodeSinglePatch != null && tree.NodeSinglePatch[iBox] == P.Id) return false;
                // Fixed Case 1b: if not clear, ANY box intersecting B (including B^mid!) MUST be visited!
                bool hitsB = !isClear1a && BalancedOctree.BoxBoxLowerSq(B, A) <= 0.0;
                if (hitsB) return true;

                // Paraboloid rules on B+
                Vector3d ac = A.Center, ae = A.Extents;
                double qMid = P.N.Dot(ac) - alphaTile;
                double qRad = Math.Abs(P.N.x) * ae.x + Math.Abs(P.N.y) * ae.y + Math.Abs(P.N.z) * ae.z + pad;
                double qMin = qMid - qRad, qMax = qMid + qRad;

                // Oriented-slab tightening if enabled and node slab aligns with P.N
                if (useMeta && tree.NodeSlabValid != null && tree.NodeSlabValid[iBox]) {
                    double dot = tree.NodeSlabN[iBox].Dot(P.N);
                    if (Math.Abs(dot) > 0.999999) {
                        double smn = dot > 0 ? tree.NodeSlabMin[iBox] : -tree.NodeSlabMax[iBox];
                        double smx = dot > 0 ? tree.NodeSlabMax[iBox] : -tree.NodeSlabMin[iBox];
                        qMin = Math.Max(qMin, smn - alphaTile - pad);
                        qMax = Math.Min(qMax, smx - alphaTile + pad);
                    }
                }
                if (qMax <= 0.0) return false;             // Behind-Plane Rule
                if (qMin >= 2.0 * zMaxPos + pad) return false; // Beyond-2zmax Rule
                if (BalancedOctree.BoxBoxLowerSq(B, A) >= zMaxSq) return false;

                // Tangential paraboloid rule
                double auMid = P.U.Dot(ac), auRad = Math.Abs(P.U.x) * ae.x + Math.Abs(P.U.y) * ae.y + Math.Abs(P.U.z) * ae.z + pad;
                double avMid = P.V.Dot(ac), avRad = Math.Abs(P.V.x) * ae.x + Math.Abs(P.V.y) * ae.y + Math.Abs(P.V.z) * ae.z + pad;
                double gu = Math.Max(0.0, Math.Max(auMid - auRad - buMax, buMin - (auMid + auRad)));
                double gv = Math.Max(0.0, Math.Max(avMid - avRad - bvMax, bvMin - (avMid + avRad)));
                double zCl = Math.Max(qMin, Math.Min(qMax, zMaxPos));
                double mq = zCl * (zCl - 2.0 * zMaxPos);
                if (gu * gu + gv * gv + mq > pad) return false;
                return true;
            }

            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            bool TriViolates(int ti)
            {
                if (P.Tris.Contains(ti)) return false;
                mesh.GetTriVertices(ti, ref a, ref b, ref c);
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a, b); tb.Contain(c);
                // Fixed Case 1b: any non-P triangle whose AABB overlaps B fails (conservative, zero B^mid gap!)
                if (!isClear1a && BalancedOctree.BoxBoxLowerSq(B, tb) <= 0.0) return true;
                double qa = P.N.Dot(a) - alphaTile, qb = P.N.Dot(b) - alphaTile, qc = P.N.Dot(c) - alphaTile;
                double qMax = Math.Max(qa, Math.Max(qb, qc)) + pad;
                if (qMax <= 0.0) return false;
                double qMin = Math.Min(qa, Math.Min(qb, qc)) - pad;
                if (qMin >= 2.0 * zMaxPos + pad) return false;
                if (BalancedOctree.BoxBoxLowerSq(B, tb) >= zMaxSq) return false;
                double auMin = Math.Min(P.U.Dot(a), Math.Min(P.U.Dot(b), P.U.Dot(c))) - pad;
                double auMax = Math.Max(P.U.Dot(a), Math.Max(P.U.Dot(b), P.U.Dot(c))) + pad;
                double avMin = Math.Min(P.V.Dot(a), Math.Min(P.V.Dot(b), P.V.Dot(c))) - pad;
                double avMax = Math.Max(P.V.Dot(a), Math.Max(P.V.Dot(b), P.V.Dot(c))) + pad;
                double gu = Math.Max(0.0, Math.Max(auMin - buMax, buMin - auMax));
                double gv = Math.Max(0.0, Math.Max(avMin - bvMax, bvMin - avMax));
                double zCl = Math.Max(qMin, Math.Min(qMax, zMaxPos));
                if (gu * gu + gv * gv + zCl * (zCl - 2.0 * zMaxPos) > pad) return false;
                return true;
            }

            // Measure plain AABB walk
            bool violPlain = tree.FindViolatingTriangle((i, box) => BoxNeedsVisit(i, box, false), TriViolates, bc, ref boxPlain, ref triPlain, out witnessTri);
            // Measure metadata-pruned AABB walk (same mathematical answer!)
            tree.FindViolatingTriangle((i, box) => BoxNeedsVisit(i, box, true), TriViolates, bc, ref boxMeta, ref triMeta, out _);
            return !violPlain;
        }

        static bool CheckSingleTriDominanceFixed(
            DMesh3 mesh, CountingTree tree, int tid, Vector3d pStar, Vector3d nB,
            AxisAlignedBox3d B, Vector3d[] corners, double uMax, double delta,
            ref long boxPlain, ref long triPlain, ref long boxMeta, ref long triMeta)
        {
            double uMaxSq = uMax * uMax;
            Index3i tv = mesh.GetTriangle(tid);
            Index3i te = mesh.GetTriEdges(tid);

            bool BoxNeedsVisit(int iBox, AxisAlignedBox3d A)
            {
                if (BalancedOctree.BoxBoxLowerSq(B, A) > uMaxSq) return false;
                Vector3d ac = A.Center, ae = A.Extents;
                double maxProj = nB.Dot(ac - pStar) + Math.Abs(nB.x) * ae.x + Math.Abs(nB.y) * ae.y + Math.Abs(nB.z) * ae.z;
                if (maxProj < -delta) return false;
                return true;
            }

            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            bool TriViolates(int ti)
            {
                if (ti == tid) return false;
                mesh.GetTriVertices(ti, ref a, ref b, ref c);
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a, b); tb.Contain(c);
                if (BalancedOctree.BoxBoxLowerSq(B, tb) > uMaxSq) return false;
                double mp = Math.Max(nB.Dot(a - pStar), Math.Max(nB.Dot(b - pStar), nB.Dot(c - pStar)));
                if (mp < -delta) return false;

                // FIXED Attack B Killer 3: edge-adjacent pruning MUST verify slab containment 0 <= (x-a).e <= |b-a|!
                for (int j = 0; j < 3; ++j) {
                    Index2i et = mesh.GetEdgeT(te[j]);
                    if (et.a == ti || et.b == ti) {
                        Index2i ev = mesh.GetEdgeV(te[j]);
                        Vector3d ea = mesh.GetVertex(ev.a), eb = mesh.GetVertex(ev.b);
                        Vector3d edir = eb - ea;
                        double elen = edir.Length;
                        if (elen <= 1e-12) return true;
                        edir /= elen;
                        // Require slab containment of ALL 8 corners of B along shared edge [ea, eb]!
                        for (int ci = 0; ci < 8; ++ci) {
                            double proj = (corners[ci] - ea).Dot(edir);
                            if (proj < 0.0 || proj > elen) return true; // fails slab -> cannot prune obtuse adj!
                        }
                        int ov = IndexUtil.find_tri_other_vtx(ev.a, ev.b, mesh.GetTriangle(ti));
                        Vector3d into = mesh.GetVertex(ov) - ea;
                        Vector3d wAdj = into - into.Dot(edir) * edir;
                        double wLen = wAdj.Length;
                        if (wLen <= 1e-12) return true;
                        wAdj /= wLen;
                        bool allLe0 = true;
                        for (int ci = 0; ci < 8; ++ci)
                            if ((corners[ci] - ea).Dot(wAdj) > -1e-12) { allLe0 = false; break; }
                        if (allLe0) return false; // proven u_{ti}(x) >= u_e(x) >= u_{tid}(x) on B!
                    }
                }
                return true;
            }

            long bp = boxPlain, tp = triPlain;
            bool viol = tree.FindViolatingTriangle(BoxNeedsVisit, TriViolates, B.Center, ref boxPlain, ref triPlain, out _);
            boxMeta += (boxPlain - bp);
            triMeta += (triPlain - tp);
            return !viol;
        }
    }
}
