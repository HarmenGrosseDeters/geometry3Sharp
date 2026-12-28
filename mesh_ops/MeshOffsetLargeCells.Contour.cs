// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    internal partial class LargeCellContour
    {
        struct OctreeEdge
        {
            public int Fx, Fy, Fz;
            public byte Axis;
            public byte Level;
            public bool StartInside;
            public OctreeLeaf Q0, Q1, Q2, Q3;
        }

        struct OctreeEdgeKey : IEquatable<OctreeEdgeKey>
        {
            public long Node;
            public int Code; // Axis + 4 * Level
            public OctreeEdgeKey(int fx, int fy, int fz, int axis, int level)
            {
                Node = OctreeKey.Pack3(fx, fy, fz);
                Code = axis | (level << 2);
            }
            public bool Equals(OctreeEdgeKey o) => Node == o.Node && Code == o.Code;
            public override bool Equals(object o) => o is OctreeEdgeKey k && Equals(k);
            public override int GetHashCode() { unchecked { return Node.GetHashCode() * 31 + Code; } }
        }

        struct FaceVertexKey : IEquatable<FaceVertexKey>
        {
            public long Node;
            public int Code; // Normal + 4 * Level + 64 * Seg (collision-free across ALL levels!)
            public FaceVertexKey(int fx, int fy, int fz, int normal, int level, int seg)
            {
                Node = OctreeKey.Pack3(fx, fy, fz);
                Code = normal | (level << 2) | (seg << 6);
            }
            public bool Equals(FaceVertexKey o) => Node == o.Node && Code == o.Code;
            public override bool Equals(object o) => o is FaceVertexKey k && Equals(k);
            public override int GetHashCode() { unchecked { return Node.GetHashCode() * 31 + Code; } }
        }

        struct PatchVertexData
        {
            public Vector3d Pos, Mass, Plane, Centroid, EdgeCentroid;
            public bool SlabOk;
        }

        sealed class QefScratch
        {
            public readonly SymmetricEigenSolver Solver = new SymmetricEigenSolver(3, 64);
            public readonly bool[] Inside = new bool[8];
            public readonly int[] Parent = new int[8];
            public readonly List<int> Keys = new List<int>(4);
            public readonly List<int> Edges = new List<int>(16);
        }

        // CCW quadrant offsets around +Axis (matches DualContouring.cs line 982)
        static readonly int[] EdgeDu = { -1, 0, 0, -1 };
        static readonly int[] EdgeDv = { -1, -1, 0, 0 };

        static readonly Index2i[] CubeEdgeCorners = MakeCubeEdges();
        static readonly Index4i[] CubeFaces = MakeCubeFaces();

        static int LocalCorner(int axis, int ca, int cu, int cv)
        {
            int[] c = new int[3];
            c[axis] = ca; c[(axis + 1) % 3] = cu; c[(axis + 2) % 3] = cv;
            return c[0] + 2 * c[1] + 4 * c[2];
        }

        static Index2i[] MakeCubeEdges()
        {
            var edges = new Index2i[12];
            for (int axis = 0; axis < 3; ++axis)
                for (int lv = 0; lv < 2; ++lv)
                    for (int lu = 0; lu < 2; ++lu)
                        edges[axis * 4 + lu + 2 * lv] = new Index2i(LocalCorner(axis, 0, lu, lv), LocalCorner(axis, 1, lu, lv));
            return edges;
        }

        static Index4i[] MakeCubeFaces()
        {
            var faces = new Index4i[6];
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side)
                    faces[2 * axis + side] = new Index4i(
                        LocalCorner(axis, side, 0, 0), LocalCorner(axis, side, 1, 0),
                        LocalCorner(axis, side, 1, 1), LocalCorner(axis, side, 0, 1));
            return faces;
        }

        static int EdgeLocalIndex(int axis, int q) => axis * 4 + (-EdgeDu[q]) + 2 * (-EdgeDv[q]);

        static int FindRoot(int[] parent, int i)
        {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        }
        static void UnionSet(int[] parent, int a, int b) => parent[FindRoot(parent, a)] = FindRoot(parent, b);

        // =========================================================================
        // Dual contouring of the octree (MESH_OFFSET_LARGER_CELLS.md, section 3)
        // =========================================================================
        internal Func<int, int, int, int, bool> NoFitForTests;                      // (the node and the level of an edge) its polygon counts as one that did not fit
        internal readonly List<Vector3i> NotManifoldAt = new List<Vector3i>();      // (of the last contour) the grid nodes at the edges whose polygon did not fit into the mesh

        DMesh3 ContourOctree(
            DMesh3 inputMesh, SlabAABBTree tree, AdaptiveOctree octree,
            double d, double ad, double h, double tauSlab,
            Dictionary<long, sbyte> nodeSigns, Dictionary<long, double> nodeFields,
            out List<TriCertMeta> triMeta, out int nonManifoldTriangles, out bool selfIntersectionFree, HashSet<Vector3i> blocks = null)
        {
            // blocks: only the crossings of cells in these are contoured, so the mesh is open and wrong at their rim
            Func<OctreeLeaf, bool> within = (leaf) => blocks == null || blocks.Contains(new Vector3i((leaf.I << leaf.Level) >> BlockLevel, (leaf.J << leaf.Level) >> BlockLevel, (leaf.L << leaf.Level) >> BlockLevel));
            if (blocks != null || SmallCells != null) foreach (OctreeLeaf leaf in octree.AllLeaves()) leaf.DenseIdx = -1;      // (that of the contour before)
            var metaList = new List<TriCertMeta>();
            triMeta = metaList;
            nonManifoldTriangles = 0; NotManifoldAt.Clear();
            selfIntersectionFree = false;
            double sideWant = d > 0 ? 1.0 : -1.0;
            double cap = ad + 2.0 * h;

            var cSw = System.Diagnostics.Stopwatch.StartNew();
            // 1. Ensure all 8 corners of every SlabLeaf are cached in nodeSigns (read-only afterwards!)
            for (int k = 1; k <= octree.MaxLevel; ++k) {
                int span = 1 << k;
                foreach (var kv in octree.ByLevel[k]) {
                    OctreeLeaf leaf = kv.Value;
                    if (leaf.Kind == LeafKind.Empty || !within(leaf)) continue;
                    int fx0 = leaf.I << k, fy0 = leaf.J << k, fz0 = leaf.L << k;
                    for (int q = 0; q < 8; ++q) {
                        int nfx = fx0 + ((q & 1) != 0 ? span : 0);
                        int nfy = fy0 + (((q >> 1) & 1) != 0 ? span : 0);
                        int nfz = fz0 + (((q >> 2) & 1) != 0 ? span : 0);
                        long nk = OctreeKey.Pack3(nfx, nfy, nfz);
                        if (nodeSigns.ContainsKey(nk)) continue;
                        Vector3d p = octree.NodePos(nfx, nfy, nfz);
                        double sv = leaf.PlaneN.Dot(p) - leaf.PlaneAlpha;
                        if (sv > leaf.SlabDelta) { nodeSigns[nk] = -1; continue; }
                        if (sv < -leaf.SlabDelta) { nodeSigns[nk] = 1; continue; }
                        double dsq;
                        int tt = tree.FindNearestTriangle(p, out dsq, cap);
                        double uu = (tt == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
                        double fv = d - sideWant * uu;
                        nodeSigns[nk] = fv > 0 ? (sbyte)1 : (sbyte)-1;
                        nodeFields[nk] = fv;
                    }
                }
            }

            bool NodeInside(int fx, int fy, int fz)
            {
                return nodeSigns.TryGetValue(OctreeKey.Pack3(fx, fy, fz), out sbyte s) && s > 0;
            }

            // 2. Parallel minimal crossing edge enumeration across levels 0..MaxLevel via canonical lowest-quadrant ownership!
            // Each minimal edge e at level k is owned strictly by the FIRST quadrant q in {0..3} with Level == k,
            // guaranteeing every minimal crossing edge is emitted EXACTLY ONCE with zero contention and bit-identical order!
            var crossings = new List<OctreeEdge>();
            int maxX = octree.Nx - 1, maxY = octree.Ny - 1, maxZ = octree.Nz - 1;

            for (int k = 0; k <= octree.MaxLevel; ++k) {
                var levelMap = octree.ByLevel[k];
                if (levelMap.Count == 0) continue;
                var finerMap = k > 0 ? octree.ByLevel[k - 1] : null;
                bool hasFiner = finerMap != null && finerMap.Count > 0;
                var coarserMap = k < octree.MaxLevel ? octree.ByLevel[k + 1] : null;
                bool hasCoarser = coarserMap != null && coarserMap.Count > 0;
                int km = k - 1, kp = k + 1;
                int span = 1 << k;
                int half = span >> 1;
                var leavesAtK = blocks == null ? new List<OctreeLeaf>(levelMap.Values) : levelMap.Values.Where(within).ToList();
                leavesAtK.Sort((a, b) => {
                    int c = a.L.CompareTo(b.L); if (c != 0) return c;
                    c = a.J.CompareTo(b.J); if (c != 0) return c;
                    return a.I.CompareTo(b.I);
                });

                int nL = leavesAtK.Count;
                const int ChunkSz = 512;
                int nChunks = (nL + ChunkSz - 1) / ChunkSz;
                var chunkOut = new List<OctreeEdge>[nChunks];

                Action<int> scanChunk = (ch) => {
                    int start = ch * ChunkSz;
                    int end = Math.Min(nL, start + ChunkSz);
                    var local = new List<OctreeEdge>((end - start) * 2);
                    for (int li = start; li < end; ++li) {
                        OctreeLeaf leaf = leavesAtK[li];
                        if (leaf.Kind == LeafKind.Empty) continue;
                        int fx0 = leaf.I << k, fy0 = leaf.J << k, fz0 = leaf.L << k;

                        int cmask = 0;
                        if (NodeInside(fx0, fy0, fz0)) cmask |= 1;
                        if (NodeInside(fx0 + span, fy0, fz0)) cmask |= 2;
                        if (NodeInside(fx0, fy0 + span, fz0)) cmask |= 4;
                        if (NodeInside(fx0 + span, fy0 + span, fz0)) cmask |= 8;
                        if (NodeInside(fx0, fy0, fz0 + span)) cmask |= 16;
                        if (NodeInside(fx0 + span, fy0, fz0 + span)) cmask |= 32;
                        if (NodeInside(fx0, fy0 + span, fz0 + span)) cmask |= 64;
                        if (NodeInside(fx0 + span, fy0 + span, fz0 + span)) cmask |= 128;
                        leaf.CornerMask = (byte)cmask;
                        if (cmask == 0 || cmask == 255) continue;

                        for (int axis = 0; axis < 3; ++axis) {
                            for (int lv = 0; lv < 2; ++lv)
                            for (int lu = 0; lu < 2; ++lu) {
                                int le = axis * 4 + lu + 2 * lv;
                                Index2i ce = CubeEdgeCorners[le];
                                bool ins0 = ((cmask >> ce.a) & 1) != 0;
                                bool ins1 = ((cmask >> ce.b) & 1) != 0;
                                if (ins0 == ins1) continue;

                                // Which quadrant myQ of this edge is `leaf`?
                                // EdgeDu = {-1, 0, 0, -1}, EdgeDv = {-1, -1, 0, 0} =>
                                // (lu=1,lv=1)->q=0, (lu=0,lv=1)->q=1, (lu=0,lv=0)->q=2, (lu=1,lv=0)->q=3
                                int myQ = (lu == 1) ? (lv == 1 ? 0 : 3) : (lv == 1 ? 1 : 2);

                                int sx = fx0, sy = fy0, sz = fz0;
                                if (axis == 0) { sy += lu * span; sz += lv * span; }
                                else if (axis == 1) { sz += lu * span; sx += lv * span; }
                                else { sx += lu * span; sy += lv * span; }

                                OctreeLeaf q0 = null, q1 = null, q2 = null, q3 = null;
                                bool ownedAndMinimal = true;
                                for (int q = 0; q < 4; ++q) {
                                    OctreeLeaf nb;
                                    if (q == myQ) {
                                        nb = leaf;
                                    } else {
                                        int px = sx, py = sy, pz = sz;
                                        int du = EdgeDu[q], dv = EdgeDv[q];
                                        if (axis == 0) { py += du; pz += dv; }
                                        else if (axis == 1) { pz += du; px += dv; }
                                        else { px += du; py += dv; }
                                        if (px < 0 || py < 0 || pz < 0 || px >= maxX || py >= maxY || pz >= maxZ) { ownedAndMinimal = false; break; }
                                        if (hasFiner) {
                                            if (finerMap.ContainsKey(OctreeKey.Pack3(px >> km, py >> km, pz >> km))) { ownedAndMinimal = false; break; }
                                            int px2 = px + (axis == 0 ? half : 0), py2 = py + (axis == 1 ? half : 0), pz2 = pz + (axis == 2 ? half : 0);
                                            if (finerMap.ContainsKey(OctreeKey.Pack3(px2 >> km, py2 >> km, pz2 >> km))) { ownedAndMinimal = false; break; }
                                        }
                                        if (levelMap.TryGetValue(OctreeKey.Pack3(px >> k, py >> k, pz >> k), out nb)) {
                                            // If an earlier non-empty quadrant q < myQ ALSO has level == k, that quadrant owns this edge!
                                            if (q < myQ && nb.Kind != LeafKind.Empty) { ownedAndMinimal = false; break; }
                                        } else if (!hasCoarser || !coarserMap.TryGetValue(OctreeKey.Pack3(px >> kp, py >> kp, pz >> kp), out nb)) {
                                            nb = octree.FindLeafAtFineCell(px, py, pz);
                                            if (nb == null || nb.Level < k || (nb.Level == k && q < myQ && nb.Kind != LeafKind.Empty)) { ownedAndMinimal = false; break; }
                                        }
                                    }
                                    if (q == 0) q0 = nb;
                                    else if (q == 1) q1 = nb;
                                    else if (q == 2) q2 = nb;
                                    else q3 = nb;
                                }
                                if (!ownedAndMinimal) continue;

                                local.Add(new OctreeEdge {
                                    Fx = sx, Fy = sy, Fz = sz,
                                    Axis = (byte)axis, Level = (byte)k, StartInside = ins0,
                                    Q0 = q0, Q1 = q1, Q2 = q2, Q3 = q3
                                });
                            }
                        }
                    }
                    chunkOut[ch] = local;
                };

                if (UseParallel && nChunks > 1) gParallel.ForIndex(nChunks, scanChunk);
                else for (int ch = 0; ch < nChunks; ++ch) scanChunk(ch);

                for (int ch = 0; ch < nChunks; ++ch) {
                    var local = chunkOut[ch];
                    if (local != null && local.Count > 0) crossings.AddRange(local);
                }
            }

            int nc = crossings.Count;
            PhaseMilliseconds["c_enum"] = cSw.ElapsedMilliseconds; cSw.Restart();
            if (nc == 0) return null;
            if (metaList.Capacity < nc * 2 + 16) metaList.Capacity = nc * 2 + 16;

            // The crossing of an edge, only needed for the vertices of faces: made at the first question, which can come from any thread. In parts by the key, one per thread
            const int IndexParts = 8;
            var edgeIndex = new Lazy<Dictionary<OctreeEdgeKey, int>[]>(() => {
                var parts = new Dictionary<OctreeEdgeKey, int>[IndexParts];
                Action<int> fill = (part) => {
                    var map = new Dictionary<OctreeEdgeKey, int>(nc / IndexParts + 16);
                    for (int i = 0; i < nc; ++i) {
                        OctreeEdge e = crossings[i];
                        if (IndexPart(e.Fx, e.Fy, e.Fz) == part) map[new OctreeEdgeKey(e.Fx, e.Fy, e.Fz, e.Axis, e.Level)] = i;
                    }
                    parts[part] = map;
                };
                if (UseParallel && nc >= 4096) gParallel.ForIndex(IndexParts, fill);
                else for (int part = 0; part < IndexParts; ++part) fill(part);
                return parts;
            });
            int IndexPart(int fx, int fy, int fz) => (fx + 3 * fy + 5 * fz) & (IndexParts - 1);
            bool FindCrossing(int fx, int fy, int fz, int axis, int level, out int ci) => edgeIndex.Value[IndexPart(fx, fy, fz)].TryGetValue(new OctreeEdgeKey(fx, fy, fz, axis, level), out ci);

            // 3. Parallel Hermite evaluation (Slab-Bracketed on SlabLeaf edges, exact regula falsi on Fine edges)
            Vector3d[] hPoints = new Vector3d[nc];
            Vector3d[] hNormals = new Vector3d[nc];

            Action<int> evalHermite = (ci) => {
                OctreeEdge e = crossings[ci];
                int span = 1 << e.Level;
                int ex = e.Fx + (e.Axis == 0 ? span : 0);
                int ey = e.Fy + (e.Axis == 1 ? span : 0);
                int ez = e.Fz + (e.Axis == 2 ? span : 0);
                Vector3d p0 = octree.NodePos(e.Fx, e.Fy, e.Fz);
                Vector3d p1 = octree.NodePos(ex, ey, ez);

                // Pick canonical SlabLeaf (smallest Level >= 1, tie-break by Pack3(I, J, L)) for determinism
                OctreeLeaf bestSlab = null;
                long bestKey = long.MaxValue;
                for (int q = 0; q < 4; ++q) {
                    OctreeLeaf ql = q == 0 ? e.Q0 : q == 1 ? e.Q1 : q == 2 ? e.Q2 : e.Q3;
                    if (ql.Level == 0) continue;
                    long pk = OctreeKey.Pack3(ql.I, ql.J, ql.L);
                    if (bestSlab == null || ql.Level < bestSlab.Level || (ql.Level == bestSlab.Level && pk < bestKey)) {
                        bestSlab = ql;
                        bestKey = pk;
                    }
                }

                Vector3d hp, hn;
                bool ok;
                if (bestSlab != null) {
                    ok = RunSlabBracketedHermite(tree, d, ad, sideWant, cap, p0, p1, e.StartInside,
                        bestSlab.PlaneN, bestSlab.PlaneAlpha, bestSlab.SlabDelta, out hp, out hn);
                } else {
                    double f0 = nodeFields.TryGetValue(OctreeKey.Pack3(e.Fx, e.Fy, e.Fz), out double v0) ? v0 : double.NaN;
                    double f1 = nodeFields.TryGetValue(OctreeKey.Pack3(ex, ey, ez), out double v1) ? v1 : double.NaN;
                    ok = e.StartInside
                        ? MeshOffset.hermite(tree, d, sideWant, cap, p0, p1, f0, f1, out hp, out hn)
                        : MeshOffset.hermite(tree, d, sideWant, cap, p1, p0, f1, f0, out hp, out hn);
                }
                if (!ok) {
                    hp = 0.5 * (p0 + p1);
                    hn = bestSlab != null ? bestSlab.PlaneN : Vector3d.AxisZ;
                }
                hPoints[ci] = hp;
                hNormals[ci] = hn;
            };
            if (UseParallel && nc >= 64) gParallel.ForIndex(nc, evalHermite);
            else for (int ci = 0; ci < nc; ++ci) evalHermite(ci);
            PhaseMilliseconds["c_herm"] = cSw.ElapsedMilliseconds; cSw.Restart();
            if (CancelF()) return null;

            // 4. Gather active leaves and their incident crossing edges in deterministic order
            var activeLeaves = new List<OctreeLeaf>();
            var leafCrossings = new List<List<int>>();
            var fineEdgeCrossings = new List<int[]>(); // non-null for Fine leaves only

            Action<OctreeLeaf, int, int, int> attachEdge = (leaf, ci, axis, q) => {
                if (leaf.DenseIdx < 0) {
                    leaf.DenseIdx = activeLeaves.Count;
                    activeLeaves.Add(leaf);
                    if (leaf.Level == 0) {
                        var arr = new int[12];
                        for (int i = 0; i < 12; ++i) arr[i] = -1;
                        fineEdgeCrossings.Add(arr);
                        leafCrossings.Add(null);
                    } else {
                        fineEdgeCrossings.Add(null);
                        leafCrossings.Add(new List<int>(8));
                    }
                }
                if (leaf.Level == 0) {
                    fineEdgeCrossings[leaf.DenseIdx][EdgeLocalIndex(axis, q)] = ci;
                } else {
                    var list = leafCrossings[leaf.DenseIdx];
                    if (list.Count == 0 || list[list.Count - 1] != ci) {
                        bool dup = false;
                        for (int i = 0; i < list.Count; ++i) if (list[i] == ci) { dup = true; break; }
                        if (!dup) list.Add(ci);
                    }
                }
            };

            for (int ci = 0; ci < nc; ++ci) {
                OctreeEdge e = crossings[ci];
                attachEdge(e.Q0, ci, e.Axis, 0);
                attachEdge(e.Q1, ci, e.Axis, 1);
                attachEdge(e.Q2, ci, e.Axis, 2);
                attachEdge(e.Q3, ci, e.Axis, 3);
            }

            // 5. Parallel QEF vertex placement (marginSize = h, with SlabLeaf projection guard!)
            int nActive = activeLeaves.Count;
            var dcHelper = new DualContouring { QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance };
            var cellPatchesArr = new PatchVertexData[nActive][];
            var fineEdgeGroupsArr = new int[nActive][];
            double qefMargin = dcHelper.QEFCellMargin * h;

            Action<int, QefScratch> placeCell = (idx, sc) => {
                OctreeLeaf leaf = activeLeaves[idx];
                double H = h * (1L << leaf.Level);
                Vector3d cmin = octree.NodePos(leaf.I << leaf.Level, leaf.J << leaf.Level, leaf.L << leaf.Level);

                if (leaf.Level == 0) {
                    int[] edgeCr = fineEdgeCrossings[idx];
                    int nGroups = ComputeFineCellPatches(leaf, edgeCr, NodeInside, sc, out int[] groups);
                    fineEdgeGroupsArr[idx] = groups;
                    var patches = new PatchVertexData[nGroups];
                    Vector3d vcenter = cmin + 0.5 * h * Vector3d.One;
                    for (int g = 0; g < nGroups; ++g) {
                        sc.Edges.Clear();
                        Vector3d centroid = Vector3d.Zero;
                        for (int le = 0; le < 12; ++le) {
                            if (edgeCr[le] >= 0 && groups[le] == g) {
                                int ci = edgeCr[le];
                                sc.Edges.Add(ci);
                                centroid += hPoints[ci];
                            }
                        }
                        if (sc.Edges.Count == 0) {
                            patches[g] = new PatchVertexData { Pos = vcenter, Mass = vcenter, Centroid = vcenter, EdgeCentroid = vcenter, Plane = Vector3d.Zero, SlabOk = true };
                            continue;
                        }
                        centroid /= sc.Edges.Count;
                        Vector3d pos = dcHelper.solve_qef(sc.Solver, cmin, h, sc.Edges, hPoints, hNormals, out Vector3d mass, out Vector3d plane, out _, marginSize: h);
                        Vector3d last = (nGroups == 1) ? vcenter : Vector3d.Lerp(centroid, vcenter, 0.5);
                        ClampToBox(ref last, cmin, h, qefMargin);
                        patches[g] = new PatchVertexData { Pos = pos, Mass = mass, Plane = plane, Centroid = centroid, EdgeCentroid = last, SlabOk = true };
                    }
                    cellPatchesArr[idx] = patches;
                } else {
                    List<int> edges = leafCrossings[idx];
                    Vector3d centroid = Vector3d.Zero;
                    for (int i = 0; i < edges.Count; ++i) centroid += hPoints[edges[i]];
                    centroid /= Math.Max(1, edges.Count);

                    Vector3d pos = dcHelper.solve_qef(sc.Solver, cmin, H, edges, hPoints, hNormals, out Vector3d mass, out Vector3d plane, out _, marginSize: h);
                    Vector3d clampedCentroid = centroid;
                    ClampToBox(ref clampedCentroid, cmin, H, qefMargin);

                    // Enforce SlabLeaf sigma(Pi, etaMax) containment on Pos, Mass, and LastResort!
                    pos = ProjectIntoBoxAndSlab(pos, cmin, H, qefMargin, h, leaf.PlaneN, leaf.PlaneAlpha, leaf.EtaMax, clampedCentroid, out bool okPos);
                    mass = ProjectIntoBoxAndSlab(mass, cmin, H, qefMargin, h, leaf.PlaneN, leaf.PlaneAlpha, leaf.EtaMax, clampedCentroid, out _);
                    Vector3d last = ProjectIntoBoxAndSlab(clampedCentroid, cmin, H, qefMargin, h, leaf.PlaneN, leaf.PlaneAlpha, leaf.EtaMax, clampedCentroid, out _);
                    cellPatchesArr[idx] = new[] {
                        new PatchVertexData { Pos = pos, Mass = mass, Plane = plane, Centroid = centroid, EdgeCentroid = last, SlabOk = okPos }
                    };
                }
            };
            if (UseParallel && nActive >= 64) gParallel.ForRange(nActive, () => new QefScratch(), placeCell);
            else {
                var sc = new QefScratch();
                for (int idx = 0; idx < nActive; ++idx) placeCell(idx, sc);
            }
            PhaseMilliseconds["c_qef"] = cSw.ElapsedMilliseconds; cSw.Restart();
            if (CancelF()) return null;

            // 6. Populate DMesh3 vertices in canonical order
            var mesh = new DMesh3();
            int totalPatches = 0;
            for (int idx = 0; idx < nActive; ++idx)
                totalPatches += cellPatchesArr[idx].Length;
            mesh.ReserveCapacity(totalPatches, 2 * totalPatches);
            var vertexMass = new List<Vector3d>(totalPatches);
            var vertexPlane = new List<Vector3d>(totalPatches);
            var vertexLeaf = new List<OctreeLeaf>(totalPatches);
            var vertexLast = new List<Vector3d>(totalPatches);
            var vertexPatches = new List<int>(totalPatches);

            for (int idx = 0; idx < nActive; ++idx) {
                OctreeLeaf leaf = activeLeaves[idx];
                PatchVertexData[] patches = cellPatchesArr[idx];
                int[] groupVert = new int[patches.Length];
                for (int g = 0; g < patches.Length; ++g) {
                    if (leaf.Level > 0 && !patches[g].SlabOk) leaf.SlabValidForCert = false;
                    groupVert[g] = mesh.AppendVertex(patches[g].Pos);
                    vertexMass.Add(patches[g].Mass);
                    vertexPlane.Add(patches[g].Plane);
                    vertexLeaf.Add(leaf);
                    vertexLast.Add(patches[g].EdgeCentroid);
                    vertexPatches.Add(patches.Length);
                }
                if (leaf.Level == 0) {
                    int[] groups = fineEdgeGroupsArr[idx];
                    int[] ev = new int[12];
                    for (int le = 0; le < 12; ++le) ev[le] = groups[le] >= 0 ? groupVert[groups[le]] : -1;
                    leaf.FineEdgeVertex = ev;
                } else {
                    leaf.SingleVertexId = groupVert[0];
                }
            }

            // 7. Polygon Emission: Ju-Udeshi transition fans & Wang envelope quads
            double areaFloor = UseAreaFloor
                ? MeshOffset.AreaFloorFor(Math.Pow(octree.Nx * h, 2) + Math.Pow(octree.Ny * h, 2) + Math.Pow(octree.Nz * h, 2)) * AreaFloorFactor
                : 0.0;

            var faceVertices = new Dictionary<FaceVertexKey, int>();
            var faceVertexIds = new HashSet<int>();
            var coveredTriangles = new DualContouring.TriangleMarks();
            var transitionVertices = new DualContouring.TriangleMarks();      // (a set of vertex ids)

            int AppendAuxVertex(Vector3d p, OctreeLeaf ownerLeaf)
            {
                int vid = mesh.AppendVertex(p);
                while (vertexMass.Count <= vid) {
                    vertexMass.Add(p); vertexPlane.Add(Vector3d.Zero); vertexLeaf.Add(ownerLeaf); vertexLast.Add(p); vertexPatches.Add(0);
                }
                vertexMass[vid] = p; vertexPlane[vid] = Vector3d.Zero; vertexLeaf[vid] = ownerLeaf; vertexLast[vid] = p; vertexPatches[vid] = 0;
                return vid;
            }

            void RecordTriMeta(int tid, TriCertMeta m)
            {
                while (metaList.Count <= tid) metaList.Add(default(TriCertMeta));
                metaList[tid] = m;
            }

            bool TrySplitQuad(int a, int b, int c, int dd, TriCertMeta meta)
            {
                int t0 = mesh.AppendTriangle(a, b, c);
                if (t0 < 0) return false;
                int t1 = mesh.AppendTriangle(a, c, dd);
                if (t1 < 0) {
                    mesh.RemoveTriangle(t0, false, false);
                    return false;
                }
                RecordTriMeta(t0, meta);
                RecordTriMeta(t1, meta);
                return true;
            }

            // the diagonal whose two triangles agree best, or the one without a degenerate triangle. Reads the mesh only
            bool PreferFirstDiagonal(int v0, int v1, int v2, int v3)
            {
                Vector3d p0 = mesh.GetVertex(v0), p1 = mesh.GetVertex(v1), p2 = mesh.GetVertex(v2), p3 = mesh.GetVertex(v3);
                bool degA = DualContouring.degenerate(p0, p1, p2) || DualContouring.degenerate(p0, p2, p3)
                         || DualContouring.BelowFloor(areaFloor, p0, p1, p2) || DualContouring.BelowFloor(areaFloor, p0, p2, p3);
                bool degB = DualContouring.degenerate(p1, p2, p3) || DualContouring.degenerate(p1, p3, p0)
                         || DualContouring.BelowFloor(areaFloor, p1, p2, p3) || DualContouring.BelowFloor(areaFloor, p1, p3, p0);
                if (degA != degB) return degB;
                return MathUtil.Normal(p0, p1, p2).Dot(MathUtil.Normal(p0, p2, p3)) >= MathUtil.Normal(p1, p2, p3).Dot(MathUtil.Normal(p1, p3, p0));
            }

            sbyte knownSplit = -1;      // the choice for the quad in work, where it was worked out ahead: 1 or 0
            bool AppendQuad(int v0, int v1, int v2, int v3, TriCertMeta meta)
            {
                bool preferA = knownSplit >= 0 ? knownSplit == 1 : PreferFirstDiagonal(v0, v1, v2, v3);
                if (TrySplitQuad(preferA ? v0 : v1, preferA ? v1 : v2, preferA ? v2 : v3, preferA ? v3 : v0, meta)) return true;
                if (TrySplitQuad(preferA ? v1 : v0, preferA ? v2 : v1, preferA ? v3 : v2, preferA ? v0 : v3, meta)) return true;
                return false;
            }

            bool EdgePoint(OctreeEdge e, double t, out Vector3d p)
            {
                int span = 1 << e.Level;
                Vector3d a = octree.NodePos(e.Fx, e.Fy, e.Fz);
                Vector3d b = a; b[e.Axis] += h * span;
                p = a;
                double lo = a[e.Axis], hi = b[e.Axis];
                // (the margin goes by the smallest cell: with that of a large one, points would be moved off flat walls)
                double margin = Math.Min(0.01 * h, 0.01 * (hi - lo));
                p[e.Axis] = (double.IsNaN(t) || double.IsInfinity(t)) ? 0.5 * (lo + hi) : MathUtil.Clamp(t, lo + margin, hi - margin);
                if (!(p[e.Axis] > lo && p[e.Axis] < hi)) p[e.Axis] = 0.5 * (lo + hi);
                return p[e.Axis] > lo && p[e.Axis] < hi;
            }

            double EdgeSurfaceT(OctreeEdge e, Vector3d hp, Vector3d hn)
            {
                Vector3d a = octree.NodePos(e.Fx, e.Fy, e.Fz);
                if (Math.Abs(hn[e.Axis]) > 0.1 * hn.Length) {
                    double t = a[e.Axis] + hn.Dot(hp - a) / hn[e.Axis];
                    if (!double.IsNaN(t) && !double.IsInfinity(t)) return t;
                }
                return hp[e.Axis];
            }

            bool FindFaceEdgeCrossing(Vector3i c0, Vector3i c1, int faceLevel, out int foundCi)
            {
                Vector3i diff = c1 - c0;
                int ax = diff.x != 0 ? 0 : diff.y != 0 ? 1 : 2;
                Vector3i st = diff[ax] > 0 ? c0 : c1;
                int len = Math.Abs(diff[ax]);
                if (FindCrossing(st.x, st.y, st.z, ax, faceLevel, out foundCi)) return true;
                if (faceLevel > 0) {
                    int subLv = faceLevel - 1;
                    int step = 1 << subLv;
                    for (int off = 0; off < len; off += step) {
                        Vector3i s = st; s[ax] += off;
                        if (FindCrossing(s.x, s.y, s.z, ax, subLv, out foundCi)) return true;
                    }
                }
                foundCi = -1;
                return false;
            }

            bool PlaceFaceVertex(Vector3i[] corner, bool[] inside, int normal, int faceLevel, bool ambiguous, int seg,
                Vector3d pA, Vector3d pB, OctreeLeaf slabRef, out Vector3d p)
            {
                int a1 = (normal + 1) % 3, a2 = (normal + 2) % 3;
                Vector3d[] c = new Vector3d[4];
                for (int i = 0; i < 4; ++i) c[i] = octree.NodePos(corner[i].x, corner[i].y, corner[i].z);
                double plane = c[0][normal];

                bool Allowed(Vector3d x)
                {
                    if (!(x[a1] > c[0][a1] && x[a1] < c[2][a1] && x[a2] > c[0][a2] && x[a2] < c[2][a2])) return false;
                    if (!ambiguous) return true;
                    Vector3d b = c[(seg + 1) % 4], dd = c[(seg + 3) % 4];
                    Vector2d vb = new Vector2d(b[a1], b[a2]), vd = new Vector2d(dd[a1], dd[a2]);
                    int sx = ExactPredicates.Orient2d(vb, vd, new Vector2d(x[a1], x[a2]));
                    int sc = ExactPredicates.Orient2d(vb, vd, new Vector2d(c[seg][a1], c[seg][a2]));
                    return sx != 0 && sx == sc;
                }

                bool InSlabIfNeeded(Vector3d x)
                {
                    return slabRef == null || Math.Abs(slabRef.PlaneN.Dot(x) - slabRef.PlaneAlpha) <= slabRef.EtaMax;
                }

                var segEdges = new List<int>(2);
                for (int i = 0; i < 4; ++i) {
                    int j = (i + 1) % 4;
                    if (inside[i] == inside[j]) continue;
                    if (ambiguous && i != seg && j != seg) continue;
                    segEdges.Add(i);
                }

                // 1. In-face 2D QEF from segment's Hermite crossings
                var pts2 = new List<Vector2d>(2);
                var nrm2 = new List<Vector2d>(2);
                var hps = new List<Vector3d>(2);
                for (int si = 0; si < segEdges.Count; ++si) {
                    int i = segEdges[si];
                    if (!FindFaceEdgeCrossing(corner[i], corner[(i + 1) % 4], faceLevel, out int ci)) continue;
                    Vector3d hp = hPoints[ci], hn = hNormals[ci];
                    hps.Add(hp);
                    Vector2d n2 = new Vector2d(hn[a1], hn[a2]);
                    if (n2.Length < 1e-6) continue;
                    pts2.Add(new Vector2d(hp[a1], hp[a2]));
                    nrm2.Add(n2.Normalized);
                }

                double m1 = Math.Min(0.01 * h, 0.01 * (c[2][a1] - c[0][a1]));
                double m2 = Math.Min(0.01 * h, 0.01 * (c[2][a2] - c[0][a2]));

                if (pts2.Count == 2) {
                    Vector2d m = 0.5 * (pts2[0] + pts2[1]);
                    double det = nrm2[0].x * nrm2[1].y - nrm2[0].y * nrm2[1].x;
                    Vector2d x = m;
                    if (Math.Abs(det) > 0.1) {
                        double r0 = nrm2[0].Dot(pts2[0] - m), r1 = nrm2[1].Dot(pts2[1] - m);
                        x = m + new Vector2d((r0 * nrm2[1].y - r1 * nrm2[0].y) / det, (nrm2[0].x * r1 - nrm2[1].x * r0) / det);
                    } else {
                        Vector2d n = (nrm2[0].Dot(nrm2[1]) >= 0 ? nrm2[0] + nrm2[1] : nrm2[0] - nrm2[1]).Normalized;
                        x = m + (0.5 * (n.Dot(pts2[0] - m) + n.Dot(pts2[1] - m))) * n;
                    }
                    p = Vector3d.Zero; p[normal] = plane; p[a1] = x.x; p[a2] = x.y;
                    if (Allowed(p) && InSlabIfNeeded(p)) return true;

                    Vector3d q = p;
                    q[a1] = MathUtil.Clamp(q[a1], c[0][a1] + m1, c[2][a1] - m1);
                    q[a2] = MathUtil.Clamp(q[a2], c[0][a2] + m2, c[2][a2] - m2);
                    if (Allowed(q) && InSlabIfNeeded(q)) { p = q; return true; }

                    Vector3d mp = Vector3d.Zero; mp[normal] = plane; mp[a1] = m.x; mp[a2] = m.y;
                    if (Allowed(mp) && InSlabIfNeeded(mp)) { p = mp; return true; }
                }

                // 2. Segment pA -> pB intersection with face plane (dual edge crossing)
                double da = pA[normal] - plane, db = pB[normal] - plane;
                if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                    double t = da / (da - db);
                    p = pA + t * (pB - pA);
                    p[normal] = plane;
                    if (Allowed(p) && InSlabIfNeeded(p)) return true;
                }

                // 3. Midpoint of the 2 Hermite crossings projected to face plane (always on surface!)
                if (hps.Count == 2) {
                    p = 0.5 * (hps[0] + hps[1]);
                    p[normal] = plane;
                    if (Allowed(p)) return true;
                }

                // 4. Repeat without slab constraint (what is outside of it gets its certificate from band_deviation)
                if (pts2.Count == 2) {
                    Vector3d mp = Vector3d.Zero; mp[normal] = plane;
                    mp[a1] = MathUtil.Clamp(0.5 * (pts2[0].x + pts2[1].x), c[0][a1] + m1, c[2][a1] - m1);
                    mp[a2] = MathUtil.Clamp(0.5 * (pts2[0].y + pts2[1].y), c[0][a2] + m2, c[2][a2] - m2);
                    if (Allowed(mp)) { p = mp; return true; }
                }
                if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                    double t = da / (da - db);
                    p = pA + t * (pB - pA); p[normal] = plane;
                    if (Allowed(p)) return true;
                }
                p = ambiguous ? (c[seg] + c[(seg + 1) % 4] + c[(seg + 3) % 4]) / 3.0 : 0.25 * (c[0] + c[1] + c[2] + c[3]);
                p[normal] = plane;
                return Allowed(p);
            }

            bool SharedFace(OctreeLeaf A, OctreeLeaf B, OctreeEdge e, out Vector3i fmin, out int normal, out int flevel, out bool aIsNeg)
            {
                int sa = 1 << A.Level, sb = 1 << B.Level;
                Vector3i amin = new Vector3i(A.I << A.Level, A.J << A.Level, A.L << A.Level);
                Vector3i bmin = new Vector3i(B.I << B.Level, B.J << B.Level, B.L << B.Level);
                OctreeLeaf small = sa <= sb ? A : B;
                flevel = small.Level;
                fmin = sa <= sb ? amin : bmin;
                normal = -1;
                aIsNeg = true;
                for (int ax = 0; ax < 3; ++ax) {
                    if (ax == e.Axis) continue;
                    if (amin[ax] + sa == bmin[ax]) { normal = ax; fmin[ax] = bmin[ax]; aIsNeg = true; break; }
                    if (bmin[ax] + sb == amin[ax]) { normal = ax; fmin[ax] = amin[ax]; aIsNeg = false; break; }
                }
                return normal >= 0;
            }

            // what the face between two cells around an edge needs, without a change to the mesh; place: also where its vertex goes
            FacePlan PlanFace(OctreeEdge e, OctreeLeaf A, OctreeLeaf B, int vA, int vB, bool place)
            {
                var plan = new FacePlan { Made = true, Kind = -2, Normal = -1, AIsNeg = true };
                if (!SharedFace(A, B, e, out Vector3i fmin, out int normal, out int flevel, out plan.AIsNeg))
                    return plan;
                plan.Normal = (sbyte)normal;
                plan.Plane = octree.Origin[normal] + h * fmin[normal];
                int fsize = 1 << flevel;
                int a1 = (normal + 1) % 3, a2 = (normal + 2) % 3;
                Vector3i d1 = Vector3i.Zero; d1[a1] = fsize;
                Vector3i d2 = Vector3i.Zero; d2[a2] = fsize;
                Vector3i[] corner = { fmin, fmin + d1, fmin + d1 + d2, fmin + d2 };
                bool[] inside = new bool[4];
                int changes = 0;
                for (int i = 0; i < 4; ++i) inside[i] = NodeInside(corner[i].x, corner[i].y, corner[i].z);
                for (int i = 0; i < 4; ++i) if (inside[i] != inside[(i + 1) % 4]) changes++;
                bool ambiguous = changes == 4;

                bool singleA = vertexPatches[vA] == 1, singleB = vertexPatches[vB] == 1;
                bool dual = (A.Level == B.Level) && (!ambiguous || !(singleA && singleB));
                if (dual) { plan.Kind = -1; return plan; }

                int seg = 0;
                if (ambiguous) {
                    int span = 1 << e.Level;
                    Vector3i es = new Vector3i(e.Fx, e.Fy, e.Fz);
                    Vector3i ee = es; ee[e.Axis] += span;
                    seg = -1;
                    for (int i = 0; i < 4 && seg < 0; ++i) {
                        int j = (i + 1) % 4;
                        if (OnSegment(es, corner[i], corner[j]) && OnSegment(ee, corner[i], corner[j]))
                            seg = inside[i] ? i : inside[j] ? j : -1;
                    }
                    if (seg < 0) return plan;
                }

                plan.Kind = 0;
                plan.Key = new FaceVertexKey(fmin.x, fmin.y, fmin.z, normal, flevel, seg);
                if (!place) return plan;

                OctreeLeaf slabRef = null;
                if (A.Level > 0 && B.Level > 0) slabRef = A.SlabDelta <= B.SlabDelta ? A : B;
                else if (A.Level > 0) slabRef = A;
                else if (B.Level > 0) slabRef = B;
                plan.Placed = PlaceFaceVertex(corner, inside, normal, flevel, ambiguous, seg, mesh.GetVertex(vA), mesh.GetVertex(vB), slabRef, out plan.P);
                return plan;
            }

            // the vertex of the face, -1 if it needs none, -2 if it can have none. known: the face as worked out ahead, or not Made
            int GetFaceVertex(FacePlan known, OctreeEdge e, OctreeLeaf A, OctreeLeaf B, int vA, int vB, out int fNormal, out double fPlaneCoord, out bool aIsNeg)
            {
                FacePlan f = known.Made ? known : PlanFace(e, A, B, vA, vB, false);
                fNormal = f.Normal; fPlaneCoord = f.Plane; aIsNeg = f.AIsNeg;
                if (f.Kind < 0) return f.Kind;
                if (faceVertices.TryGetValue(f.Key, out int existing)) return existing;
                if (!known.Made) f = PlanFace(e, A, B, vA, vB, true);
                int vid = f.Placed ? AppendAuxVertex(f.P, A) : -2;
                if (vid >= 0) faceVertexIds.Add(vid);
                faceVertices[f.Key] = vid;
                return vid;
            }

            OctreeLeaf[] polyLeaves = new OctreeLeaf[4];
            int[] poly = new int[4];
            var distinctQ = new List<int>(4);
            var cycleVerts = new List<int>(8);
            var cycleMeta = new List<TriCertMeta>(8);

            QuadPlan[] plans = UseParallel && nc >= PlanLeast ? new QuadPlan[Math.Min(nc, PlanBatch)] : null;
            FacePlan[] facePlans = plans != null ? new FacePlan[4 * plans.Length] : null;
            // What is done with a crossing depends only on the vertices of its cells, which do not move here: it is worked out ahead on several threads, a batch at a time. Quads of four
            // cells of one size without a face vertex get their split, the others (fans) the vertices of their faces. The mesh is built in the order of the crossings as before
            QuadPlan PlanQuad(OctreeEdge e, OctreeLeaf[] cells, int[] ids, int[] around, Vector3d[] corners, int slot)
            {
                var plan = new QuadPlan();
                cells[0] = e.Q0; cells[1] = e.Q1; cells[2] = e.Q2; cells[3] = e.Q3;
                byte level = cells[0].Level;
                bool fan = false;
                int n = 0;
                for (int q = 0; q < 4; ++q) {
                    if (cells[q].Level != level) fan = true;
                    ids[q] = cells[q].Level == 0 ? cells[q].FineEdgeVertex[EdgeLocalIndex(e.Axis, q)] : cells[q].SingleVertexId;
                    if (ids[q] < 0) return plan;
                    if (n == 0 || !ReferenceEquals(cells[around[n - 1]], cells[q])) around[n++] = q;
                }
                if (n > 1 && ReferenceEquals(cells[around[n - 1]], cells[around[0]])) --n;
                if (!fan && n < 4) return plan;
                if (!fan && level == 0)
                    for (int q = 0; q < 4 && !fan; ++q)
                        fan = vertexPatches[ids[q]] == 1 && vertexPatches[ids[(q + 1) % 4]] == 1 && SameLevelFaceAmbiguous(e, cells[q], cells[(q + 1) % 4]);
                if (fan) {
                    for (int i = 0; i < n && n > 1; ++i) {
                        int qa = around[i], qb = around[(i + 1) % n];
                        facePlans[4 * slot + i] = PlanFace(e, cells[qa], cells[qb], ids[qa], ids[qb], true);
                    }
                    plan.Faces = n > 1;
                    return plan;
                }
                plan.Made = true;
                plan.Poly = new Index4i(ids[0], ids[1], ids[2], ids[3]);
                plan.Envelope = ComputeEnvelopeCase(mesh, e, octree, ids, cells, vertexPatches, corners, out plan.Forced);
                plan.Split = -1;
                if (plan.Envelope == EnvNone || plan.Envelope == EnvAny)
                    plan.Split = (sbyte)((e.StartInside ? PreferFirstDiagonal(ids[0], ids[1], ids[2], ids[3]) : PreferFirstDiagonal(ids[0], ids[3], ids[2], ids[1])) ? 1 : 0);
                return plan;
            }
            Vector3d[] quadCorners = new Vector3d[4];

            for (int ci = 0; ci < nc; ++ci) {
                OctreeEdge e = crossings[ci];
                if (plans != null && ci % PlanBatch == 0) {
                    int first = ci, count = Math.Min(nc - ci, PlanBatch);
                    if (octree.MaxLevel > 0) { var made = edgeIndex.Value; }      // (before the threads start, else all wait for one)
                    gParallel.ForIndex((count + PlanPart - 1) / PlanPart, (part) => {
                        var cells = new OctreeLeaf[4]; var ids = new int[4]; var around = new int[4]; var corners = new Vector3d[4];
                        for (int i = part * PlanPart; i < Math.Min(count, (part + 1) * PlanPart); ++i)
                            plans[i] = PlanQuad(crossings[first + i], cells, ids, around, corners, i);
                    });
                }
                QuadPlan plan = plans != null ? plans[ci % PlanBatch] : default(QuadPlan);
                knownSplit = -1;
                polyLeaves[0] = e.Q0; polyLeaves[1] = e.Q1; polyLeaves[2] = e.Q2; polyLeaves[3] = e.Q3;
                byte lev0 = polyLeaves[0].Level;
                if (plan.Made) {
                    for (int q = 0; q < 4; ++q) poly[q] = plan.Poly[q];
                    goto quad;
                }
                bool valid = true;
                bool anyDiffLevel = false;
                for (int q = 0; q < 4; ++q) {
                    OctreeLeaf ql = polyLeaves[q];
                    if (ql.Level != lev0) anyDiffLevel = true;
                    poly[q] = (ql.Level == 0) ? ql.FineEdgeVertex[EdgeLocalIndex(e.Axis, q)] : ql.SingleVertexId;
                    if (poly[q] < 0) valid = false;
                }
                if (!valid) continue;

                // Distinct cells around e in CCW order
                distinctQ.Clear();
                for (int q = 0; q < 4; ++q) {
                    if (distinctQ.Count == 0 || !ReferenceEquals(polyLeaves[distinctQ[distinctQ.Count - 1]], polyLeaves[q]))
                        distinctQ.Add(q);
                }
                if (distinctQ.Count > 1 && ReferenceEquals(polyLeaves[distinctQ[distinctQ.Count - 1]], polyLeaves[distinctQ[0]]))
                    distinctQ.RemoveAt(distinctQ.Count - 1);
                if (distinctQ.Count < 2) continue;

                // Check if any face around e needs a face vertex (SlabLeafs at lev0 >= 1 have 0 ambiguous faces by construction!)
                bool needFan = anyDiffLevel;
                if (!needFan && lev0 == 0 && distinctQ.Count == 4) {
                    for (int i = 0; i < 4 && !needFan; ++i) {
                        int qa = distinctQ[i], qb = distinctQ[(i + 1) % 4];
                        if (vertexPatches[poly[qa]] == 1 && vertexPatches[poly[qb]] == 1) {
                            if (SameLevelFaceAmbiguous(e, polyLeaves[qa], polyLeaves[qb]))
                                needFan = true;
                        }
                    }
                }

                if (needFan) {
                    cycleVerts.Clear();
                    cycleMeta.Clear();
                    bool anyFace = false;
                    bool fanCovered = true;
                    for (int i = 0; i < distinctQ.Count; ++i) {
                        int qa = distinctQ[i], qb = distinctQ[(i + 1) % distinctQ.Count];
                        OctreeLeaf la = polyLeaves[qa], lb = polyLeaves[qb];
                        int va = poly[qa], vb = poly[qb];
                        if (anyDiffLevel) { transitionVertices.Add(va); transitionVertices.Add(vb); }
                        if (vertexPatches[va] != 1 || !StrictlyInLeaf(mesh, octree, va, la)) fanCovered = false;
                        cycleVerts.Add(va);
                        int fv = GetFaceVertex(plan.Faces ? facePlans[4 * (ci % PlanBatch) + i] : default(FacePlan), e, la, lb, va, vb, out int fn, out double fcoord, out bool aIsNeg);
                        if (fv >= 0) {
                            anyFace = true;
                            cycleMeta.Add(new TriCertMeta { LeafCount = 1, L0 = la });
                            cycleVerts.Add(fv);
                            cycleMeta.Add(new TriCertMeta { LeafCount = 1, L0 = lb });
                        } else {
                            if (fv == -2) fanCovered = false; // FaceVertexFailed
                            // Dual face between la and lb inside a fan
                            if (fn >= 0 && la.Level == lb.Level) {
                                cycleMeta.Add(new TriCertMeta {
                                    LeafCount = 2,
                                    L0 = aIsNeg ? la : lb,
                                    L1 = aIsNeg ? lb : la,
                                    Axis0 = (byte)fn,
                                    Plane0 = fcoord
                                });
                            } else {
                                cycleMeta.Add(new TriCertMeta { LeafCount = 0 });
                            }
                        }
                    }

                    if (anyFace || distinctQ.Count == 3) {
                        // the fan around a point on e: crosses nothing if each cell has one vertex, strictly inside
                        int n = cycleVerts.Count;
                        bool onEdge = EdgePoint(e, EdgeSurfaceT(e, hPoints[ci], hNormals[ci]), out Vector3d ve);
                        if (onEdge) {
                            int center = AppendAuxVertex(ve, polyLeaves[0]);
                            var tris = new List<int>(n);
                            bool okFan = true;
                            for (int i = 0; i < n; ++i) {
                                int a = cycleVerts[i], b = cycleVerts[(i + 1) % n];
                                int t = e.StartInside ? mesh.AppendTriangle(a, b, center) : mesh.AppendTriangle(b, a, center);
                                if (t < 0) { okFan = false; break; }
                                tris.Add(t);
                                RecordTriMeta(t, cycleMeta[i]);
                            }
                            if (!okFan) {
                                for (int r = 0; r < tris.Count; ++r) mesh.RemoveTriangle(tris[r], false, false);
                                mesh.RemoveVertex(center, false, false);
                                nonManifoldTriangles += n; NotManifoldAt.Add(new Vector3i(e.Fx, e.Fy, e.Fz));
                            } else if (fanCovered) {
                                for (int r = 0; r < tris.Count; ++r) coveredTriangles.Add(tris[r]);
                            }
                        } else {
                            int[] ord = new int[n];
                            for (int i = 0; i < n; ++i) ord[i] = e.StartInside ? cycleVerts[i] : cycleVerts[n - 1 - i];
                            for (int i = 1; i + 1 < n; ++i) {
                                int t = mesh.AppendTriangle(ord[0], ord[i], ord[i + 1]);
                                if (t < 0) { nonManifoldTriangles++; NotManifoldAt.Add(new Vector3i(e.Fx, e.Fy, e.Fz)); }
                                else RecordTriMeta(t, new TriCertMeta { LeafCount = 0 });
                            }
                        }
                        continue;
                    }
                }

                // Same-level quad (4 distinct cells of same level lev0, no face vertices needed)
            quad:
                TriCertMeta quadMeta;
                if (lev0 > 0) {
                    int uAx = (e.Axis + 1) % 3, vAx = (e.Axis + 2) % 3;
                    Vector3d ePos = octree.NodePos(e.Fx, e.Fy, e.Fz);
                    quadMeta = new TriCertMeta {
                        LeafCount = 4,
                        L0 = polyLeaves[0], L1 = polyLeaves[1], L2 = polyLeaves[2], L3 = polyLeaves[3],
                        Axis0 = (byte)uAx, Axis1 = (byte)vAx,
                        Plane0 = ePos[uAx], Plane1 = ePos[vAx]
                    };
                } else {
                    quadMeta = default(TriCertMeta);
                }

                // Wang's exact envelope criterion (in CCW order before orientation swap!)
                int envelope = plan.Envelope, forcedVert = plan.Forced;
                if (plan.Made) knownSplit = plan.Split;
                else envelope = ComputeEnvelopeCase(mesh, e, octree, poly, polyLeaves, vertexPatches, quadCorners, out forcedVert);
                if (!e.StartInside) {
                    int tmp = poly[1]; poly[1] = poly[3]; poly[3] = tmp;
                }

                int beforeTri = mesh.MaxTriangleID;
                bool covered = false;
                bool okQuad = !(NoFitForTests != null && NoFitForTests(e.Fx, e.Fy, e.Fz, e.Level)) && EmitSameLevelQuad(
                    mesh, e, ci, envelope, forcedVert, poly, hPoints, hNormals, quadMeta, polyLeaves[0],
                    EdgePoint, EdgeSurfaceT, AppendAuxVertex, AppendQuad, TrySplitQuad, RecordTriMeta, out covered);
                if (!okQuad) {
                    nonManifoldTriangles += 2; NotManifoldAt.Add(new Vector3i(e.Fx, e.Fy, e.Fz));
                } else if (covered) {
                    for (int t = beforeTri; t < mesh.MaxTriangleID; ++t)
                        if (mesh.IsTriangle(t)) coveredTriangles.Add(t);
                }
            }

            // Clean up any unused face vertices
            foreach (int fv in new List<int>(faceVertexIds)) {
                if (mesh.IsVertex(fv) && mesh.GetVtxEdgeCount(fv) == 0)
                    mesh.RemoveVertex(fv, false, false);
            }

            PhaseMilliseconds["c_emit"] = cSw.ElapsedMilliseconds; cSw.Restart();

            // 8. Exact Self-Intersection Resolution (same movedTree algorithm as DualContouring.SelfIntersections.cs)
            selfIntersectionFree = ResolveMeshSelfIntersections(
                mesh, octree, h, qefMargin, coveredTriangles, transitionVertices,
                vertexMass, vertexPlane, vertexLeaf, vertexLast, vertexPatches, areaFloor);
            PhaseMilliseconds["c_res"] = cSw.ElapsedMilliseconds;
            cSw.Restart();
            if (selfIntersectionFree && nonManifoldTriangles == 0) MergeThin(mesh, octree, metaList);
            PhaseMilliseconds["c_thin"] = cSw.ElapsedMilliseconds;

            // 9. Safety net: positive signed volume orientation
            if (mesh.TriangleCount > 0 && blocks == null) {
                Vector3d center = mesh.CachedBounds.Center;
                if (MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), (vid) => mesh.GetVertex(vid) - center).x < 0)
                    mesh.ReverseOrientation(false);
            }

            return mesh;
        }

        // The crossing of an edge with the surface, looked for within the slab first; an edge along the slab takes the search without it
        static bool RunSlabBracketedHermite(
            SlabAABBTree tree, double d, double ad, double sideWant, double cap,
            Vector3d p0, Vector3d p1, bool startInside,
            Vector3d n, double alpha, double deltaB,
            out Vector3d point, out Vector3d normal)
        {
            double edgeLen = p0.Distance(p1);
            double denom = n.Dot(p1 - p0);
            if (Math.Abs(denom) <= 1e-6 * edgeLen) {
                return startInside
                    ? MeshOffset.hermite(tree, d, sideWant, cap, p0, p1, double.NaN, double.NaN, out point, out normal)
                    : MeshOffset.hermite(tree, d, sideWant, cap, p1, p0, double.NaN, double.NaN, out point, out normal);
            }
            double np0 = n.Dot(p0);
            double tStar = (alpha - np0) / denom;
            double tA = (alpha - deltaB - np0) / denom;
            double tB = (alpha + deltaB - np0) / denom;
            double tLo = Math.Max(0.0, Math.Min(tA, tB));
            double tHi = Math.Min(1.0, Math.Max(tA, tB));
            if (!(tLo < tHi)) {
                return startInside
                    ? MeshOffset.hermite(tree, d, sideWant, cap, p0, p1, double.NaN, double.NaN, out point, out normal)
                    : MeshOffset.hermite(tree, d, sideWant, cap, p1, p0, double.NaN, double.NaN, out point, out normal);
            }
            tStar = MathUtil.Clamp(tStar, tLo, tHi);

            Vector3d pt = Vector3d.Lerp(p0, p1, tStar);
            double dsq;
            int tid = tree.FindNearestTriangle(pt, out dsq);
            double fStar = d - sideWant * Math.Sqrt(dsq);
            if (Math.Abs(fStar) <= 1e-12 * ad && tid != DMesh3.InvalidID) {
                point = pt;
                DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(tree.Mesh, tid, point);
                Vector3d dir = point - dist.TriangleClosest;
                double l = dir.Length;
                if (l > 0) {
                    normal = (sideWant / l) * dir;
                    return true;
                }
            }

            // F = d - sd decreases as n.x increases (for both d > 0 and d < 0), so dF/dt has opposite sign to denom
            bool fIncWithT = denom < 0;
            double tOther = ((fStar > 0) == fIncWithT) ? tLo : tHi;
            Vector3d pOther = Vector3d.Lerp(p0, p1, tOther);
            tree.FindNearestTriangle(pOther, out dsq);
            double fOther = d - sideWant * Math.Sqrt(dsq);
            if ((fStar > 0) != (fOther > 0)) {
                return (fStar > 0)
                    ? MeshOffset.hermite(tree, d, sideWant, cap, pt, pOther, fStar, fOther, out point, out normal)
                    : MeshOffset.hermite(tree, d, sideWant, cap, pOther, pt, fOther, fStar, out point, out normal);
            }
            // Bracket fell slightly outside [tLo, tHi] due to numerical boundary: fall back cleanly to full edge!
            return startInside
                ? MeshOffset.hermite(tree, d, sideWant, cap, p0, p1, double.NaN, double.NaN, out point, out normal)
                : MeshOffset.hermite(tree, d, sideWant, cap, p1, p0, double.NaN, double.NaN, out point, out normal);
        }

        static int ComputeFineCellPatches(OctreeLeaf leaf, int[] edgeCr, Func<int, int, int, bool> nodeInside, QefScratch sc, out int[] groups)
        {
            bool[] inside = sc.Inside;
            int[] parent = sc.Parent;
            List<int> keys = sc.Keys;
            keys.Clear();
            for (int lc = 0; lc < 8; ++lc) {
                inside[lc] = nodeInside(leaf.I + (lc & 1), leaf.J + ((lc >> 1) & 1), leaf.L + ((lc >> 2) & 1));
                parent[lc] = lc;
            }
            for (int le = 0; le < 12; ++le) {
                Index2i ce = CubeEdgeCorners[le];
                if (inside[ce.a] == inside[ce.b]) UnionSet(parent, ce.a, ce.b);
            }
            for (int f = 0; f < 6; ++f) {
                Index4i fc = CubeFaces[f];
                if (inside[fc.a] == inside[fc.c] && inside[fc.b] == inside[fc.d] && inside[fc.a] != inside[fc.b]) {
                    if (inside[fc.a]) UnionSet(parent, fc.b, fc.d);
                    else UnionSet(parent, fc.a, fc.c);
                }
            }
            groups = new int[12];
            for (int le = 0; le < 12; ++le) {
                groups[le] = -1;
                if (edgeCr[le] < 0) continue;
                Index2i ce = CubeEdgeCorners[le];
                int cin = inside[ce.a] ? ce.a : ce.b, cout = inside[ce.a] ? ce.b : ce.a;
                int key = FindRoot(parent, cin) * 8 + FindRoot(parent, cout);
                int g = keys.IndexOf(key);
                if (g < 0) { g = keys.Count; keys.Add(key); }
                groups[le] = g;
            }
            return keys.Count;
        }

        static void ClampToBox(ref Vector3d p, Vector3d cmin, double size, double margin)
        {
            double loX = cmin.x + margin, hiX = cmin.x + size - margin;
            double loY = cmin.y + margin, hiY = cmin.y + size - margin;
            double loZ = cmin.z + margin, hiZ = cmin.z + size - margin;
            p.x = (loX <= hiX && !double.IsNaN(p.x)) ? MathUtil.Clamp(p.x, loX, hiX) : (cmin.x + 0.5 * size);
            p.y = (loY <= hiY && !double.IsNaN(p.y)) ? MathUtil.Clamp(p.y, loY, hiY) : (cmin.y + 0.5 * size);
            p.z = (loZ <= hiZ && !double.IsNaN(p.z)) ? MathUtil.Clamp(p.z, loZ, hiZ) : (cmin.z + 0.5 * size);
        }

        static Vector3d ProjectIntoBoxAndSlab(
            Vector3d p, Vector3d cmin, double H, double margin, double h,
            Vector3d n, double alpha, double etaMax, Vector3d fallbackCentroid, out bool insideSlab)
        {
            double loX = cmin.x + margin, hiX = cmin.x + H - margin;
            double loY = cmin.y + margin, hiY = cmin.y + H - margin;
            double loZ = cmin.z + margin, hiZ = cmin.z + H - margin;
            bool InStrictBox(Vector3d v) => v.x > cmin.x && v.x < cmin.x + H && v.y > cmin.y && v.y < cmin.y + H && v.z > cmin.z && v.z < cmin.z + H;
            bool InMarginBox(Vector3d v) => v.x >= loX && v.x <= hiX && v.y >= loY && v.y <= hiY && v.z >= loZ && v.z <= hiZ;

            if (InMarginBox(p) && Math.Abs(n.Dot(p) - alpha) <= etaMax) { insideSlab = true; return p; }

            Vector3d c = p;
            ClampToBox(ref c, cmin, H, margin);
            if (Math.Abs(n.Dot(c) - alpha) <= etaMax) { insideSlab = true; return c; }

            // Orthogonal projection onto midplane alpha, clamped to box
            double s = n.Dot(c) - alpha;
            Vector3d p2 = c - s * n;
            ClampToBox(ref p2, cmin, H, margin);
            if (Math.Abs(n.Dot(p2) - alpha) <= etaMax) { insideSlab = true; return p2; }

            // Crossing centroid (always on L inside B!), clamped with margin then tiny margin
            Vector3d p3 = fallbackCentroid;
            ClampToBox(ref p3, cmin, H, margin);
            if (Math.Abs(n.Dot(p3) - alpha) <= etaMax) { insideSlab = true; return p3; }

            double tinyMargin = 1e-4 * h;
            Vector3d p4 = fallbackCentroid - (n.Dot(fallbackCentroid) - alpha) * n;
            ClampToBox(ref p4, cmin, H, tinyMargin);
            if (InStrictBox(p4) && Math.Abs(n.Dot(p4) - alpha) <= etaMax) { insideSlab = true; return p4; }

            insideSlab = false;
            return c;
        }

        static bool OnSegment(Vector3i n, Vector3i a, Vector3i b)
        {
            for (int k = 0; k < 3; ++k)
                if (n[k] < Math.Min(a[k], b[k]) || n[k] > Math.Max(a[k], b[k])) return false;
            return true;
        }

        static bool SameLevelFaceAmbiguous(OctreeEdge e, OctreeLeaf A, OctreeLeaf B)
        {
            // Called only for lev0 == 0 (Fine) same-level faces: sa == 1, e.Level == 0!
            if (A.Level != 0 || e.Level != 0) return true;
            int ax0 = A.I, ay0 = A.J, az0 = A.L;
            int bx0 = B.I, by0 = B.J, bz0 = B.L;
            int w = -1;
            if (e.Axis != 0 && ax0 == bx0) w = 0;
            else if (e.Axis != 1 && ay0 == by0) w = 1;
            else if (e.Axis != 2 && az0 == bz0) w = 2;
            if (w < 0) return true;
            int aw = (w == 0) ? ax0 : (w == 1 ? ay0 : az0);
            int sw = (w == 0) ? e.Fx : (w == 1 ? e.Fy : e.Fz);
            int step = (aw < sw) ? -1 : 1;
            int dx = e.Fx - ax0 + (w == 0 ? step : 0);
            int dy = e.Fy - ay0 + (w == 1 ? step : 0);
            int dz = e.Fz - az0 + (w == 2 ? step : 0);
            byte mask = A.CornerMask;
            int b0 = dx | (dy << 1) | (dz << 2);
            bool i0 = e.StartInside;
            bool j0 = ((mask >> b0) & 1) != 0;
            if (j0 == i0) return false;
            int b1 = b0 | (1 << e.Axis);
            bool j1 = ((mask >> b1) & 1) != 0;
            return j1 == i0; // since i1 = !i0 and j0 = !i0, alternation iff j1 == i0!
        }

        static bool StrictlyInLeaf(DMesh3 mesh, AdaptiveOctree octree, int vid, OctreeLeaf L)
        {
            int span = 1 << L.Level;
            Vector3d lo = octree.NodePos(L.I << L.Level, L.J << L.Level, L.L << L.Level);
            Vector3d hi = lo + (octree.H * span) * Vector3d.One;
            Vector3d p = mesh.GetVertex(vid);
            return p.x > lo.x && p.x < hi.x && p.y > lo.y && p.y < hi.y && p.z > lo.z && p.z < hi.z;
        }

        const int PlanPart = 512;                       // polygons handed to a thread at once
        internal static int PlanBatch = 1 << 14;
        internal static int PlanLeast = 4096;           // with fewer crossings the polygons are worked out one by one (changed by tests only)
        // Made: a quad, all of it known; Faces: a fan whose faces are known
        struct QuadPlan { public bool Made, Faces; public Index4i Poly; public int Envelope, Forced; public sbyte Split; }

        // Kind 0: a vertex in the face, at P if Placed; -1: none needed; -2: none possible
        struct FacePlan { public bool Made, Placed, AIsNeg; public sbyte Kind, Normal; public FaceVertexKey Key; public double Plane; public Vector3d P; }

        const int EnvNone = -2, EnvAny = -1, EnvEdgeVertex = 4;

        static int ComputeEnvelopeCase(
            DMesh3 mesh, OctreeEdge e, AdaptiveOctree octree, int[] poly, OctreeLeaf[] leaves,
            List<int> vertexPatches, Vector3d[] v, out int forcedVert)
        {
            forcedVert = -1;
            for (int q = 0; q < 4; ++q) {
                if (vertexPatches[poly[q]] != 1) return EnvNone;
                for (int r = q + 1; r < 4; ++r)
                    if (poly[q] == poly[r]) return EnvNone;
                OctreeLeaf L = leaves[q];
                int span = 1 << L.Level;
                Vector3d lo = octree.NodePos(L.I << L.Level, L.J << L.Level, L.L << L.Level);
                Vector3d hi = lo + (octree.H * span) * Vector3d.One;
                Vector3d p = mesh.GetVertex(poly[q]);
                for (int k = 0; k < 3; ++k)
                    if (!(p[k] > lo[k] && p[k] < hi[k])) return EnvNone;
            }
            for (int q = 0; q < 4; ++q) v[q] = mesh.GetVertex(poly[q]);
            int spanE = 1 << e.Level;
            Vector3d eA = octree.NodePos(e.Fx, e.Fy, e.Fz);
            Vector3d eB = eA; eB[e.Axis] += octree.H * spanE;
            int concave = DualContouring.ConcaveEnvelopeVertices(v, eA, eB, out int concaveAt, out bool onPlane);
            if (onPlane || concave >= 2) return EnvEdgeVertex;
            if (concave == 0) return EnvAny;
            forcedVert = poly[concaveAt];
            return concaveAt;
        }

        delegate bool EdgePointDelegate(OctreeEdge e, double t, out Vector3d p);
        delegate bool AppendQuadDelegate(int v0, int v1, int v2, int v3, TriCertMeta meta);
        delegate bool TrySplitQuadDelegate(int a, int b, int c, int d, TriCertMeta meta);

        static bool EmitSameLevelQuad(
            DMesh3 mesh, OctreeEdge e, int ci, int envelope, int forcedVert, int[] poly,
            Vector3d[] hPoints, Vector3d[] hNormals, TriCertMeta meta, OctreeLeaf ownerLeaf,
            EdgePointDelegate edgePoint, Func<OctreeEdge, Vector3d, Vector3d, double> edgeSurfaceT,
            Func<Vector3d, OctreeLeaf, int> appendAux, AppendQuadDelegate appendQuad, TrySplitQuadDelegate trySplit,
            Action<int, TriCertMeta> recordMeta, out bool covered)
        {
            covered = false;
            if (envelope == EnvNone)
                return appendQuad(poly[0], poly[1], poly[2], poly[3], meta);
            if (envelope == EnvAny) {
                if (!appendQuad(poly[0], poly[1], poly[2], poly[3], meta)) return false;
                covered = true;
                return true;
            }
            if (envelope != EnvEdgeVertex) {
                int j = Array.IndexOf(poly, forcedVert);
                if (j >= 0 && trySplit(poly[j], poly[(j + 1) % 4], poly[(j + 2) % 4], poly[(j + 3) % 4], meta)) {
                    covered = true;
                    return true;
                }
            }
            if (!edgePoint(e, edgeSurfaceT(e, hPoints[ci], hNormals[ci]), out Vector3d ve))
                return appendQuad(poly[0], poly[1], poly[2], poly[3], meta);
            int vid = appendAux(ve, ownerLeaf);
            int[] tris = new int[4];
            for (int i = 0; i < 4; ++i) {
                tris[i] = mesh.AppendTriangle(poly[i], poly[(i + 1) % 4], vid);
                if (tris[i] < 0) {
                    for (int k = 0; k < i; ++k) mesh.RemoveTriangle(tris[k], false, false);
                    mesh.RemoveVertex(vid, false, false);
                    return appendQuad(poly[0], poly[1], poly[2], poly[3], meta);
                }
                recordMeta(tris[i], meta);
            }
            covered = true;
            return true;
        }

        // Exact self-intersection resolution (parallel movedTree solver matching DualContouring.SelfIntersections.cs)
        bool ResolveMeshSelfIntersections(
            DMesh3 mesh, AdaptiveOctree octree, double h, double qefMargin,
            DualContouring.TriangleMarks coveredTriangles, DualContouring.TriangleMarks transitionVertices,
            List<Vector3d> vertexMass, List<Vector3d> vertexPlane,
            List<OctreeLeaf> vertexLeaf, List<Vector3d> vertexLast, List<int> vertexPatches, double areaFloor)
        {
            // Triangles below the area floor are removed like crossings (as DualContouring.MoveNeedles): their vertices move in their cells until none is left. If that fails,
            // the result is the one without it, and Compute() starts anew on another grid
            List<int> thin = MoveNeedles && areaFloor > 0 ? new List<int>() : null;
            if (thin != null)
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i it = mesh.GetTriangle(t);
                    if (DualContouring.BelowFloor(areaFloor, mesh.GetVertex(it.a), mesh.GetVertex(it.b), mesh.GetVertex(it.c))) thin.Add(t);
                }
            NeedlesFound = thin != null ? thin.Count : 0;
            NeedlesRemoved = false;
            if (NeedlesFound > 0) {
                var before = new Dictionary<int, Vector3d>();
                NeedlesRemoved = ResolveRounds(mesh, octree, h, qefMargin, coveredTriangles, transitionVertices, vertexMass, vertexPlane, vertexLeaf, vertexLast, vertexPatches, areaFloor, thin, before);
                if (NeedlesRemoved) return true;
                foreach (var kv in before) mesh.SetVertex(kv.Key, kv.Value);
            }
            return ResolveRounds(mesh, octree, h, qefMargin, coveredTriangles, transitionVertices, vertexMass, vertexPlane, vertexLeaf, vertexLast, vertexPatches, areaFloor, null, null);
        }

        /// <summary> (measurements) false: a triangle below the area floor always starts the computation anew </summary>
        internal static bool MoveNeedles = true;
        internal static double AreaFloorFactor = 1;      // (tests) needles are rare on small grids: a larger limit finds more
        internal int NeedlesFound;
        internal bool NeedlesRemoved;

        bool ResolveRounds(
            DMesh3 mesh, AdaptiveOctree octree, double h, double qefMargin,
            DualContouring.TriangleMarks coveredTriangles, DualContouring.TriangleMarks transitionVertices,
            List<Vector3d> vertexMass, List<Vector3d> vertexPlane,
            List<OctreeLeaf> vertexLeaf, List<Vector3d> vertexLast, List<int> vertexPatches, double areaFloor, List<int> thin, Dictionary<int, Vector3d> before)
        {
            const int MaxResolveRounds = 10;
            const double MaxMovedShare = 0.1;

            var candidates = new HashSet<int>();
            foreach (int t in mesh.TriangleIndices())
                if (!coveredTriangles.Contains(t))
                    candidates.Add(t);
            if (thin != null) candidates.UnionWith(thin);
            if (candidates.Count == 0) return true;

            var tree = new DMeshAABBTree3(mesh, true);
            var moved = new Dictionary<int, Vector3d>();
            var movedTris = new HashSet<int>();
            int[] movedIDs = null;
            DMeshAABBTree3 movedTree = null;

            Vector3d Position(int v) => moved.TryGetValue(v, out Vector3d q) ? q : mesh.GetVertex(v);

            void WriteMoved()
            {
                foreach (var kv in moved) {
                    if (before != null && !before.ContainsKey(kv.Key)) before[kv.Key] = mesh.GetVertex(kv.Key);
                    mesh.SetVertex(kv.Key, kv.Value);
                }
                moved.Clear();
                movedTris.Clear();
                movedTree = null;
            }

            Vector3d FallbackPos(int v)
            {
                if (!transitionVertices.Contains(v) || vertexPatches[v] == 0)
                    return vertexMass[v];
                Vector3d c = Vector3d.Zero;
                int cnt = 0;
                foreach (int nb in mesh.VtxVerticesItr(v)) { c += Position(nb); cnt++; }
                if (cnt == 0) return vertexMass[v];
                c /= cnt;
                Vector3d pn = vertexPlane[v];
                c -= (c - vertexMass[v]).Dot(pn) * pn;
                OctreeLeaf leaf = vertexLeaf[v];
                double H = h * (1L << leaf.Level);
                Vector3d cmin = octree.NodePos(leaf.I << leaf.Level, leaf.J << leaf.Level, leaf.L << leaf.Level);
                if (leaf.Level > 0)
                    return ProjectIntoBoxAndSlab(c, cmin, H, qefMargin, h, leaf.PlaneN, leaf.PlaneAlpha, leaf.EtaMax, vertexMass[v], out _);
                ClampToBox(ref c, cmin, H, qefMargin);
                return c;
            }

            var moves = new Dictionary<int, int>();
            for (int round = 0; round < MaxResolveRounds; ++round) {
                var moving = new HashSet<int>();
                int pairs = 0;
                object lockObj = new object();
                int[] cand = new int[candidates.Count];
                candidates.CopyTo(cand);

                Action<int> checkCand = (k) => {
                    int ta = cand[k];
                    Index3i ia = mesh.GetTriangle(ta);
                    Triangle3d A = new Triangle3d(Position(ia.a), Position(ia.b), Position(ia.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref A)) return;
                    AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                    var hits = new List<int>();
                    Action<int> test = (tb) => {
                        if (tb == ta || (tb < ta && candidates.Contains(tb))) return;
                        Index3i ib = mesh.GetTriangle(tb);
                        Triangle3d B = new Triangle3d(Position(ib.a), Position(ib.b), Position(ib.c));
                        if (!ExactTriangleIntersection.IsDegenerate(ref B) && ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B))
                            hits.Add(tb);
                    };
                    tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                        NextBoxDF = (b, depth) => b.Intersects(box),
                        NextTriangleF = (tb) => { if (!movedTris.Contains(tb)) test(tb); }
                    });
                    if (movedTree != null) {
                        movedTree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                            NextBoxDF = (b, depth) => b.Intersects(box),
                            NextTriangleF = (k2) => test(movedIDs[k2])
                        });
                    }
                    if (hits.Count > 0) {
                        lock (lockObj) {
                            pairs += hits.Count;
                            moving.Add(ia.a); moving.Add(ia.b); moving.Add(ia.c);
                            for (int hi = 0; hi < hits.Count; ++hi) {
                                Index3i ib = mesh.GetTriangle(hits[hi]);
                                moving.Add(ib.a); moving.Add(ib.b); moving.Add(ib.c);
                            }
                        }
                    }
                };
                if (UseParallel && cand.Length >= 32) gParallel.ForIndex(cand.Length, checkCand);
                else for (int k = 0; k < cand.Length; ++k) checkCand(k);

                var thinCorners = new HashSet<int>();
                if (thin != null)
                    foreach (int t in thin) {
                        Index3i it = mesh.GetTriangle(t);
                        thinCorners.Add(it.a); thinCorners.Add(it.b); thinCorners.Add(it.c);
                    }
                moving.UnionWith(thinCorners);
                if (moving.Count == 0) {
                    WriteMoved();
                    return true;
                }

                // Sort moving vertex IDs so fallback computation order is deterministic (serial == parallel!)
                int[] moveSorted = new int[moving.Count];
                moving.CopyTo(moveSorted);
                Array.Sort(moveSorted);

                var targets = new List<KeyValuePair<int, Vector3d>>(moveSorted.Length);
                for (int mi = 0; mi < moveSorted.Length; ++mi) {
                    int v = moveSorted[mi];
                    moves.TryGetValue(v, out int n);
                    moves[v] = n + 1;
                    Vector3d p = Position(v);
                    Vector3d tgt = (n < 4) ? Vector3d.Lerp(p, FallbackPos(v), 0.5)
                                 : (n < 6) ? FallbackPos(v)
                                           : vertexLast[v];
                    // where the surface cuts only a corner of a cell, all places it could go to are in that corner: a needle then goes away only if the vertex moves into its cell. A
                    // little is enough, and the proof of the distance does not count on the slab of that cell any more
                    if (thinCorners.Contains(v) && vertexPatches[v] > 0 && (n >= 2 || tgt.Distance(p) < 0.001 * h)) {
                        OctreeLeaf leaf = vertexLeaf[v];
                        Vector3d inward = octree.CellCenter(leaf.Level, leaf.I, leaf.J, leaf.L) - p;
                        tgt = p + Math.Min(0.5, 0.01 * h * (1 << Math.Min(n, 4)) / inward.Length) * inward;
                        leaf.SlabValidForCert = false;
                    }
                    targets.Add(new KeyValuePair<int, Vector3d>(v, tgt));
                }
                for (int ti = 0; ti < targets.Count; ++ti)
                    moved[targets[ti].Key] = targets[ti].Value;

                candidates.Clear();
                for (int mi = 0; mi < moveSorted.Length; ++mi)
                    foreach (int tt in mesh.VtxTrianglesItr(moveSorted[mi]))
                        candidates.Add(tt);
                movedTris.UnionWith(candidates);
                if (thin != null) {
                    thin = new List<int>();
                    foreach (int t in candidates) {
                        Index3i it = mesh.GetTriangle(t);
                        if (DualContouring.BelowFloor(areaFloor, Position(it.a), Position(it.b), Position(it.c))) thin.Add(t);
                    }
                }
                if (movedTris.Count > MaxMovedShare * mesh.TriangleCount) {
                    WriteMoved();
                    tree = new DMeshAABBTree3(mesh, true);
                    continue;
                }
                movedIDs = new int[movedTris.Count];
                movedTris.CopyTo(movedIDs);
                Array.Sort(movedIDs);
                var part = new DMesh3();
                for (int i = 0; i < movedIDs.Length; ++i) {
                    Index3i it = mesh.GetTriangle(movedIDs[i]);
                    part.AppendTriangle(part.AppendVertex(Position(it.a)), part.AppendVertex(Position(it.b)), part.AppendVertex(Position(it.c)));
                }
                movedTree = new DMeshAABBTree3(part, true);
            }
            WriteMoved();
            return false;
        }
    }
}
