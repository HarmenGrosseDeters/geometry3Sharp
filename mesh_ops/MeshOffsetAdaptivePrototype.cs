// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Opt-in G7 Step 4 prototype: coarse-to-fine adaptive Euclidean mesh offset using a 2:1-balanced
    /// certified two-sided slab octree (Design C, default MaxCoarseLevel = 2, H &lt;= 4h).
    /// Completely outside <see cref="MeshOffset"/>'s default paths.
    /// </summary>
    public partial class MeshOffsetAdaptivePrototype
    {
        public DMesh3 Mesh;
        public double Distance;
        public double CellSize = 0;
        public double RelativeCellSize = 0.25;
        public double BandTolerance = 0;
        public int MaxBandSplitDepth = 6;
        /// <summary> how much deeper than MaxBandSplitDepth a triangle is split if it has to be: the triangles of large cells are larger than those of MeshOffset, whose depth it is </summary>
        public int MoreDepthForBigCells = 2;
        public int MaxCoarseLevel = 2;
        // (probe #3201: repair on this grid) the grid is given, these cells stay small, and only the first mesh is made, in the frame of the grid
        internal bool FirstMeshOnly; internal double GivenCell; internal Vector3d GivenOrigin; internal DMesh3 FirstMesh; internal AdaptiveOctree FirstGrid;
        internal HashSet<long>[] SmallCells;        // per level
        internal void KeepSmall(IEnumerable<Vector3i> cells, int rings)
        {
            var at = new HashSet<Vector3i>(cells);
            SmallCells = new HashSet<long>[MaxCoarseLevel + 1];
            for (int k = 1; k <= MaxCoarseLevel; ++k) {
                var set = SmallCells[k] = new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (Vector3i c in at) {
                    int x0 = Math.Max(0, c.x - rings) >> k, y0 = Math.Max(0, c.y - rings) >> k, z0 = Math.Max(0, c.z - rings) >> k;
                    for (int l = z0; l <= (c.z + rings) >> k; ++l) for (int j = y0; j <= (c.y + rings) >> k; ++j) for (int i = x0; i <= (c.x + rings) >> k; ++i) set.Add(OctreeKey.Pack3(i, j, l));
                }
            }
        }
        public long MaxStoredNodes = 10000000;
        public int MaxCellRefinements = 2;
        public bool RetryAtSuggestedCell = true;
        public bool CheckMissingSurface = true;
        /// <summary> the check for missing surface proves large pieces at once from the band certificate (MeshOffset.CrossingProof) </summary>
        public bool UseCrossingProof = true;
        public bool UsedCrossingProof;
        public bool UseParallel = true;
        public Func<bool> CancelF = () => false;

        // Outputs matching MeshOffset's reporting contract
        public DMesh3 Result;
        public MeshOffset.Status ResultStatus;
        public bool SelfIntersectionFree;
        public bool BandCertified;
        public double BandDeviation = double.PositiveInfinity;
        public int UncertifiedTriangles;
        public double UsedCellSize;
        public double SuggestedCellSize;
        public int NonManifoldTriangles;
        public int OffsetPointsChecked;
        public int MissingPoints;
        public double MissingDistance;
        public double MissingBound = double.PositiveInfinity;
        public bool SurfaceComplete;
        public int MissingThinPoints;
        public double MissingThinDistance;
        public int OpenPatches;
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();

        // Diagnostics for G7 study/benchmarks
        public long[] LeafCountByLevel;
        public long CollarLeaves;
        public long SlabCertifiedTriangles;
        public long FineBandTriangles;
        public long TransitionRefineSplits;
        public int Attempts;

        internal bool UseAreaFloor = true;
        internal int MaxAttempts = 4;

        static readonly Vector3d[] GridShifts = {
            new Vector3d(0.1371, 0.2713, 0.3891),
            new Vector3d(0.2893, 0.4417, 0.1259),
            new Vector3d(0.4631, 0.0873, 0.3347),
            new Vector3d(0.0911, 0.3769, 0.4723)
        };

        int gridAttempt;
        bool wayBackBroke;

        public MeshOffsetAdaptivePrototype(DMesh3 mesh, double distance)
        {
            Mesh = mesh;
            Distance = distance;
        }

        public bool Compute()
        {
            Func<bool> asked = CancelF;
            bool yes = false;
            Func<bool> kept = () => { if (!yes && asked()) yes = true; return yes; };
            CancelF = kept;
            try { return compute_attempts(); }
            finally { if (CancelF == kept) CancelF = asked; }
        }

        bool compute_attempts()
        {
            AdaptiveSnapshot first = null;
            int attempts = Math.Min(MaxAttempts, GridShifts.Length);
            for (int attempt = 0; attempt < attempts; ++attempt) {
                gridAttempt = attempt;
                wayBackBroke = false;
                bool ok = compute_once();
                Attempts = attempt + 1;
                if (attempt == 0) {
                    if (!(ok && wayBackBroke))
                        return ok;
                    first = new AdaptiveSnapshot(this);
                } else if (ok && SelfIntersectionFree) {
                    return true;
                }
                if (CancelF()) break;
            }
            if (first != null) {
                first.Restore(this);
                return ResultStatus == MeshOffset.Status.Success;
            }
            return ResultStatus == MeshOffset.Status.Success;
        }

        sealed class AdaptiveSnapshot
        {
            readonly MeshOffset.Status status;
            readonly DMesh3 result;
            readonly bool selfFree, bandCert, surfComplete;
            readonly double bandDev, usedCell, sugCell, missDist, missBound, missThinDist;
            readonly int unc, nm, ptsChk, missPts, missThin, openP;
            readonly Dictionary<string, long> phases;
            readonly long[] leaves;
            readonly long collars, slabTris, fineTris, transSplits;

            public AdaptiveSnapshot(MeshOffsetAdaptivePrototype o)
            {
                status = o.ResultStatus; result = o.Result; selfFree = o.SelfIntersectionFree;
                bandCert = o.BandCertified; surfComplete = o.SurfaceComplete;
                bandDev = o.BandDeviation; usedCell = o.UsedCellSize; sugCell = o.SuggestedCellSize;
                missDist = o.MissingDistance; missBound = o.MissingBound; missThinDist = o.MissingThinDistance;
                unc = o.UncertifiedTriangles; nm = o.NonManifoldTriangles; ptsChk = o.OffsetPointsChecked;
                missPts = o.MissingPoints; missThin = o.MissingThinPoints; openP = o.OpenPatches;
                phases = new Dictionary<string, long>(o.PhaseMilliseconds);
                leaves = o.LeafCountByLevel != null ? (long[])o.LeafCountByLevel.Clone() : null;
                collars = o.CollarLeaves; slabTris = o.SlabCertifiedTriangles;
                fineTris = o.FineBandTriangles; transSplits = o.TransitionRefineSplits;
            }

            public void Restore(MeshOffsetAdaptivePrototype o)
            {
                o.ResultStatus = status; o.Result = result; o.SelfIntersectionFree = selfFree;
                o.BandCertified = bandCert; o.SurfaceComplete = surfComplete;
                o.BandDeviation = bandDev; o.UsedCellSize = usedCell; o.SuggestedCellSize = sugCell;
                o.MissingDistance = missDist; o.MissingBound = missBound; o.MissingThinDistance = missThinDist;
                o.UncertifiedTriangles = unc; o.NonManifoldTriangles = nm; o.OffsetPointsChecked = ptsChk;
                o.MissingPoints = missPts; o.MissingThinPoints = missThin; o.OpenPatches = openP;
                o.PhaseMilliseconds = phases; o.LeafCountByLevel = leaves;
                o.CollarLeaves = collars; o.SlabCertifiedTriangles = slabTris;
                o.FineBandTriangles = fineTris; o.TransitionRefineSplits = transSplits;
            }
        }

        void reset_results()
        {
            ResultStatus = MeshOffset.Status.Failed;
            Result = null;
            SelfIntersectionFree = false;
            BandCertified = false;
            BandDeviation = double.PositiveInfinity;
            UncertifiedTriangles = 0;
            UsedCellSize = 0;
            SuggestedCellSize = 0;
            NonManifoldTriangles = 0;
            OffsetPointsChecked = 0;
            MissingPoints = 0;
            MissingDistance = 0;
            MissingBound = double.PositiveInfinity;
            SurfaceComplete = false;
            MissingThinPoints = 0;
            MissingThinDistance = 0;
            OpenPatches = 0;
            LeafCountByLevel = null;
            CollarLeaves = 0;
            SlabCertifiedTriangles = 0;
            FineBandTriangles = 0;
            TransitionRefineSplits = 0;
            PhaseMilliseconds = new Dictionary<string, long>();
        }

        bool fail(MeshOffset.Status st) { ResultStatus = st; return false; }

        static int Exponent(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            return (int)((bits >> 52) & 0x7FF) - 1023;
        }
        static double Pow2(int k) => BitConverter.Int64BitsToDouble((long)(k + 1023) << 52);

        // =========================================================================
        // Internal Octree & Slab AABB Tree data structures
        // =========================================================================
        internal enum LeafKind : byte { Empty = 0, Certified = 1, Collar = 2, Fine = 3 }

        internal sealed class OctreeLeaf
        {
            public byte Level;
            public int I, J, L;
            public LeafKind Kind;
            public Vector3d PlaneN;
            public double PlaneAlpha;
            public double SlabDelta;
            public double EtaMax;
            public bool HasSignChange;
            public bool SlabValidForCert = true;
            public int SeedTriId;

            // Populated during Stage 2 contouring
            public byte CornerMask;
            public int DenseIdx = -1;
            public int SingleVertexId = -1;
            public int[] FineEdgeVertex; // length 12 for Fine leaves
        }

        internal static class OctreeKey
        {
            const int Bits = 20;
            const long Mask = (1L << Bits) - 1;
            public const int MaxAxis = (1 << Bits) - 2;
            public static long Pack(int level, int i, int j, int l)
                => ((long)level << 60) | ((long)l << 40) | ((long)j << 20) | (long)i;
            public static long Pack3(int i, int j, int l)
                => ((long)l << 40) | ((long)j << 20) | (long)i;
            public static int UnpackI(long k) => (int)(k & Mask);
            public static int UnpackJ(long k) => (int)((k >> 20) & Mask);
            public static int UnpackL(long k) => (int)((k >> 40) & Mask);
        }

        internal const int BlockLevel = 2;       // (a leaf is never larger: MaxCoarseLevel of the option)
        internal sealed class AdaptiveOctree
        {
            public readonly Vector3d Origin;
            public readonly double H;
            public readonly int Nx, Ny, Nz;
            public readonly int MaxLevel;
            public readonly Dictionary<long, OctreeLeaf>[] ByLevel;
            readonly HashSet<long> busy16 = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly HashSet<long> busy4 = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly HashSet<long> busy2 = new HashSet<long>(EdgeKeyComparer.Instance);

            public AdaptiveOctree(Vector3d origin, double h, int nx, int ny, int nz, int maxLevel)
            {
                Origin = origin; H = h; Nx = nx; Ny = ny; Nz = nz; MaxLevel = maxLevel;
                ByLevel = new Dictionary<long, OctreeLeaf>[maxLevel + 1];
                for (int k = 0; k <= maxLevel; ++k) ByLevel[k] = new Dictionary<long, OctreeLeaf>(EdgeKeyComparer.Instance);
            }

            public List<OctreeLeaf> Added;      // (where it is set) the leaves added since
            // (blocks of 4 cells) where leaves came or went since it was set
            public HashSet<Vector3i> Changed;
            void Note(OctreeLeaf leaf) { if (Changed != null) Changed.Add(new Vector3i((leaf.I << leaf.Level) >> BlockLevel, (leaf.J << leaf.Level) >> BlockLevel, (leaf.L << leaf.Level) >> BlockLevel)); }
            public void AddLeaf(OctreeLeaf leaf)
            {
                Note(leaf);
                ByLevel[leaf.Level][OctreeKey.Pack3(leaf.I, leaf.J, leaf.L)] = leaf;
                if (Added != null) Added.Add(leaf);
            }

            // the leaves that can touch a finer one only since Added was started: the added leaves, and the leaves one level up around them
            public List<OctreeLeaf>[] AddedAndAround()
            {
                var lists = new List<OctreeLeaf>[MaxLevel + 1];
                var seen = new HashSet<OctreeLeaf>();
                for (int k = 0; k <= MaxLevel; ++k) lists[k] = new List<OctreeLeaf>();
                foreach (OctreeLeaf leaf in Added) {
                    int k = leaf.Level;
                    if (!ByLevel[k].TryGetValue(OctreeKey.Pack3(leaf.I, leaf.J, leaf.L), out OctreeLeaf now) || !ReferenceEquals(now, leaf)) continue;
                    if (seen.Add(leaf)) lists[k].Add(leaf);
                    if (k == MaxLevel) continue;
                    for (int dl = -1; dl <= 1; ++dl) for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) {
                        int i = leaf.I + di, j = leaf.J + dj, l = leaf.L + dl;
                        if (i < 0 || j < 0 || l < 0) continue;
                        if (ByLevel[k + 1].TryGetValue(OctreeKey.Pack3(i >> 1, j >> 1, l >> 1), out OctreeLeaf above) && seen.Add(above)) lists[k + 1].Add(above);
                    }
                }
                return lists;
            }
            public void RemoveLeaf(OctreeLeaf leaf) { Note(leaf); ByLevel[leaf.Level].Remove(OctreeKey.Pack3(leaf.I, leaf.J, leaf.L)); }

            public bool ContainsLeaf(OctreeLeaf leaf)
                => ByLevel[leaf.Level].ContainsKey(OctreeKey.Pack3(leaf.I, leaf.J, leaf.L));

            public AxisAlignedBox3d CellBox(int level, int i, int j, int l)
            {
                double side = H * (1L << level);
                Vector3d mn = new Vector3d(Origin.x + side * i, Origin.y + side * j, Origin.z + side * l);
                return new AxisAlignedBox3d(mn, mn + new Vector3d(side, side, side));
            }

            public Vector3d CellCenter(int level, int i, int j, int l)
            {
                double side = H * (1L << level);
                return new Vector3d(Origin.x + side * (i + 0.5), Origin.y + side * (j + 0.5), Origin.z + side * (l + 0.5));
            }

            public Vector3d NodePos(int fx, int fy, int fz)
                => new Vector3d(Origin.x + H * fx, Origin.y + H * fy, Origin.z + H * fz);

            public OctreeLeaf FindLeafAtFineCell(int fx, int fy, int fz)
            {
                if (fx < 0 || fy < 0 || fz < 0 || fx >= Nx - 1 || fy >= Ny - 1 || fz >= Nz - 1)
                    return null;
                for (int k = 0; k <= MaxLevel; ++k) {
                    if (ByLevel[k].Count == 0) continue;
                    if (ByLevel[k].TryGetValue(OctreeKey.Pack3(fx >> k, fy >> k, fz >> k), out OctreeLeaf leaf))
                        return leaf;
                }
                return null;
            }

            public IEnumerable<OctreeLeaf> AllLeaves()
            {
                for (int k = 0; k <= MaxLevel; ++k)
                    foreach (var kv in ByLevel[k])
                        yield return kv.Value;
            }

            public void Balance2To1(Action<OctreeLeaf, List<OctreeLeaf>> splitLeaf)
            {
                var toSplit = new List<OctreeLeaf>();
                var children = new List<OctreeLeaf>(8);
                for (int k = 0; k <= MaxLevel - 2; ++k) {
                    if (ByLevel[k].Count == 0) continue;
                    var checkedHigher = new HashSet<long>(EdgeKeyComparer.Instance);
                    var seenParents = new HashSet<long>(EdgeKeyComparer.Instance);
                    toSplit.Clear();
                    foreach (var kv in ByLevel[k]) {
                        OctreeLeaf leaf = kv.Value;
                        if (leaf.Kind == LeafKind.Empty) continue;
                        int pi = leaf.I >> 1, pj = leaf.J >> 1, pl = leaf.L >> 1;
                        if (!seenParents.Add(OctreeKey.Pack3(pi, pj, pl))) continue;
                        for (int dz = -1; dz <= 1; ++dz)
                        for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx) {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            int ni = pi + dx, nj = pj + dy, nl = pl + dz;
                            if (ni < 0 || nj < 0 || nl < 0) continue;
                            int fx = ni << (k + 1), fy = nj << (k + 1), fz = nl << (k + 1);
                            if (fx >= Nx - 1 || fy >= Ny - 1 || fz >= Nz - 1) continue;
                            for (int m = k + 2; m <= MaxLevel; ++m) {
                                if (ByLevel[m].Count == 0) continue;
                                long key3 = OctreeKey.Pack3(fx >> m, fy >> m, fz >> m);
                                if (ByLevel[m].TryGetValue(key3, out OctreeLeaf hi)) {
                                    long pk = OctreeKey.Pack(m, hi.I, hi.J, hi.L);
                                    if (checkedHigher.Add(pk)) toSplit.Add(hi);
                                    break;
                                }
                            }
                        }
                    }
                    if (toSplit.Count > 0) {
                        toSplit.Sort((a, b) => {
                            int c = b.Level.CompareTo(a.Level);
                            if (c != 0) return c;
                            c = a.L.CompareTo(b.L); if (c != 0) return c;
                            c = a.J.CompareTo(b.J); if (c != 0) return c;
                            return a.I.CompareTo(b.I);
                        });
                        var q = new Queue<OctreeLeaf>(toSplit);
                        while (q.Count > 0) {
                            OctreeLeaf cur = q.Dequeue();
                            if (!ContainsLeaf(cur)) continue;
                            if (cur.Level <= k + 1) continue;
                            RemoveLeaf(cur);
                            children.Clear();
                            splitLeaf(cur, children);
                            for (int ci = 0; ci < children.Count; ++ci) {
                                OctreeLeaf ch = children[ci];
                                if (ch.Kind == LeafKind.Empty) continue;
                                AddLeaf(ch);
                                if (ch.Level > k + 1) q.Enqueue(ch);
                            }
                        }
                    }
                }
            }

            /// <summary>
            /// Mark collars before Stage 4 cover_offset:
            ///  1. Any SlabLeaf with !HasSignChange or !SlabValidForCert becomes Collar.
            ///  2. Any SlabLeaf 26-adjacent to any Fine leaf becomes Collar.
            ///  3. Any SlabLeaf 26-adjacent to another SlabLeaf with PlaneN.Dot(nb.PlaneN) &lt; 0.9 becomes Collar
            ///     (protects opposing thin-wall sheets and sharp corners without a Fine buffer).
            /// Builds 16h and 4h coarse busy sets for O(1) IsBoxProvenCoveredOrEmpty.
            /// </summary>
            public long MarkCollars()
            {
                foreach (var leaf in AllLeaves()) {
                    if (leaf.Kind == LeafKind.Certified && (!leaf.HasSignChange || !leaf.SlabValidForCert))
                        leaf.Kind = LeafKind.Collar;
                }

                // 26-adjacent to Fine
                foreach (var kv in ByLevel[0]) {
                    OctreeLeaf fine = kv.Value;
                    if (fine.Kind != LeafKind.Fine) continue;
                    for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        OctreeLeaf nb = FindLeafAtFineCell(fine.I + dx, fine.J + dy, fine.L + dz);
                        if (nb != null && nb.Kind == LeafKind.Certified)
                            nb.Kind = LeafKind.Collar;
                    }
                }

                // 26-adjacent to misaligned/opposing SlabLeaf (or invalidated SlabLeaf)
                for (int k = 1; k <= MaxLevel; ++k) {
                    int span = 1 << k;
                    int step = Math.Max(1, span >> 1);
                    foreach (var kv in ByLevel[k]) {
                        OctreeLeaf leaf = kv.Value;
                        if (leaf.Kind != LeafKind.Certified) continue;
                        int fx0 = leaf.I << k, fy0 = leaf.J << k, fz0 = leaf.L << k;
                        bool badNb = false;
                        // Sample all 26-adjacent cells at step = span/2 (exact for 2:1-balanced octrees!)
                        for (int oz = -1; oz <= span && !badNb; ) {
                            for (int oy = -1; oy <= span && !badNb; ) {
                                for (int ox = -1; ox <= span && !badNb; ) {
                                    bool insideX = ox >= 0 && ox < span;
                                    bool insideY = oy >= 0 && oy < span;
                                    bool insideZ = oz >= 0 && oz < span;
                                    if (!(insideX && insideY && insideZ)) {
                                        OctreeLeaf nb = FindLeafAtFineCell(fx0 + ox, fy0 + oy, fz0 + oz);
                                        if (nb != null) {
                                            if (nb.Kind == LeafKind.Fine || !nb.SlabValidForCert) badNb = true;
                                            else if ((nb.Kind == LeafKind.Certified || nb.Kind == LeafKind.Collar) && leaf.PlaneN.Dot(nb.PlaneN) < 0.9)
                                                badNb = true;
                                        }
                                    }
                                    ox = (ox == -1) ? 0 : (ox + step < span ? ox + step : (ox < span ? span : span + 1));
                                }
                                oy = (oy == -1) ? 0 : (oy + step < span ? oy + step : (oy < span ? span : span + 1));
                            }
                            oz = (oz == -1) ? 0 : (oz + step < span ? oz + step : (oz < span ? span : span + 1));
                        }
                        if (badNb) leaf.Kind = LeafKind.Collar;
                    }
                }

                busy2.Clear(); busy4.Clear(); busy16.Clear();
                long collars = 0;
                foreach (var leaf in AllLeaves()) {
                    if (leaf.Kind == LeafKind.Collar) collars++;
                    if (leaf.Kind != LeafKind.Fine && leaf.Kind != LeafKind.Collar) continue;
                    int span = 1 << leaf.Level;
                    int fx0 = leaf.I << leaf.Level, fy0 = leaf.J << leaf.Level, fz0 = leaf.L << leaf.Level;
                    int fx1 = fx0 + span - 1, fy1 = fy0 + span - 1, fz1 = fz0 + span - 1;
                    for (int bz = fz0 >> 1; bz <= fz1 >> 1; ++bz)
                    for (int by = fy0 >> 1; by <= fy1 >> 1; ++by)
                    for (int bx = fx0 >> 1; bx <= fx1 >> 1; ++bx) {
                        busy2.Add(OctreeKey.Pack3(bx, by, bz));
                        int b4x = bx >> 1, b4y = by >> 1, b4z = bz >> 1;
                        busy4.Add(OctreeKey.Pack3(b4x, b4y, b4z));
                        busy16.Add(OctreeKey.Pack3(b4x >> 2, b4y >> 2, b4z >> 2));
                    }
                }
                return collars;
            }

            public bool IsBoxProvenCoveredOrEmpty(Vector3d y, double r)
            {
                return IsBoxAABBProvenCoveredOrEmpty(y - r * Vector3d.One, y + r * Vector3d.One);
            }

            public bool IsBoxAABBProvenCoveredOrEmpty(Vector3d bmin, Vector3d bmax)
            {
                double rp = 1e-10 * (1.0 + H);
                int x0 = Math.Max(0, (int)Math.Floor((bmin.x - rp - Origin.x) / H));
                int y0 = Math.Max(0, (int)Math.Floor((bmin.y - rp - Origin.y) / H));
                int z0 = Math.Max(0, (int)Math.Floor((bmin.z - rp - Origin.z) / H));
                int x1 = Math.Min(Nx - 2, (int)Math.Floor((bmax.x + rp - Origin.x) / H));
                int y1 = Math.Min(Ny - 2, (int)Math.Floor((bmax.y + rp - Origin.y) / H));
                int z1 = Math.Min(Nz - 2, (int)Math.Floor((bmax.z + rp - Origin.z) / H));
                if (x0 > x1 || y0 > y1 || z0 > z1) return true;

                int x16a = x0 >> 4, x16b = x1 >> 4, y16a = y0 >> 4, y16b = y1 >> 4, z16a = z0 >> 4, z16b = z1 >> 4;
                if ((long)(x16b - x16a + 1) * (y16b - y16a + 1) * (z16b - z16a + 1) > 64) return false;
                bool any16 = false;
                for (int lz = z16a; lz <= z16b && !any16; ++lz)
                for (int ly = y16a; ly <= y16b && !any16; ++ly)
                for (int lx = x16a; lx <= x16b && !any16; ++lx)
                    if (busy16.Contains(OctreeKey.Pack3(lx, ly, lz))) any16 = true;
                if (!any16) return true;

                int x4a = x0 >> 2, x4b = x1 >> 2, y4a = y0 >> 2, y4b = y1 >> 2, z4a = z0 >> 2, z4b = z1 >> 2;
                if ((long)(x4b - x4a + 1) * (y4b - y4a + 1) * (z4b - z4a + 1) > 64) return false;
                bool any4 = false;
                for (int lz = z4a; lz <= z4b && !any4; ++lz)
                for (int ly = y4a; ly <= y4b && !any4; ++ly)
                for (int lx = x4a; lx <= x4b && !any4; ++lx)
                    if (busy4.Contains(OctreeKey.Pack3(lx, ly, lz))) any4 = true;
                if (!any4) return true;

                int x2a = x0 >> 1, x2b = x1 >> 1, y2a = y0 >> 1, y2b = y1 >> 1, z2a = z0 >> 1, z2b = z1 >> 1;
                if ((long)(x2b - x2a + 1) * (y2b - y2a + 1) * (z2b - z2a + 1) > 16) return false;
                for (int lz = z2a; lz <= z2b; ++lz)
                for (int ly = y2a; ly <= y2b; ++ly)
                for (int lx = x2a; lx <= x2b; ++lx)
                    if (busy2.Contains(OctreeKey.Pack3(lx, ly, lz))) return false;
                return true;
            }
        }

        /// <summary>
        /// Zero-allocation early-exit half-space and box intersection queries on DMeshAABBTree3
        /// with optional per-node oriented slab bounds (zero edits to DMeshAABBTree.cs).
        /// </summary>
        internal sealed class SlabAABBTree : DMeshAABBTree3
        {
            readonly double paddedBoxEps;
            readonly Vector3d[] nodeSlabN;
            readonly double[] nodeSlabMin;
            readonly double[] nodeSlabMax;
            readonly bool[] nodeSlabValid;

            public SlabAABBTree(DMesh3 m, bool autoBuild = true) : base(m, autoBuild)
            {
                if (root_index >= 0) {
                    paddedBoxEps = ComputeBoxPadding(box_centers[root_index], box_extents[root_index]);
                    int nBoxes = box_centers.Length;
                    nodeSlabN = new Vector3d[nBoxes];
                    nodeSlabMin = new double[nBoxes];
                    nodeSlabMax = new double[nBoxes];
                    nodeSlabValid = new bool[nBoxes];
                    BuildSlabMetaRec(root_index);
                } else {
                    paddedBoxEps = 50.0 * MathUtil.Epsilonf;
                }
            }

            Vector3d BuildSlabMetaRec(int iBox)
            {
                int idx = box_to_index[iBox];
                if (idx < triangles_end) {
                    int n = index_list[idx];
                    Vector3d sumN = Vector3d.Zero;
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    for (int i = 1; i <= n; ++i) {
                        Mesh.GetTriVertices(index_list[idx + i], ref a, ref b, ref c);
                        Vector3d fn = (b - a).Cross(c - a);
                        if (sumN.Dot(fn) < 0) fn = -fn;
                        sumN += fn;
                    }
                    double len = sumN.Length;
                    if (len > 1e-20) {
                        Vector3d u = sumN / len;
                        double mn = double.PositiveInfinity, mx = double.NegativeInfinity, maxMag = 0;
                        for (int i = 1; i <= n; ++i) {
                            Mesh.GetTriVertices(index_list[idx + i], ref a, ref b, ref c);
                            double da = u.Dot(a), db = u.Dot(b), dc = u.Dot(c);
                            if (da < mn) mn = da; if (da > mx) mx = da;
                            if (db < mn) mn = db; if (db > mx) mx = db;
                            if (dc < mn) mn = dc; if (dc > mx) mx = dc;
                            maxMag = Math.Max(maxMag, Math.Max(a.Length, Math.Max(b.Length, c.Length)));
                        }
                        double pad = 1e-11 * (1.0 + maxMag);
                        nodeSlabN[iBox] = u;
                        nodeSlabMin[iBox] = mn - pad;
                        nodeSlabMax[iBox] = mx + pad;
                        nodeSlabValid[iBox] = true;
                    }
                    return sumN;
                }
                int i0 = index_list[idx];
                if (i0 < 0) {
                    i0 = (-i0) - 1;
                    Vector3d s0 = BuildSlabMetaRec(i0);
                    nodeSlabN[iBox] = nodeSlabN[i0];
                    nodeSlabMin[iBox] = nodeSlabMin[i0];
                    nodeSlabMax[iBox] = nodeSlabMax[i0];
                    nodeSlabValid[iBox] = nodeSlabValid[i0];
                    return s0;
                }
                i0 = i0 - 1;
                int i1 = index_list[idx + 1] - 1;
                Vector3d sa = BuildSlabMetaRec(i0);
                Vector3d sb = BuildSlabMetaRec(i1);
                if (sa.Dot(sb) < 0) sb = -sb;
                Vector3d tot = sa + sb;
                if (nodeSlabValid[i0] && nodeSlabValid[i1] && Math.Abs(nodeSlabN[i0].Dot(nodeSlabN[i1])) > 0.99999) {
                    double len = tot.Length;
                    if (len > 1e-20) {
                        Vector3d u = tot / len;
                        double dot0 = u.Dot(nodeSlabN[i0]), dot1 = u.Dot(nodeSlabN[i1]);
                        if (Math.Abs(dot0) > 0.999999 && Math.Abs(dot1) > 0.999999) {
                            double mn0 = dot0 > 0 ? nodeSlabMin[i0] : -nodeSlabMax[i0];
                            double mx0 = dot0 > 0 ? nodeSlabMax[i0] : -nodeSlabMin[i0];
                            double mn1 = dot1 > 0 ? nodeSlabMin[i1] : -nodeSlabMax[i1];
                            double mx1 = dot1 > 0 ? nodeSlabMax[i1] : -nodeSlabMin[i1];
                            double sin0 = Math.Sqrt(Math.Max(0.0, 1.0 - dot0 * dot0));
                            double sin1 = Math.Sqrt(Math.Max(0.0, 1.0 - dot1 * dot1));
                            double diag0 = 2.0 * box_extents[i0].Length + 2.0 * paddedBoxEps;
                            double diag1 = 2.0 * box_extents[i1].Length + 2.0 * paddedBoxEps;
                            double pad0 = sin0 * diag0 + 1e-11 * (1.0 + box_centers[i0].Length + diag0);
                            double pad1 = sin1 * diag1 + 1e-11 * (1.0 + box_centers[i1].Length + diag1);
                            nodeSlabN[iBox] = u;
                            nodeSlabMin[iBox] = Math.Min(mn0 - pad0, mn1 - pad1);
                            nodeSlabMax[iBox] = Math.Max(mx0 + pad0, mx1 + pad1);
                            nodeSlabValid[iBox] = true;
                        }
                    }
                }
                return tot;
            }

            public bool HasHalfSpaceViolation(
                ref AxisAlignedBox3d clearBox, ref Vector3d nOut, bool isOutward,
                double adUpSq, double cutoff, double epsBox, ClearPart clear, out int witnessTri)
            {
                witnessTri = -1;
                if (root_index < 0) return false;
                Vector3d center = clearBox.Center;
                return FindHalfSpaceViolRec(root_index, ref clearBox, ref center, ref nOut, isOutward, adUpSq, cutoff, epsBox, clear, out witnessTri);
            }

            bool BoxNeedsHalfSpaceVisit(int iBox, ref AxisAlignedBox3d clearBox, ref Vector3d nOut, bool isOutward, double adUpSq, double cutoff, double epsBox)
            {
                Vector3d ac = box_centers[iBox], ae = box_extents[iBox];
                double ex = ae.x + paddedBoxEps, ey = ae.y + paddedBoxEps, ez = ae.z + paddedBoxEps;
                if (BoxBoxLowerSq(ref clearBox, ac.x - ex, ac.y - ey, ac.z - ez, ac.x + ex, ac.y + ey, ac.z + ez) > adUpSq)
                    return false;
                double aMid = nOut.x * ac.x + nOut.y * ac.y + nOut.z * ac.z;
                double aRad = Math.Abs(nOut.x) * ex + Math.Abs(nOut.y) * ey + Math.Abs(nOut.z) * ez + epsBox;
                double aMin = aMid - aRad, aMax = aMid + aRad;
                if (nodeSlabValid[iBox]) {
                    double dot = nodeSlabN[iBox].Dot(nOut);
                    if (Math.Abs(dot) > 0.9999995) {
                        double sin = Math.Sqrt(Math.Max(0.0, 1.0 - dot * dot));
                        double pad = sin * (2.0 * Math.Sqrt(ex * ex + ey * ey + ez * ez)) + epsBox;
                        double smn = (dot > 0 ? nodeSlabMin[iBox] : -nodeSlabMax[iBox]) - pad;
                        double smx = (dot > 0 ? nodeSlabMax[iBox] : -nodeSlabMin[iBox]) + pad;
                        if (smn > aMin) aMin = smn;
                        if (smx < aMax) aMax = smx;
                    }
                }
                if (isOutward && aMax < cutoff) return false;
                if (!isOutward && aMin > cutoff) return false;
                return true;
            }

            bool FindHalfSpaceViolRec(int iBox, ref AxisAlignedBox3d clearBox, ref Vector3d center, ref Vector3d nOut, bool isOutward,
                double adUpSq, double cutoff, double epsBox, ClearPart clear, out int witnessTri)
            {
                witnessTri = -1;
                if (!BoxNeedsHalfSpaceVisit(iBox, ref clearBox, ref nOut, isOutward, adUpSq, cutoff, epsBox))
                    return false;
                int idx = box_to_index[iBox];
                if (idx < triangles_end) {
                    int n = index_list[idx];
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    for (int i = 1; i <= n; ++i) {
                        int ti = index_list[idx + i];
                        Mesh.GetTriVertices(ti, ref a, ref b, ref c);
                        double na = nOut.Dot(a), nb = nOut.Dot(b), nc = nOut.Dot(c);
                        if (isOutward && Math.Max(na, Math.Max(nb, nc)) < cutoff - epsBox) continue;
                        if (!isOutward && Math.Min(na, Math.Min(nb, nc)) > cutoff + epsBox) continue;
                        double minX = Math.Min(a.x, Math.Min(b.x, c.x)), maxX = Math.Max(a.x, Math.Max(b.x, c.x));
                        double minY = Math.Min(a.y, Math.Min(b.y, c.y)), maxY = Math.Max(a.y, Math.Max(b.y, c.y));
                        double minZ = Math.Min(a.z, Math.Min(b.z, c.z)), maxZ = Math.Max(a.z, Math.Max(b.z, c.z));
                        if (BoxBoxLowerSq(ref clearBox, minX, minY, minZ, maxX, maxY, maxZ) > adUpSq) continue;
                        if (clear != null && clear.ProvenAwayFrom(a, b, c, adUpSq)) continue;
                        witnessTri = ti;
                        return true;
                    }
                    return false;
                }
                int i0 = index_list[idx];
                if (i0 < 0)
                    return FindHalfSpaceViolRec((-i0) - 1, ref clearBox, ref center, ref nOut, isOutward, adUpSq, cutoff, epsBox, clear, out witnessTri);
                i0 = i0 - 1;
                int i1 = index_list[idx + 1] - 1;
                double d0 = center.DistanceSquared(box_centers[i0]);
                double d1 = center.DistanceSquared(box_centers[i1]);
                if (d0 <= d1) {
                    if (FindHalfSpaceViolRec(i0, ref clearBox, ref center, ref nOut, isOutward, adUpSq, cutoff, epsBox, clear, out witnessTri)) return true;
                    return FindHalfSpaceViolRec(i1, ref clearBox, ref center, ref nOut, isOutward, adUpSq, cutoff, epsBox, clear, out witnessTri);
                } else {
                    if (FindHalfSpaceViolRec(i1, ref clearBox, ref center, ref nOut, isOutward, adUpSq, cutoff, epsBox, clear, out witnessTri)) return true;
                    return FindHalfSpaceViolRec(i0, ref clearBox, ref center, ref nOut, isOutward, adUpSq, cutoff, epsBox, clear, out witnessTri);
                }
            }

            public bool HasBoxIntersection(ref AxisAlignedBox3d deepBox, ref Vector3d nOut, bool isOutward, double cutoff, double epsBox)
            {
                if (root_index < 0) return false;
                Vector3d center = deepBox.Center;
                return FindBoxHitRec(root_index, ref deepBox, ref center, ref nOut, isOutward, cutoff, epsBox);
            }

            bool FindBoxHitRec(int iBox, ref AxisAlignedBox3d deepBox, ref Vector3d center, ref Vector3d nOut, bool isOutward, double cutoff, double epsBox)
            {
                Vector3d ac = box_centers[iBox], ae = box_extents[iBox];
                double ex = ae.x + paddedBoxEps, ey = ae.y + paddedBoxEps, ez = ae.z + paddedBoxEps;
                if (BoxBoxLowerSq(ref deepBox, ac.x - ex, ac.y - ey, ac.z - ez, ac.x + ex, ac.y + ey, ac.z + ez) > 0.0)
                    return false;
                if (nodeSlabValid[iBox]) {
                    double dot = nodeSlabN[iBox].Dot(nOut);
                    if (Math.Abs(dot) > 0.9999995) {
                        double sin = Math.Sqrt(Math.Max(0.0, 1.0 - dot * dot));
                        double pad = sin * (2.0 * Math.Sqrt(ex * ex + ey * ey + ez * ez)) + epsBox;
                        double smn = (dot > 0 ? nodeSlabMin[iBox] : -nodeSlabMax[iBox]) - pad;
                        double smx = (dot > 0 ? nodeSlabMax[iBox] : -nodeSlabMin[iBox]) + pad;
                        if (isOutward && smn > cutoff + epsBox) return false;
                        if (!isOutward && smx < cutoff - epsBox) return false;
                    }
                }
                int idx = box_to_index[iBox];
                if (idx < triangles_end) {
                    int n = index_list[idx];
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    for (int i = 1; i <= n; ++i) {
                        Mesh.GetTriVertices(index_list[idx + i], ref a, ref b, ref c);
                        double na = nOut.Dot(a), nb = nOut.Dot(b), nc = nOut.Dot(c);
                        if (isOutward && Math.Min(na, Math.Min(nb, nc)) > cutoff + epsBox) continue;
                        if (!isOutward && Math.Max(na, Math.Max(nb, nc)) < cutoff - epsBox) continue;
                        double minX = Math.Min(a.x, Math.Min(b.x, c.x)), maxX = Math.Max(a.x, Math.Max(b.x, c.x));
                        double minY = Math.Min(a.y, Math.Min(b.y, c.y)), maxY = Math.Max(a.y, Math.Max(b.y, c.y));
                        double minZ = Math.Min(a.z, Math.Min(b.z, c.z)), maxZ = Math.Max(a.z, Math.Max(b.z, c.z));
                        if (BoxBoxLowerSq(ref deepBox, minX, minY, minZ, maxX, maxY, maxZ) <= 0.0)
                            return true;
                    }
                    return false;
                }
                int i0 = index_list[idx];
                if (i0 < 0)
                    return FindBoxHitRec((-i0) - 1, ref deepBox, ref center, ref nOut, isOutward, cutoff, epsBox);
                i0 = i0 - 1;
                int i1 = index_list[idx + 1] - 1;
                double d0 = center.DistanceSquared(box_centers[i0]);
                double d1 = center.DistanceSquared(box_centers[i1]);
                if (d0 <= d1) {
                    if (FindBoxHitRec(i0, ref deepBox, ref center, ref nOut, isOutward, cutoff, epsBox)) return true;
                    return FindBoxHitRec(i1, ref deepBox, ref center, ref nOut, isOutward, cutoff, epsBox);
                } else {
                    if (FindBoxHitRec(i1, ref deepBox, ref center, ref nOut, isOutward, cutoff, epsBox)) return true;
                    return FindBoxHitRec(i0, ref deepBox, ref center, ref nOut, isOutward, cutoff, epsBox);
                }
            }
        }

        static double BoxBoxLowerSq(ref AxisAlignedBox3d a, double bMinX, double bMinY, double bMinZ, double bMaxX, double bMaxY, double bMaxZ)
        {
            double gx = Math.Max(0.0, Math.Max(a.Min.x - bMaxX, bMinX - a.Max.x));
            double gy = Math.Max(0.0, Math.Max(a.Min.y - bMaxY, bMinY - a.Max.y));
            double gz = Math.Max(0.0, Math.Max(a.Min.z - bMaxZ, bMinZ - a.Max.z));
            double mag = Math.Max(
                Math.Max(Math.Abs(a.Min.x), Math.Abs(a.Max.x)),
                Math.Max(Math.Max(Math.Abs(a.Min.y), Math.Abs(a.Max.y)), Math.Max(Math.Abs(a.Min.z), Math.Abs(a.Max.z))));
            double magB = Math.Max(
                Math.Max(Math.Abs(bMinX), Math.Abs(bMaxX)),
                Math.Max(Math.Max(Math.Abs(bMinY), Math.Abs(bMaxY)), Math.Max(Math.Abs(bMinZ), Math.Abs(bMaxZ))));
            if (magB > mag) mag = magB;
            double eps = 4e-15 * (1.0 + mag);
            gx = Math.Max(0.0, gx - eps);
            gy = Math.Max(0.0, gy - eps);
            gz = Math.Max(0.0, gz - eps);
            return (gx * gx + gy * gy + gz * gz) * (1.0 - 1e-14);
        }

        // Per-thread scratch for parallel TryAcceptSlabLeaf (zero per-cell heap allocations)
        internal static bool ProveClearParts = true;       // (measurement) false: a triangle whose box is too near blocks a large cell, as before

        // The part of a box on one side of a plane, that no input triangle may come near. The box around a long slanted triangle reaches far beyond it, so it says little: this one looks for
        // a direction in which the two are apart by the distance
        internal sealed class ClearPart
        {
            const int MaxSteps = 40;
            readonly Vector3d[] corners = new Vector3d[20];     // of the box (8), and its edges (12) at the plane
            int count;

            // the part of B with n.x >= s (above), or n.x <= s
            public void Set(AxisAlignedBox3d B, Vector3d n, double s, bool above)
            {
                count = 0;
                double sign = above ? 1 : -1;
                for (int i = 0; i < 8; ++i) {
                    Vector3d p = corner(B, i);
                    double f = sign * (n.Dot(p) - s);
                    if (f >= 0) corners[count++] = p;
                    for (int axis = 1; axis < 8; axis <<= 1) {
                        if ((i & axis) != 0) continue;
                        Vector3d q = corner(B, i | axis);
                        double g = sign * (n.Dot(q) - s);
                        if ((f < 0) != (g < 0)) corners[count++] = p + (f / (f - g)) * (q - p);
                    }
                }
            }

            static Vector3d corner(AxisAlignedBox3d B, int i)
            {
                return new Vector3d((i & 1) != 0 ? B.Max.x : B.Min.x, (i & 2) != 0 ? B.Max.y : B.Min.y, (i & 4) != 0 ? B.Max.z : B.Min.z);
            }

            // true: proven to be farther apart than sqrt(needSq). For any direction v the gap between the two along v is a lower bound of their distance. The steps go towards the nearest
            // point of the difference of the two shapes (as in Gilbert's method), whose direction has the largest gap. false: too near, or not found in MaxSteps
            public bool ProvenAwayFrom(Vector3d a, Vector3d b, Vector3d c, double needSq)
            {
                if (count == 0) return true;
                double need = Math.Sqrt(needSq);
                Vector3d v = Vector3d.Zero;
                for (int i = 0; i < count; ++i) v += corners[i];
                v = v / count - (a + b + c) / 3.0;
                Vector3d last = v, before = v;
                for (int step = 0; step < MaxSteps; ++step) {
                    double length = v.Length;
                    if (!(length > need)) return false;         // (v is the difference of two points of the shapes)
                    double low = double.PositiveInfinity;
                    int at = 0;
                    for (int i = 0; i < count; ++i) {
                        double t = v.Dot(corners[i]);
                        if (t < low) { low = t; at = i; }
                    }
                    double ta = v.Dot(a), tb = v.Dot(b), tc = v.Dot(c), high = Math.Max(ta, Math.Max(tb, tc));
                    if ((low - high) / length > need) return true;
                    Vector3d s = corners[at] - (high == ta ? a : high == tb ? b : c);
                    Vector3d best = NearestOfSegment(v, s);
                    if (step > 0) NearestOfTriangle(v, s, last, ref best);
                    if (step > 1) { NearestOfTriangle(v, s, before, ref best); NearestOfTriangle(s, last, before, ref best); }
                    before = last; last = s;
                    v = best;
                }
                return false;
            }

            // the point nearest to the origin
            static Vector3d NearestOfSegment(Vector3d p, Vector3d q)
            {
                Vector3d e = q - p;
                double l = e.LengthSquared;
                return l > 0 ? p + MathUtil.Clamp(-p.Dot(e) / l, 0, 1) * e : p;
            }

            static void NearestOfTriangle(Vector3d a, Vector3d b, Vector3d c, ref Vector3d best)
            {
                Vector3d x = NearestOfSegment(a, c), y = NearestOfSegment(b, c);
                if (x.LengthSquared < best.LengthSquared) best = x;
                if (y.LengthSquared < best.LengthSquared) best = y;
                Vector3d n = (b - a).Cross(c - a);
                double l = n.LengthSquared;
                if (!(l > 0)) return;
                x = (a.Dot(n) / l) * n;
                if ((b - a).Cross(x - a).Dot(n) >= 0 && (c - b).Cross(x - b).Dot(n) >= 0 && (a - c).Cross(x - c).Dot(n) >= 0 && x.LengthSquared < best.LengthSquared) best = x;
            }
        }

        sealed class SlabScratch
        {
            public readonly Vector3d[] Corners = new Vector3d[8];
            public readonly Vector3d[] BPadCorners = new Vector3d[8];
            public readonly Vector3d[] ClipCorners = new Vector3d[8];
            public readonly double[] ClipS = new double[8];
            public readonly ClearPart Clear = new ClearPart();
            public readonly HashSet<int> Visited = new HashSet<int>();
            public readonly Queue<int> Queue = new Queue<int>();
            public readonly List<int> PatchTris = new List<int>(64);
            public readonly HashSet<int> PatchSet = new HashSet<int>();
            public readonly List<Vector2d> Clipped = new List<Vector2d>(12);
            public readonly List<Vector2d> ClipWork = new List<Vector2d>(12);
            public readonly Vector2d[] HullTmp = new Vector2d[8];
            public readonly List<Vector2d> QPoly = new List<Vector2d>(12);
            public readonly List<Vector2d> QPolyPad = new List<Vector2d>(12);
            public readonly List<Vector2d> QPolyRef = new List<Vector2d>(12);
            public Vector3d LastClearPt;
            public bool HasLastClear;
        }

        struct PendingCell
        {
            public int I, J, L;
            public sbyte ParentSide;
            public PendingCell(int i, int j, int l, sbyte ps) { I = i; J = j; L = l; ParentSide = ps; }
        }

        // =========================================================================
        // Main Compute Pipeline
        // =========================================================================
        bool compute_once()
        {
            reset_results();
            var timer = Stopwatch.StartNew();
            Action<string> phase = (name) => {
                long before;
                PhaseMilliseconds.TryGetValue(name, out before);
                PhaseMilliseconds[name] = before + timer.ElapsedMilliseconds;
                timer.Restart();
            };

            if (Mesh == null || Mesh.TriangleCount == 0) return fail(MeshOffset.Status.InvalidInput);
            double d = Distance;
            if (!(d != 0) || double.IsInfinity(d) || double.IsNaN(d) || !(Math.Abs(d) <= Math.Pow(2, 900)))
                return fail(MeshOffset.Status.InvalidParameters);
            if (MaxBandSplitDepth < 0 || double.IsNaN(CellSize) || double.IsNegativeInfinity(CellSize))
                return fail(MeshOffset.Status.InvalidParameters);
            if (!(BandTolerance >= 0 || BandTolerance < 0) || double.IsInfinity(BandTolerance))
                return fail(MeshOffset.Status.InvalidParameters);
            if (CellSize > 0) {
                if (double.IsInfinity(CellSize) || !(CellSize <= 0.5 * Math.Abs(d)))
                    return fail(MeshOffset.Status.InvalidParameters);
            } else if (!(RelativeCellSize > 0 && RelativeCellSize <= 0.5))
                return fail(MeshOffset.Status.InvalidParameters);

            AxisAlignedBox3d box0 = AxisAlignedBox3d.Empty;
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int q = 0; q < 3; ++q) {
                    Vector3d p = Mesh.GetVertex(tv[q]);
                    if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                        return fail(MeshOffset.Status.InvalidInput);
                    box0.Contain(p);
                }
            }
            if (!Mesh.IsClosed()) return fail(MeshOffset.Status.NotClosed);
            double extent = Math.Max(box0.MaxDim, Math.Abs(d));
            if (!(extent >= Math.Pow(2, -900) && extent <= Math.Pow(2, 900)))
                return fail(MeshOffset.Status.InvalidInput);

            // Exact 2^k scaling and Sterbenz recentering (identical to MeshOffset)
            int scaleExp = -Exponent(extent);
            double s = Pow2(scaleExp), sInv = Pow2(-scaleExp);
            DMesh3 mesh = new DMesh3(Mesh, false, MeshComponents.None);
            foreach (int v in mesh.VertexIndices().Where(v => mesh.GetVtxEdgeCount(v) == 0).ToList())
                mesh.RemoveVertex(v);
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, s * mesh.GetVertex(v));
            d *= s;
            double ad = Math.Abs(d);
            double h = (CellSize > 0) ? CellSize * s : RelativeCellSize * ad;

            if (GivenCell > 0) h = GivenCell;
            Vector3d refPt = Vector3d.Zero;
            if (h >= Pow2(-1000)) {
                double q = Pow2(Exponent(h));
                double limit = (MeshOffset.RecentreExtentsForTests > 0 ? MeshOffset.RecentreExtentsForTests : MeshOffset.RecentreExtents) * (s * extent);
                Vector3d c = 0.5 * (s * box0.Min) + 0.5 * (s * box0.Max);
                for (int i = 0; i < 3; ++i) {
                    double r = Math.Round(c[i] / q) * q;
                    if (Math.Abs(c[i]) > limit && MathUtil.IsFinite(r))
                        refPt[i] = r;
                }
            }
            bool recentred = refPt != Vector3d.Zero;
            if (recentred)
                foreach (int v in mesh.VertexIndices())
                    mesh.SetVertex(v, mesh.GetVertex(v) - refPt);

            UsedCellSize = h * sInv;
            if (MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x < 0)
                return fail(MeshOffset.Status.InsideOut);
            if (CancelF()) return fail(MeshOffset.Status.Cancelled);
            if (!MeshOffset.SkipOverlapCheckForTests && MeshOffset.OverlapsItself(mesh))
                return fail(MeshOffset.Status.InvalidInput);
            phase("inputcheck");
            if (CancelF()) return fail(MeshOffset.Status.Cancelled);

            var tree = new SlabAABBTree(mesh, true);
            tree.UseDirectionBoundsIfTheyPay(d);
            phase("setup");
            if (CancelF()) return fail(MeshOffset.Status.Cancelled);

            double wayBack = 0;
            if (recentred) {
                double m = Math.Max(Math.Abs(refPt.x), Math.Max(Math.Abs(refPt.y), Math.Abs(refPt.z))) + 2 * (s * extent) + ad;
                wayBack = Math.Sqrt(3) * Pow2(Exponent(m) - 52);
            }

            // Outer refinement loop only fires for empty-looking inward parts that might hide a sub-h core (matches MeshOffset)
            int refinements = 0;
            bool retriedAtSuggested = false, cubesTried = false;
            long emptyProofEvals = 0;
            AdaptiveOctree octree = null;
            DMesh3 result = null;
            List<TriCertMeta> triMeta = null;
            double tol = 0, near = 0;

            while (true) {
                tol = (BandTolerance > 0) ? BandTolerance * s : 0.5 * h;
                near = Math.Max(0.5 * tol, tol - wayBack);
                double tauSlab = Math.Min(near, Math.Min(0.5 * h, 0.25 * ad));

                int kStop = MaxCoarseLevel;
                double[] maxDeltaBByLevel = SlabDeltas(h, near, tauSlab, ref kStop);

                AxisAlignedBox3d box = new AxisAlignedBox3d(s * box0.Min - refPt, s * box0.Max - refPt);
                double margin = Math.Max(d, 0) + 2.0 * h;
                Vector3d origin = box.Min - margin * Vector3d.One - h * GridShifts[gridAttempt];
                if (GivenCell > 0) origin = GivenOrigin;
                Vector3d far = box.Max + margin * Vector3d.One;
                double nxd = Math.Ceiling((far.x - origin.x) / h) + 1;
                double nyd = Math.Ceiling((far.y - origin.y) / h) + 1;
                double nzd = Math.Ceiling((far.z - origin.z) / h) + 1;
                if (!(Math.Max(nxd, Math.Max(nyd, nzd)) <= OctreeKey.MaxAxis))
                    return fail(MeshOffset.Status.GridTooLarge);
                int nx = (int)nxd, ny = (int)nyd, nz = (int)nzd;

                // Stage 1: Top-down certified two-sided slab octree + 2:1 balance + Fine corners + Transition consistency
                var nodeSigns = new Dictionary<long, sbyte>(EdgeKeyComparer.Instance);
                var nodeFields = new Dictionary<long, double>(EdgeKeyComparer.Instance);
                double maxInsideU;
                bool nothingKept, tooLarge;
                octree = BuildCertifiedOctree(
                    mesh, tree, d, ad, h, origin, nx, ny, nz, tauSlab, kStop, maxDeltaBByLevel,
                    nodeSigns, nodeFields, out maxInsideU, out nothingKept, out tooLarge);
                phase("octree");
                if (CancelF()) return fail(MeshOffset.Status.Cancelled);
                if (tooLarge) return fail(MeshOffset.Status.GridTooLarge);

                // Stage 2: Multi-level adaptive octree Dual Contouring
                result = ContourOctree(
                    mesh, tree, octree, d, ad, h, tauSlab, nodeSigns, nodeFields,
                    out triMeta, out NonManifoldTriangles, out SelfIntersectionFree);
                phase("contour");
                if (CancelF()) return fail(MeshOffset.Status.Cancelled);

                if (FirstMeshOnly) { FirstMesh = result; FirstGrid = octree; return result != null; }
                if (result == null || result.TriangleCount == 0) {
                    if (nothingKept || !(d < 0 && !MeshOffset.NodesExcludeAPart(maxInsideU, ad, h)))
                        return fail(MeshOffset.Status.Empty);
                    // Inward empty-looking grid with unresolved sub-h core possibility: cube proof then refine
                    if (!cubesTried) {
                        cubesTried = true;
                        double denseCnt = nxd * nyd * nzd;
                        bool empty = MeshOffset.no_point_deeper_than(
                            tree, mesh.CachedBounds, ad, CancelF,
                            (long)Math.Min(MeshOffset.EmptyProofMaxEvaluations, 2.0 * denseCnt),
                            UseParallel, ref emptyProofEvals);
                        phase("emptycubes");
                        if (CancelF()) return fail(MeshOffset.Status.Cancelled);
                        if (empty) return fail(MeshOffset.Status.Empty);
                    }
                    if (refinements < MaxCellRefinements) {
                        refinements++;
                        h *= 0.5;
                        UsedCellSize = h * sInv;
                        continue;
                    }
                    if (RetryAtSuggestedCell && !retriedAtSuggested) {
                        retriedAtSuggested = true;
                        h *= 0.25;
                        UsedCellSize = h * sInv;
                        continue;
                    }
                    SuggestedCellSize = 0.25 * h * sInv;
                    return fail(MeshOffset.Status.NotResolved);
                }
                break;
            }

            // Record leaf diagnostics
            LeafCountByLevel = new long[octree.MaxLevel + 1];
            for (int lv = 0; lv <= octree.MaxLevel; ++lv)
                LeafCountByLevel[lv] = octree.ByLevel[lv].Count;

            // Stage 3: Fast Certified Band Proof (O(1) Corollary 1A on slab triangles + band_deviation on remaining)
            int unc;
            // (a little below the tolerance, so that the crossing proof has room between the two)
            double band = UseCrossingProof ? near * (1 - 1.0 / 1024) : tol;
            DMesh3 bad;
            double dev = CertifyAdaptiveBand(mesh, tree, result, triMeta, d, band, UseCrossingProof ? band : near, out unc, out bad);
            phase("band");
            if (CancelF()) return fail(MeshOffset.Status.Cancelled);

            // Stage 4: Mark Collars (including any SlabLeaf whose triangle failed Corollary 1A!) + cover_offset with SkipAABB
            if (CheckMissingSurface && UseCrossingProof && !(dev >= 0 && !double.IsInfinity(dev) && (bad == null || bad.TriangleCount == unc))) UsedCrossingProof = false;
            else UsedCrossingProof = CheckMissingSurface && UseCrossingProof;
            if (UsedCrossingProof) {
                var badTree = bad == null ? null : new DMeshAABBTree3(bad, true);
                MeshOffset.Cover cover = MeshOffset.cover_offset(
                    mesh, tree, result, d, h, near, UseParallel, CancelF,
                    crossing: (resultTree) => { var c = new MeshOffset.CrossingProof(tree, resultTree, badTree, d, near, band); return c.Usable ? c : null; });
                if (CancelF()) return fail(MeshOffset.Status.Cancelled);
                phase("missing");
                SetCover(cover, result, h, wayBack, tol, sInv);
                return WayBack(result, dev, unc, wayBack, tol, refPt, sInv, recentred, phase);
            }
            CollarLeaves = octree.MarkCollars();
            if (CheckMissingSurface) {
                long certArea = 0, totalArea = octree.ByLevel[0].Count;
                for (int lv = 1; lv <= octree.MaxLevel; ++lv) {
                    long w = 1L << (2 * lv);
                    foreach (var kv in octree.ByLevel[lv]) {
                        LeafKind kd = kv.Value.Kind;
                        if (kd == LeafKind.Certified) { certArea += w; totalArea += w; }
                        else if (kd == LeafKind.Collar) { totalArea += w; }
                    }
                }
                Func<Vector3d, Vector3d, bool> skipFn = (totalArea > 0 && certArea * 5 >= totalArea)
                    ? (Func<Vector3d, Vector3d, bool>)octree.IsBoxAABBProvenCoveredOrEmpty
                    : null;
                MeshOffset.Cover cover = MeshOffset.cover_offset(
                    mesh, tree, result, d, h, near, UseParallel, CancelF,
                    skipAABB: skipFn, initialPatchCells: 0.5);
                if (CancelF()) return fail(MeshOffset.Status.Cancelled);
                phase("missing");
                SetCover(cover, result, h, wayBack, tol, sInv);
            }

            return WayBack(result, dev, unc, wayBack, tol, refPt, sInv, recentred, phase);
        }

        double[] SlabDeltas(double h, double near, double tauSlab, ref int kStop)
        {
            // Dynamic kStop: guarantees every accepted SlabLeaf triangle passes unmodified CertifyBand(MaxBandSplitDepth)
            double splitDiv = Math.Pow(2.0, Math.Min(MaxBandSplitDepth, 30));
            kStop = Math.Max(0, Math.Min(kStop, 6));
            double[] maxDeltaBByLevel = new double[kStop + 1];
            int effectiveKStop = 0;
            for (int lv = 1; lv <= kStop; ++lv) {
                double defaultCap = lv >= 4 ? 0.20 * tauSlab : (lv == 3 ? 0.27 * tauSlab : (lv == 2 ? 0.375 * tauSlab : 0.43 * tauSlab));
                double rMax = 1.75 * (h * (1L << lv)) / splitDiv;
                double certCap = 0.48 * (near - rMax);
                double capLv = Math.Min(defaultCap, certCap);
                if (capLv >= 0.08 * tauSlab) {
                    maxDeltaBByLevel[lv] = capLv;
                    effectiveKStop = lv;
                } else {
                    maxDeltaBByLevel[lv] = 0;
                }
            }
            kStop = effectiveKStop;
            return maxDeltaBByLevel;
        }

        void SetCover(MeshOffset.Cover cover, DMesh3 result, double h, double wayBack, double tol, double sInv)
        {
            OffsetPointsChecked = (int)Math.Min(int.MaxValue, cover.Patches);
            MissingPoints = cover.Missing.Count;
            MissingDistance = cover.Largest * sInv;
            double bound = cover.Bound;
            double thinAway = 0;
            int thinCnt = 0;
            if (cover.Thin.Count > 0) {
                var rtree = new DMeshAABBTree3(result, true);
                double near = Math.Max(0.5 * tol, tol - wayBack);
                double reach = 0;
                int nt = cover.Thin.Count;
                double[] aways = new double[nt];
                Action<int> evalThin = (i) => {
                    double sq;
                    rtree.FindNearestTriangle(cover.Thin[i].At, out sq);
                    aways[i] = Math.Sqrt(sq);
                };
                if (UseParallel && nt >= 64) gParallel.ForIndex(nt, evalThin);
                else for (int i = 0; i < nt; ++i) evalThin(i);
                for (int i = 0; i < nt; ++i) {
                    double away = aways[i];
                    if (!(away > near * (1 + 1e-9))) continue;
                    thinCnt++;
                    if (away > thinAway) thinAway = away;
                    double r = away + cover.Thin[i].Radius;
                    if (r > reach) reach = r;
                }
                if (thinAway > near + h && reach > bound) bound = reach;
            }
            MissingThinPoints = thinCnt;
            MissingThinDistance = thinAway * sInv;
            MissingBound = (bound + wayBack) * sInv;
            SurfaceComplete = bound + wayBack <= tol;
            OpenPatches = cover.Open.Count;
        }

        bool WayBack(DMesh3 result, double dev, int unc, double wayBack, double tol, Vector3d refPt, double sInv, bool recentred, Action<string> phase)
        {
            if (recentred) {
                dev += wayBack;
                foreach (int v in result.VertexIndices())
                    result.SetVertex(v, result.GetVertex(v) + refPt);
            }
            foreach (int v in result.VertexIndices())
                result.SetVertex(v, sInv * result.GetVertex(v));
            if (recentred && SelfIntersectionFree) {
                SelfIntersectionFree = !MeshRepairMetrics.HasSelfIntersections(result);
                wayBackBroke = !SelfIntersectionFree;
                phase("selfcheck");
            }
            if (SelfIntersectionFree && MeshRobustRepair.HasDegenerateTriangles(result)) {
                SelfIntersectionFree = false;
                wayBackBroke = true;
            }
            Result = result;
            BandDeviation = dev * sInv;
            UncertifiedTriangles = unc;
            bool bandWithin = dev <= tol;
            BandCertified = bandWithin && SurfaceComplete && SelfIntersectionFree;
            bool finite = result.VertexIndices().All(v => {
                Vector3d p = result.GetVertex(v);
                return MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z);
            });
            ResultStatus = (NonManifoldTriangles == 0 && finite && result.IsClosed() && !result.VertexIndices().Any(v => result.IsBowtieVertex(v)))
                ? MeshOffset.Status.Success : MeshOffset.Status.Failed;
            return ResultStatus == MeshOffset.Status.Success;
        }

        // =========================================================================
        // Stage 1: Parallel Top-Down Certified Two-Sided Slab Octree
        // =========================================================================
        AdaptiveOctree BuildCertifiedOctree(
            DMesh3 mesh, SlabAABBTree tree, double d, double ad, double h,
            Vector3d origin, int nx, int ny, int nz, double tauSlab, int kStop, double[] maxDeltaBByLevel,
            Dictionary<long, sbyte> nodeSigns, Dictionary<long, double> nodeFields,
            out double maxInsideU, out bool nothingKept, out bool tooLarge)
        {
            maxInsideU = 0;
            nothingKept = false;
            tooLarge = false;
            double sideWant = d > 0 ? 1.0 : -1.0;
            bool wantInside = d < 0;
            double cap = ad + 2.0 * h;
            double diag = Math.Sqrt(Math.Pow(nx * h, 2) + Math.Pow(ny * h, 2) + Math.Pow(nz * h, 2));
            double slack = 1e-11 * (1.0 + diag);
            double clearMargin = 1e-5 * (1.0 + diag);

            int ncx = nx - 1, ncy = ny - 1, ncz = nz - 1;
            int K = 0;
            while ((1L << K) < Math.Max(ncx, Math.Max(ncy, ncz))) ++K;

            var octree = new AdaptiveOctree(origin, h, nx, ny, nz, kStop);
            var curCells = new List<PendingCell> { new PendingCell(0, 0, 0, 0) };
            var triCache = BuildTriNormCache(mesh, ad, h);

            var oSw = Stopwatch.StartNew();
            for (int k = K; k >= 0; --k) {
                if (CancelF()) return octree;
                int count = curCells.Count;
                if (count == 0) break;
                if (count > MaxStoredNodes) { tooLarge = true; return octree; }

                double H = h * (1L << k);
                double R = 0.5 * Math.Sqrt(3.0) * H * (1.0 + 1e-12) + slack;
                double maxDist = cap + R;

                var tids = new int[count];
                var uVals = new double[count];
                var sides = new sbyte[count];
                var keep = new bool[count];
                var needClearSide = new bool[count];

                // 1. Parallel center distance queries & Rule E1 Lipschitz pruning
                Action<int> evalCenter = (q) => {
                    PendingCell cell = curCells[q];
                    Vector3d c = octree.CellCenter(k, cell.I, cell.J, cell.L);
                    double dsq;
                    int tid = tree.FindNearestTriangle(c, out dsq, maxDist);
                    double u = (tid == DMesh3.InvalidID) ? maxDist : Math.Min(Math.Sqrt(dsq), maxDist);
                    tids[q] = tid;
                    uVals[q] = u;
                    if (Math.Abs(u - ad) > R + slack) return;
                    keep[q] = true;
                    if (u > R + clearMargin) {
                        if (cell.ParentSide != 0) sides[q] = cell.ParentSide;
                        else needClearSide[q] = true;
                    }
                };
                if (UseParallel && count >= 64) gParallel.ForIndex(count, evalCenter);
                else for (int q = 0; q < count; ++q) evalCenter(q);

                // 2. Fixed Rule E2: connected-component clear-cell wrong-side pruning (u(c1) + u(c2) > H + 2*clearMargin)
                var clearIdx = new List<int>();
                var clearMap = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                for (int q = 0; q < count; ++q) {
                    if (!needClearSide[q]) continue;
                    PendingCell cell = curCells[q];
                    clearMap[OctreeKey.Pack3(cell.I, cell.J, cell.L)] = clearIdx.Count;
                    clearIdx.Add(q);
                }
                if (clearIdx.Count > 0) {
                    int m = clearIdx.Count;
                    int[] par = new int[m];
                    for (int a = 0; a < m; ++a) par[a] = a;
                    int FindR(int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; }
                    void Uni(int a, int b) { a = FindR(a); b = FindR(b); if (a != b) par[b] = a; }

                    for (int a = 0; a < m; ++a) {
                        PendingCell cell = curCells[clearIdx[a]];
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
                    var roots = new List<int>();
                    for (int a = 0; a < m; ++a) if (FindR(a) == a) roots.Add(a);
                    var rSide = new sbyte[m];
                    Action<int> evalRoot = (ri) => {
                        int a = roots[ri];
                        PendingCell cell = curCells[clearIdx[a]];
                        rSide[a] = tree.IsInside(octree.CellCenter(k, cell.I, cell.J, cell.L)) ? (sbyte)-1 : (sbyte)1;
                    };
                    if (UseParallel && roots.Count >= 16) gParallel.ForIndex(roots.Count, evalRoot);
                    else for (int ri = 0; ri < roots.Count; ++ri) evalRoot(ri);

                    for (int a = 0; a < m; ++a) {
                        sbyte sd = rSide[FindR(a)];
                        int q = clearIdx[a];
                        sides[q] = sd;
                        if ((sd < 0) != wantInside) keep[q] = false;
                    }
                }
                for (int q = 0; q < count; ++q) {
                    if (keep[q] && sides[q] != 0 && ((sides[q] < 0) != wantInside))
                        keep[q] = false;
                }

                // 3. Parallel Certified Two-Sided Slab Leaf test (1 <= k <= kStop)
                byte[] outcomes = null;
                OctreeLeaf[] acceptedArr = null;
                var grazingCornerRecords = (k >= 1 && k <= kStop) ? new List<(long key, sbyte sign, double field)>[count] : null;

                if (k >= 1 && k <= kStop && maxDeltaBByLevel[k] > 0) {
                    outcomes = new byte[count];
                    acceptedArr = new OctreeLeaf[count];
                    double maxDeltaB = maxDeltaBByLevel[k];

                    Action<int, SlabScratch> testSlab = (q, sc) => {
                        if (!keep[q] || tids[q] == DMesh3.InvalidID) return;
                        PendingCell cell = curCells[q];
                        if (SmallCells != null && SmallCells[k].Contains(OctreeKey.Pack3(cell.I, cell.J, cell.L))) return;
                        AxisAlignedBox3d B = octree.CellBox(k, cell.I, cell.J, cell.L);
                        CellCorners(B, sc.Corners);
                        int outcome = TryAcceptSlabLeaf(
                            mesh, tree, triCache, B, k, cell.I, cell.J, cell.L, tids[q], sides[q],
                            d, ad, sideWant, wantInside, h, tauSlab, maxDeltaB, diag, slack,
                            sc, out OctreeLeaf acc, out List<(long key, sbyte sign, double field)> grazed);
                        outcomes[q] = (byte)outcome;
                        acceptedArr[q] = acc;
                        if (outcome == 2 && grazed != null && grazed.Count > 0)
                            grazingCornerRecords[q] = grazed;
                    };
                    if (UseParallel && count >= 32) gParallel.ForRange(count, () => new SlabScratch(), testSlab);
                    else {
                        var sc = new SlabScratch();
                        for (int q = 0; q < count; ++q) testSlab(q, sc);
                    }
                }

                // 4. Deterministic merge & child emission in canonical (L, J, I) order
                var nextCells = new List<PendingCell>();
                for (int q = 0; q < count; ++q) {
                    if (!keep[q]) continue;
                    PendingCell cell = curCells[q];
                    if (outcomes != null) {
                        if (outcomes[q] == 1) continue; // Proven Empty (Rule E3 or E4)
                        if (outcomes[q] == 2) {
                            octree.AddLeaf(acceptedArr[q]);
                            if (grazingCornerRecords[q] != null) {
                                var list = grazingCornerRecords[q];
                                for (int gi = 0; gi < list.Count; ++gi) {
                                    var rec = list[gi];
                                    nodeSigns[rec.key] = rec.sign;
                                    nodeFields[rec.key] = rec.field;
                                }
                            }
                            continue;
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
                                nextCells.Add(new PendingCell(ci, cj, cl, sides[q]));
                        }
                    }
                }
                curCells = nextCells;
            }

            // Check if every single cell was proven Empty
            bool anyLeaf = false;
            for (int lv = 0; lv <= kStop; ++lv) if (octree.ByLevel[lv].Count > 0) { anyLeaf = true; break; }
            if (!anyLeaf) { nothingKept = true; return octree; }

            PhaseMilliseconds["o_lvl"] = oSw.ElapsedMilliseconds;
            SettleOctree(octree, tree, d, ad, h, nodeSigns, nodeFields, null, ref maxInsideU, out tooLarge);
            return octree;
        }

        // small: the cells that have to be small (per level), or null. From the leaves to the grid that is contoured: neighbours at most one level apart, the signs at the corners, and no
        // large cell beside smaller ones that show another surface than it does
        void SettleOctree(AdaptiveOctree octree, SlabAABBTree tree, double d, double ad, double h, Dictionary<long, sbyte> nodeSigns, Dictionary<long, double> nodeFields, HashSet<long>[] small,
            ref double maxInsideU, out bool tooLarge)
        {
            tooLarge = false;
            double cap = ad + 2.0 * h, sideWant = d > 0 ? 1.0 : -1.0;
            int kStop = octree.MaxLevel, ncx = octree.Nx - 1, ncy = octree.Ny - 1, ncz = octree.Nz - 1;
            var oSw = Stopwatch.StartNew();
            // Cached exact node sign evaluation helper for splits and transition consistency
            // the sign at a node from the slab of a leaf, else from the distance (reads only)
            NodeSign SlabCornerSign(OctreeLeaf slab, int fx, int fy, int fz)
            {
                Vector3d p = octree.NodePos(fx, fy, fz);
                double sv = slab.PlaneN.Dot(p) - slab.PlaneAlpha;
                if (sv > slab.SlabDelta) return new NodeSign { Sign = -1 };
                if (sv < -slab.SlabDelta) return new NodeSign { Sign = 1 };
                double dsq;
                int tt = tree.FindNearestTriangle(p, out dsq, cap);
                double fval = d - sideWant * ((tt == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap));
                return new NodeSign { Sign = fval > 0 ? (sbyte)1 : (sbyte)-1, Measured = true, Field = fval };
            }
            sbyte EvalSlabCornerSign(OctreeLeaf slab, int fx, int fy, int fz)
            {
                long nk = OctreeKey.Pack3(fx, fy, fz);
                if (nodeSigns.TryGetValue(nk, out sbyte cached)) return cached;
                NodeSign ns = SlabCornerSign(slab, fx, fy, fz);
                nodeSigns[nk] = ns.Sign;
                if (ns.Measured) nodeFields[nk] = ns.Field;
                return ns.Sign;
            }

            // Step 1b: 2:1 Balancing + iterative 1-level refinement of non-single-patch children
            var needRefineQueue = new Queue<OctreeLeaf>();
            var chCorners = new Vector3d[8];
            Action<OctreeLeaf, List<OctreeLeaf>> splitOne = (parent, outChildren) => {
                int ck = parent.Level - 1;
                int ci0 = parent.I * 2, cj0 = parent.J * 2, cl0 = parent.L * 2;
                int cspan = 1 << ck;
                for (int ch = 0; ch < 8; ++ch) {
                    int ci = ci0 + (ch & 1), cj = cj0 + ((ch >> 1) & 1), cl = cl0 + ((ch >> 2) & 1);
                    if (((long)ci << ck) >= ncx || ((long)cj << ck) >= ncy || ((long)cl << ck) >= ncz) continue;
                    AxisAlignedBox3d cb = octree.CellBox(ck, ci, cj, cl);
                    CellCorners(cb, chCorners);
                    int mask = 0;
                    bool allAbove = true, allBelow = true;
                    int fx0 = ci << ck, fy0 = cj << ck, fz0 = cl << ck;
                    for (int q = 0; q < 8; ++q) {
                        double sv = parent.PlaneN.Dot(chCorners[q]) - parent.PlaneAlpha;
                        if (sv <= parent.SlabDelta) allAbove = false;
                        if (sv >= -parent.SlabDelta) allBelow = false;
                        int nfx = fx0 + ((q & 1) != 0 ? cspan : 0);
                        int nfy = fy0 + (((q >> 1) & 1) != 0 ? cspan : 0);
                        int nfz = fz0 + (((q >> 2) & 1) != 0 ? cspan : 0);
                        sbyte sgn = EvalSlabCornerSign(parent, nfx, nfy, nfz);
                        if (sgn > 0) mask |= (1 << q);
                    }
                    if (allAbove || allBelow) continue; // Strictly in P+ or P- -> Empty!
                    bool singlePatch = mask != 0 && mask != 255 && IsSinglePatchMask(mask);
                    if (singlePatch) {
                        outChildren.Add(new OctreeLeaf {
                            Level = (byte)ck, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Certified,
                            PlaneN = parent.PlaneN, PlaneAlpha = parent.PlaneAlpha,
                            SlabDelta = parent.SlabDelta, EtaMax = parent.EtaMax,
                            SeedTriId = parent.SeedTriId, HasSignChange = true
                        });
                    } else if (ck == 0) {
                        outChildren.Add(new OctreeLeaf {
                            Level = 0, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Fine, HasSignChange = (mask != 0 && mask != 255)
                        });
                    } else {
                        var sub = new OctreeLeaf {
                            Level = (byte)ck, I = ci, J = cj, L = cl,
                            Kind = LeafKind.Collar,
                            PlaneN = parent.PlaneN, PlaneAlpha = parent.PlaneAlpha,
                            SlabDelta = parent.SlabDelta, EtaMax = parent.EtaMax,
                            SeedTriId = parent.SeedTriId, HasSignChange = false
                        };
                        outChildren.Add(sub);
                        needRefineQueue.Enqueue(sub);
                    }
                }
            };

            if (small != null) {
                octree.Added = new List<OctreeLeaf>();      // (only what changes here is looked at again)
                var large = new List<OctreeLeaf>();
                for (int k = 1; k <= kStop; ++k) foreach (OctreeLeaf leaf in octree.ByLevel[k].Values) if (small[k].Contains(OctreeKey.Pack3(leaf.I, leaf.J, leaf.L))) large.Add(leaf);
                large.Sort((x, y) => x.Level != y.Level ? y.Level.CompareTo(x.Level) : x.L != y.L ? x.L.CompareTo(y.L) : x.J != y.J ? x.J.CompareTo(y.J) : x.I.CompareTo(y.I));
                var parts = new List<OctreeLeaf>(8);
                for (int i = 0; i < large.Count; ++i) {      // (grows)
                    octree.RemoveLeaf(large[i]);
                    parts.Clear();
                    splitOne(large[i], parts);
                    foreach (OctreeLeaf part in parts) {
                        octree.AddLeaf(part);
                        if (part.Level > 0 && small[part.Level].Contains(OctreeKey.Pack3(part.I, part.J, part.L))) large.Add(part);
                    }
                }
            }
            octree.Balance2To1(splitOne);
            DrainNeedRefine(octree, needRefineQueue, splitOne);
            PhaseMilliseconds["o_bal"] = oSw.ElapsedMilliseconds; oSw.Restart();

            // Step 1c: Evaluate all level-0 Fine corners in parallel (reusing SlabLeaf P+/P- proven signs!)
            EvaluateFineCorners(tree, octree, d, ad, h, cap, nodeSigns, nodeFields, ref maxInsideU, out tooLarge);
            PhaseMilliseconds["o_fine"] = oSw.ElapsedMilliseconds; oSw.Restart();
            if (tooLarge || CancelF()) return;

            // Step 1d: Transition Consistency Pass (Theorem 3 / Attack C Killer 1):
            // Ensure every subdivided coarse edge and face of every SlabLeaf matches the fine sign topology.
            var badTransition = new List<OctreeLeaf>();
            var tmpChildren = new List<OctreeLeaf>(8);
            if (small == null) octree.Added = null;
            const int CheckPart = 256;
            while (!CancelF()) {
                badTransition.Clear();
                // after the first round only what was added, and what is around it, can have changed
                List<OctreeLeaf>[] changed = octree.Added != null ? octree.AddedAndAround() : null;
                octree.Added = new List<OctreeLeaf>();
                for (int k = 1; k <= kStop; ++k) {
                    if (octree.ByLevel[k].Count == 0 || octree.ByLevel[k - 1].Count == 0) continue;
                    int span = 1 << k;
                    int half = span >> 1;
                    List<OctreeLeaf> lvList = changed != null ? changed[k] : new List<OctreeLeaf>(octree.ByLevel[k].Values);
                    // the signs that are not known yet are kept per part and written afterwards in the order of the cells: the same as one cell after the other
                    int parts = (lvList.Count + CheckPart - 1) / CheckPart;
                    var bad = new List<OctreeLeaf>[parts];
                    var signs = new Dictionary<long, NodeSign>[parts];
                    Action<int> checkPart = (part) => {
                        var found = new Dictionary<long, NodeSign>(EdgeKeyComparer.Instance);
                        Func<OctreeLeaf, int, int, int, sbyte> sign = (leaf, fx, fy, fz) => {
                            long nk = OctreeKey.Pack3(fx, fy, fz);
                            if (nodeSigns.TryGetValue(nk, out sbyte cached)) return cached;
                            if (!found.TryGetValue(nk, out NodeSign ns)) found[nk] = ns = SlabCornerSign(leaf, fx, fy, fz);
                            return ns.Sign;
                        };
                        for (int idx = part * CheckPart; idx < Math.Min(lvList.Count, (part + 1) * CheckPart); ++idx) {
                            OctreeLeaf lf = lvList[idx];
                            if (lf.Kind == LeafKind.Empty || !TouchesFinerLevel(octree, lf, span, half) || !HasTransitionInconsistency(octree, lf, span, half, sign)) continue;
                            (bad[part] ?? (bad[part] = new List<OctreeLeaf>())).Add(lf);
                        }
                        if (found.Count > 0) signs[part] = found;
                    };
                    if (UseParallel && parts > 1) gParallel.ForIndex(parts, checkPart);
                    else for (int part = 0; part < parts; ++part) checkPart(part);
                    for (int part = 0; part < parts; ++part) {
                        if (bad[part] != null) badTransition.AddRange(bad[part]);
                        if (signs[part] == null) continue;
                        foreach (var kv in signs[part]) {
                            if (nodeSigns.ContainsKey(kv.Key)) continue;
                            nodeSigns[kv.Key] = kv.Value.Sign;
                            if (kv.Value.Measured) nodeFields[kv.Key] = kv.Value.Field;
                        }
                    }
                }
                if (badTransition.Count == 0) break;
                badTransition.Sort((a, b) => {
                    int c = b.Level.CompareTo(a.Level); if (c != 0) return c;
                    c = a.L.CompareTo(b.L); if (c != 0) return c;
                    c = a.J.CompareTo(b.J); if (c != 0) return c;
                    return a.I.CompareTo(b.I);
                });
                int prevFineCount = octree.ByLevel[0].Count;
                for (int bi = 0; bi < badTransition.Count; ++bi) {
                    OctreeLeaf bad = badTransition[bi];
                    if (!octree.ContainsLeaf(bad)) continue;
                    TransitionRefineSplits++;
                    octree.RemoveLeaf(bad);
                    tmpChildren.Clear();
                    splitOne(bad, tmpChildren);
                    for (int ci = 0; ci < tmpChildren.Count; ++ci) octree.AddLeaf(tmpChildren[ci]);
                }
                octree.Balance2To1(splitOne);
                DrainNeedRefine(octree, needRefineQueue, splitOne);
                if (octree.ByLevel[0].Count > prevFineCount) {
                    EvaluateFineCorners(tree, octree, d, ad, h, cap, nodeSigns, nodeFields, ref maxInsideU, out tooLarge);
                    if (tooLarge) return;
                }
            }
            octree.Added = null;
            PhaseMilliseconds["o_trans"] = oSw.ElapsedMilliseconds;

            return;
        }

        static void DrainNeedRefine(AdaptiveOctree octree, Queue<OctreeLeaf> needRefineQueue, Action<OctreeLeaf, List<OctreeLeaf>> splitOne)
        {
            var tmpCh = new List<OctreeLeaf>(8);
            bool anyRef = false;
            while (needRefineQueue.Count > 0) {
                OctreeLeaf bad = needRefineQueue.Dequeue();
                if (!octree.ContainsLeaf(bad)) continue;
                anyRef = true;
                octree.RemoveLeaf(bad);
                tmpCh.Clear();
                splitOne(bad, tmpCh);
                for (int i = 0; i < tmpCh.Count; ++i) octree.AddLeaf(tmpCh[i]);
            }
            if (anyRef) octree.Balance2To1(splitOne);
        }

        struct NodeSign { public sbyte Sign; public bool Measured; public double Field; }

        static bool TouchesFinerLevel(AdaptiveOctree octree, OctreeLeaf leaf, int span, int half)
        {
            int k = leaf.Level;
            var fineMap = octree.ByLevel[k - 1];
            int km = k - 1;
            int fx0 = leaf.I << k, fy0 = leaf.J << k, fz0 = leaf.L << k;
            int maxX = octree.Nx - 1, maxY = octree.Ny - 1, maxZ = octree.Nz - 1;
            // Check 26-neighbor shell at step = half (exact for 2:1 balance: catches all face- and edge-adjacent level-(k-1) leaves!)
            for (int oz = -half; oz <= span; oz += half) {
                int pz = fz0 + (oz == -half ? -1 : oz);
                if (pz < 0 || pz >= maxZ) continue;
                int kz = pz >> km;
                bool inZ = oz >= 0 && oz < span;
                for (int oy = -half; oy <= span; oy += half) {
                    int py = fy0 + (oy == -half ? -1 : oy);
                    if (py < 0 || py >= maxY) continue;
                    int ky = py >> km;
                    bool inY = oy >= 0 && oy < span;
                    for (int ox = -half; ox <= span; ox += half) {
                        if (inZ && inY && ox >= 0 && ox < span) continue;
                        int px = fx0 + (ox == -half ? -1 : ox);
                        if (px < 0 || px >= maxX) continue;
                        if (fineMap.ContainsKey(OctreeKey.Pack3(px >> km, ky, kz))) return true;
                    }
                }
            }
            return false;
        }

        // Check all 12 edges and 6 faces of SlabLeaf for any 2:1 transition sign mismatch (zero-alloc, exact under 2:1 balance!)
        static bool HasTransitionInconsistency(AdaptiveOctree octree, OctreeLeaf leaf, int span, int half, Func<OctreeLeaf, int, int, int, sbyte> evalSign)
        {
            int k = leaf.Level;
            var fineMap = octree.ByLevel[k - 1];
            if (fineMap.Count == 0) return false;
            int km = k - 1;
            int fx0 = leaf.I << k, fy0 = leaf.J << k, fz0 = leaf.L << k;
            int maxX = octree.Nx - 1, maxY = octree.Ny - 1, maxZ = octree.Nz - 1;

            bool HasFinerAt(int px, int py, int pz)
            {
                if (px < 0 || py < 0 || pz < 0 || px >= maxX || py >= maxY || pz >= maxZ) return false;
                return fineMap.ContainsKey(OctreeKey.Pack3(px >> km, py >> km, pz >> km));
            }

            // 1. Check all 12 coarse edges: if any quadrant neighbor is at level k-1, midpoint sign must agree when ends match
            for (int axis = 0; axis < 3; ++axis) {
                for (int lv = 0; lv < 2; ++lv)
                for (int lu = 0; lu < 2; ++lu) {
                    int sx = fx0, sy = fy0, sz = fz0;
                    if (axis == 0) { sy += lu * span; sz += lv * span; }
                    else if (axis == 1) { sz += lu * span; sx += lv * span; }
                    else { sx += lu * span; sy += lv * span; }

                    bool edgeSubdivided = false;
                    for (int q = 0; q < 4 && !edgeSubdivided; ++q) {
                        int du = (q == 0 || q == 3) ? -1 : 0;
                        int dv = (q == 0 || q == 1) ? -1 : 0;
                        int px = sx, py = sy, pz = sz;
                        if (axis == 0) { py += du; pz += dv; }
                        else if (axis == 1) { pz += du; px += dv; }
                        else { px += du; py += dv; }
                        if (HasFinerAt(px, py, pz)) { edgeSubdivided = true; break; }
                        if (axis == 0) px += half; else if (axis == 1) py += half; else pz += half;
                        if (HasFinerAt(px, py, pz)) { edgeSubdivided = true; break; }
                    }
                    if (!edgeSubdivided) continue;
                    int ex = sx + (axis == 0 ? span : 0), ey = sy + (axis == 1 ? span : 0), ez = sz + (axis == 2 ? span : 0);
                    int mx = sx + (axis == 0 ? half : 0), my = sy + (axis == 1 ? half : 0), mz = sz + (axis == 2 ? half : 0);
                    sbyte s0 = evalSign(leaf, sx, sy, sz);
                    sbyte s1 = evalSign(leaf, ex, ey, ez);
                    sbyte sm = evalSign(leaf, mx, my, mz);
                    if (s0 == s1 && sm != s0) return true;
                }
            }

            // 2. Check all 6 coarse faces: if any of the 4 adjacent fine quadrants is at level k-1, check all 9 face nodes
            for (int axis = 0; axis < 3; ++axis) {
                for (int side = 0; side < 2; ++side) {
                    int bx = fx0 + (axis == 0 ? side * span : 0);
                    int by = fy0 + (axis == 1 ? side * span : 0);
                    int bz = fz0 + (axis == 2 ? side * span : 0);
                    int nbOff = side == 0 ? -1 : 0;
                    bool faceSubdivided = false;
                    for (int sv = 0; sv < 2 && !faceSubdivided; ++sv)
                    for (int su = 0; su < 2 && !faceSubdivided; ++su) {
                        int px = bx, py = by, pz = bz;
                        if (axis == 0) { px += nbOff; py += su * half; pz += sv * half; }
                        else if (axis == 1) { py += nbOff; pz += su * half; px += sv * half; }
                        else { pz += nbOff; px += su * half; py += sv * half; }
                        if (HasFinerAt(px, py, pz)) faceSubdivided = true;
                    }
                    if (!faceSubdivided) continue;
                    sbyte EvalGrid(int gi, int gj)
                    {
                        int px = bx, py = by, pz = bz;
                        if (axis == 0) { py += gi * half; pz += gj * half; }
                        else if (axis == 1) { pz += gi * half; px += gj * half; }
                        else { px += gi * half; py += gj * half; }
                        return evalSign(leaf, px, py, pz);
                    }
                    sbyte g00 = EvalGrid(0, 0), g10 = EvalGrid(1, 0), g20 = EvalGrid(2, 0);
                    sbyte g01 = EvalGrid(0, 1), g11 = EvalGrid(1, 1), g21 = EvalGrid(2, 1);
                    sbyte g02 = EvalGrid(0, 2), g12 = EvalGrid(1, 2), g22 = EvalGrid(2, 2);
                    bool c00 = g00 > 0, c20 = g20 > 0, c22 = g22 > 0, c02 = g02 > 0;
                    if (c00 == c20 && c20 == c22 && c22 == c02) {
                        if ((g10 > 0) != c00 || (g01 > 0) != c00 || (g11 > 0) != c00 || (g21 > 0) != c00 || (g12 > 0) != c00)
                            return true;
                    }
                    if (g00 == g20 && g10 != g00) return true;
                    if (g20 == g22 && g21 != g20) return true;
                    if (g22 == g02 && g12 != g22) return true;
                    if (g02 == g00 && g01 != g02) return true;
                    bool b00 = g00 > 0, b10 = g10 > 0, b20 = g20 > 0;
                    bool b01 = g01 > 0, b11 = g11 > 0, b21 = g21 > 0;
                    bool b02 = g02 > 0, b12 = g12 > 0, b22 = g22 > 0;
                    if (b00 == b11 && b10 == b01 && b00 != b10) return true;
                    if (b10 == b21 && b20 == b11 && b10 != b20) return true;
                    if (b01 == b12 && b11 == b02 && b01 != b11) return true;
                    if (b11 == b22 && b21 == b12 && b11 != b21) return true;
                }
            }
            return false;
        }

        void EvaluateFineCorners(
            SlabAABBTree tree, AdaptiveOctree octree, double d, double ad, double h, double cap,
            Dictionary<long, sbyte> nodeSigns, Dictionary<long, double> nodeFields,
            ref double maxInsideU, out bool tooLarge)
        {
            tooLarge = false;
            int nFine = octree.ByLevel[0].Count;
            if (nFine == 0) return;
            var fineCorners = new Dictionary<long, byte>((int)Math.Min(MaxStoredNodes, (long)nFine * 2 + 16), EdgeKeyComparer.Instance);
            foreach (var kv in octree.ByLevel[0]) {
                OctreeLeaf leaf = kv.Value;
                if (leaf.Kind != LeafKind.Fine) continue;
                for (int q = 0; q < 8; ++q) {
                    long nk = OctreeKey.Pack3(leaf.I + (q & 1), leaf.J + ((q >> 1) & 1), leaf.L + ((q >> 2) & 1));
                    if (!nodeSigns.ContainsKey(nk) && !fineCorners.ContainsKey(nk)) fineCorners[nk] = 1;
                }
            }
            if (fineCorners.Count == 0) return;
            if (fineCorners.Count > MaxStoredNodes) { tooLarge = true; return; }

            long[] keys = new long[fineCorners.Count];
            fineCorners.Keys.CopyTo(keys, 0);

            int n = keys.Length;
            sbyte[] provenSign = new sbyte[n];
            double[] uArr = new double[n];
            bool[] evaluated = new bool[n];
            double reach = 1.5 * h;

            // Parallel: check adjacent level-1 SlabLeaf P+/P- ONLY (by 2:1 balance, level-0 Fine corners can ONLY touch level 0 or 1!)
            var lvl1 = octree.MaxLevel >= 1 ? octree.ByLevel[1] : null;
            bool hasLvl1 = lvl1 != null && lvl1.Count > 0;
            int maxX1 = (octree.Nx - 2) >> 1, maxY1 = (octree.Ny - 2) >> 1, maxZ1 = (octree.Nz - 2) >> 1;

            Action<int> evalNode = (idx) => {
                long nk = keys[idx];
                int xi = OctreeKey.UnpackI(nk), yi = OctreeKey.UnpackJ(nk), zi = OctreeKey.UnpackL(nk);
                Vector3d p = octree.NodePos(xi, yi, zi);
                if (hasLvl1) {
                    // Distinct level-1 coords touching fine node (xi, yi, zi):
                    // if xi is odd, (xi-1)>>1 == xi>>1 (only 1 distinct coord along x!); if even, two coords (xi>>1)-1 and xi>>1.
                    int ax0 = (xi - 1) >> 1, ax1 = xi >> 1;
                    int ay0 = (yi - 1) >> 1, ay1 = yi >> 1;
                    int az0 = (zi - 1) >> 1, az1 = zi >> 1;
                    if (ax0 < 0) ax0 = ax1; if (ax1 > maxX1) ax1 = ax0;
                    if (ay0 < 0) ay0 = ay1; if (ay1 > maxY1) ay1 = ay0;
                    if (az0 < 0) az0 = az1; if (az1 > maxZ1) az1 = az0;
                    for (int az = az0; az <= az1; ++az)
                    for (int ay = ay0; ay <= ay1; ++ay)
                    for (int ax = ax0; ax <= ax1; ++ax) {
                        if (lvl1.TryGetValue(OctreeKey.Pack3(ax, ay, az), out OctreeLeaf nb) &&
                            (nb.Kind == LeafKind.Certified || nb.Kind == LeafKind.Collar)) {
                            double sv = nb.PlaneN.Dot(p) - nb.PlaneAlpha;
                            if (sv > nb.SlabDelta) { provenSign[idx] = -1; return; }
                            if (sv < -nb.SlabDelta) { provenSign[idx] = 1; return; }
                        }
                    }
                }
                double dsq;
                int t = tree.FindNearestTriangle(p, out dsq, cap);
                uArr[idx] = (t == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
                evaluated[idx] = true;
            };
            if (UseParallel && n >= 64) gParallel.ForIndex(n, evalNode);
            else for (int i = 0; i < n; ++i) evalNode(i);

            // Far-node connected components for IsInside sign propagation (lock-free parallel union-find!)
            var farIdx = new List<int>(n);
            var farMap = new Dictionary<long, int>(n, EdgeKeyComparer.Instance);
            for (int i = 0; i < n; ++i) {
                if (evaluated[i] && uArr[i] > reach) {
                    farMap[keys[i]] = farIdx.Count;
                    farIdx.Add(i);
                }
            }
            sbyte[] meshSide = new sbyte[n]; // -1 inside M, +1 outside M, 0 near M
            if (farIdx.Count > 0) {
                int m = farIdx.Count;
                int[] par = new int[m];
                int[] rank = new int[m];
                for (int a = 0; a < m; ++a) { par[a] = a; rank[a] = a; }

                Action<int> uniteNode = (a) => {
                    long nk = keys[farIdx[a]];
                    int xi = OctreeKey.UnpackI(nk), yi = OctreeKey.UnpackJ(nk), zi = OctreeKey.UnpackL(nk);
                    if (farMap.TryGetValue(OctreeKey.Pack3(xi + 1, yi, zi), out int b1)) MeshOffset.unite(par, rank, a, b1);
                    if (farMap.TryGetValue(OctreeKey.Pack3(xi, yi + 1, zi), out int b2)) MeshOffset.unite(par, rank, a, b2);
                    if (farMap.TryGetValue(OctreeKey.Pack3(xi, yi, zi + 1), out int b3)) MeshOffset.unite(par, rank, a, b3);
                };
                if (UseParallel && m >= 256) gParallel.ForIndex(m, uniteNode);
                else for (int a = 0; a < m; ++a) uniteNode(a);

                var roots = new List<int>();
                for (int a = 0; a < m; ++a) if (MeshOffset.root_of(par, a) == a) roots.Add(a);
                var rSide = new sbyte[m];
                Action<int> evalRoot = (ri) => {
                    int a = roots[ri];
                    long nk = keys[farIdx[a]];
                    Vector3d p = octree.NodePos(OctreeKey.UnpackI(nk), OctreeKey.UnpackJ(nk), OctreeKey.UnpackL(nk));
                    rSide[a] = tree.IsInside(p) ? (sbyte)-1 : (sbyte)1;
                };
                if (UseParallel && roots.Count >= 16) gParallel.ForIndex(roots.Count, evalRoot);
                else for (int ri = 0; ri < roots.Count; ++ri) evalRoot(ri);

                for (int a = 0; a < m; ++a) {
                    int idx = farIdx[a];
                    meshSide[idx] = rSide[MeshOffset.root_of(par, a)];
                }
            }

            // Record proven signs, far-node fields, and near-node fields
            double localMaxU = maxInsideU;
            for (int i = 0; i < n; ++i) {
                long nk = keys[i];
                if (!evaluated[i]) {
                    nodeSigns[nk] = provenSign[i];
                    continue;
                }
                double u = uArr[i];
                sbyte ms = meshSide[i];
                if (ms <= 0 && u > localMaxU) localMaxU = u;
                if (ms != 0) {
                    double fv = d - (ms < 0 ? -u : u);
                    nodeFields[nk] = fv;
                    nodeSigns[nk] = fv > 0 ? (sbyte)1 : (sbyte)-1;
                } else {
                    // Near node (u <= 1.5h < |d|): F = d - (+-u) ALWAYS has the exact sign of d!
                    nodeSigns[nk] = d > 0 ? (sbyte)1 : (sbyte)-1;
                    // Do NOT store fabricated meshSide field value unless neighbor far node gives exact mesh side
                }
            }
            maxInsideU = localMaxU;
        }

        sealed class TriNormCache
        {
            public readonly bool[] Ok;
            public readonly Vector3d[] Normal;
            public readonly double[] Err;
            public readonly double[] Longest;
            public TriNormCache(int cap)
            {
                Ok = new bool[cap]; Normal = new Vector3d[cap]; Err = new double[cap]; Longest = new double[cap];
            }
        }

        static TriNormCache BuildTriNormCache(DMesh3 mesh, double ad, double h)
        {
            var c = new TriNormCache(mesh.MaxTriangleID);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, v = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices()) {
                if (MeshOffset.unit_normal(mesh, t, ad, h, out Vector3d n, out double err, out _)) {
                    c.Ok[t] = true;
                    c.Normal[t] = n;
                    c.Err[t] = err;
                    mesh.GetTriVertices(t, ref a, ref b, ref v);
                    c.Longest[t] = Math.Max((b - a).Length, Math.Max((v - b).Length, (a - v).Length));
                }
            }
            return c;
        }

        // =========================================================================
        // Certified Two-Sided Slab Leaf Test (Theorem 1 + Theorem 2 + Rules E3/E4)
        // Returns: 0 = Subdivide, 1 = Empty (Rule E3 or E4), 2 = Accepted SlabLeaf.
        // =========================================================================
        static int TryAcceptSlabLeaf(
            DMesh3 mesh, SlabAABBTree tree, TriNormCache triCache, AxisAlignedBox3d B,
            int k, int cellI, int cellJ, int cellL, int seedTid, sbyte cellSide,
            double d, double ad, double sideWant, bool wantInside, double h, double tauSlab, double maxDeltaB, double diag, double slack,
            SlabScratch sc, out OctreeLeaf accepted, out List<(long key, sbyte sign, double field)> grazedOut)
        {
            accepted = null;
            grazedOut = null;
            if (!triCache.Ok[seedTid]) return 0;
            Vector3d n0 = triCache.Normal[seedTid];

            double maxDeltaWall = maxDeltaB - 0.04 * tauSlab;
            if (maxDeltaWall <= 0) return 0;
            int maxPatchTris = k <= 2 ? 128 : 256;
            double edgePad = 1e-9 * (1.0 + diag);

            AxisAlignedBox3d Bpad = B;
            Bpad.Expand(4.0 * edgePad);
            CellCorners(Bpad, sc.BPadCorners);

            Vector3d nOut = n0;
            Vector3d.MakePerpVectors(ref nOut, out Vector3d uAxis, out Vector3d vAxis);
            ConvexHull2D(sc.BPadCorners, uAxis, vAxis, sc.HullTmp, sc.QPolyPad);
            double qMinU = double.PositiveInfinity, qMaxU = double.NegativeInfinity;
            double qMinV = double.PositiveInfinity, qMaxV = double.NegativeInfinity;
            for (int i = 0; i < sc.QPolyPad.Count; ++i) {
                Vector2d qpt = sc.QPolyPad[i];
                if (qpt.x < qMinU) qMinU = qpt.x; if (qpt.x > qMaxU) qMaxU = qpt.x;
                if (qpt.y < qMinV) qMinV = qpt.y; if (qpt.y > qMaxV) qMaxV = qpt.y;
            }
            Vector2d qCenter = new Vector2d(uAxis.Dot(B.Center), vAxis.Dot(B.Center));

            sc.Visited.Clear();
            sc.Queue.Clear();
            sc.PatchTris.Clear();
            sc.Visited.Add(seedTid);
            sc.Queue.Enqueue(seedTid);

            bool seedCoversCenter = false;
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            Vector3d weightedN = Vector3d.Zero;

            while (sc.Queue.Count > 0) {
                int t = sc.Queue.Dequeue();
                if (sc.PatchTris.Count >= maxPatchTris) return 0;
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

                ClipTriToConvex2D(pa, pb, pc, sc.QPolyPad, sc.Clipped, sc.ClipWork);
                if (sc.Clipped.Count < 3) continue;
                double areaClip = PolyArea2D(sc.Clipped);
                if (areaClip <= 1e-22) continue;

                if (!triCache.Ok[t]) return 0;
                Vector3d nt = triCache.Normal[t];
                if (nt.Dot(n0) <= 0.25) return 0; // Attack C Serious Hole 3: limit height-lift slope <= 4x

                sc.PatchTris.Add(t);
                weightedN += areaClip * nt;
                if (!seedCoversCenter && PointInTri2D(qCenter, pa, pb, pc)) seedCoversCenter = true;

                Index3i nbrs = mesh.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j) {
                    int nb = nbrs[j];
                    if (nb != DMesh3.InvalidID && sc.Visited.Add(nb))
                        sc.Queue.Enqueue(nb);
                }
            }
            if (sc.PatchTris.Count == 0 || !seedCoversCenter) return 0;

            sc.PatchSet.Clear();
            for (int i = 0; i < sc.PatchTris.Count; ++i) sc.PatchSet.Add(sc.PatchTris[i]);

            bool ComputePatchHeights(Vector3d candN, out double outHMin, out double outHMax, out double outLiftErr)
            {
                Vector3d cn = candN;
                Vector3d.MakePerpVectors(ref cn, out Vector3d cu, out Vector3d cv);
                ConvexHull2D(sc.Corners, cu, cv, sc.HullTmp, sc.QPolyRef);
                Vector2d qc = new Vector2d(cu.Dot(B.Center), cv.Dot(B.Center));
                outHMin = double.PositiveInfinity; outHMax = double.NegativeInfinity; outLiftErr = 0;
                bool covC = false;
                double Hcell = B.Width;
                for (int pi = 0; pi < sc.PatchTris.Count; ++pi) {
                    int t = sc.PatchTris[pi];
                    if (!triCache.Ok[t]) return false;
                    Vector3d nt = triCache.Normal[t];
                    double denom = nt.Dot(cn);
                    if (denom <= 0.25) return false;
                    mesh.GetTriVertices(t, ref va, ref vb, ref vc);
                    double lErr = (triCache.Err[t] * (triCache.Longest[t] + Hcell) + 1e-11 * (1.0 + diag)) / denom;
                    if (lErr > outLiftErr) outLiftErr = lErr;

                    Vector2d pa = new Vector2d(cu.Dot(va), cv.Dot(va));
                    Vector2d pb = new Vector2d(cu.Dot(vb), cv.Dot(vb));
                    Vector2d pc = new Vector2d(cu.Dot(vc), cv.Dot(vc));
                    if (!covC && PointInTri2D(qc, pa, pb, pc)) covC = true;
                    ClipTriToConvex2D(pa, pb, pc, sc.QPolyRef, sc.Clipped, sc.ClipWork);
                    if (sc.Clipped.Count < 3) continue;
                    double tPlaneD = nt.Dot(va);
                    for (int i = 0; i < sc.Clipped.Count; ++i) {
                        Vector3d basePt = sc.Clipped[i].x * cu + sc.Clipped[i].y * cv;
                        double hVal = (tPlaneD - nt.Dot(basePt)) / denom;
                        if (hVal < outHMin) outHMin = hVal;
                        if (hVal > outHMax) outHMax = hVal;
                    }
                    if (0.5 * (outHMax - outHMin) + outLiftErr > maxDeltaWall) return false;
                }
                if (!covC || outHMin > outHMax) return false;
                for (int pi = 0; pi < sc.PatchTris.Count; ++pi) {
                    int t = sc.PatchTris[pi];
                    Index3i te = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = mesh.GetEdgeT(te[j]);
                        int other = et.a == t ? et.b : et.a;
                        if (other != DMesh3.InvalidID && sc.PatchSet.Contains(other)) continue;
                        Index2i ev = mesh.GetEdgeV(te[j]);
                        Vector3d ea = mesh.GetVertex(ev.a), eb = mesh.GetVertex(ev.b);
                        Vector2d e0 = new Vector2d(cu.Dot(ea), cv.Dot(ea));
                        Vector2d e1 = new Vector2d(cu.Dot(eb), cv.Dot(eb));
                        if (SegmentIntersectsConvex2D(e0, e1, sc.QPolyRef, 0.0)) return false;
                    }
                }
                return true;
            }

            double hMin = 0, hMax = 0, liftErr = 0;
            bool okCover = false;
            if (sc.PatchTris.Count > 1 && weightedN.LengthSquared > 1e-12) {
                Vector3d nAvg = weightedN.Normalized;
                if (nAvg.Dot(n0) > 0.9 && ComputePatchHeights(nAvg, out hMin, out hMax, out liftErr)) {
                    nOut = nAvg;
                    okCover = true;
                }
            }
            if (!okCover) {
                if (!ComputePatchHeights(n0, out hMin, out hMax, out liftErr))
                    return 0;
                nOut = n0;
            }

            // Centered plane and strict Killer-1 separation: etaMax = deltaB - 0.02*tauSlab < deltaB
            double alpha = 0.5 * (hMin + hMax) + d;
            double deltaWall = 0.5 * (hMax - hMin) + liftErr;
            double deltaB = Math.Min(maxDeltaB, Math.Max(deltaWall + 0.04 * tauSlab, 0.08 * tauSlab));
            double etaMax = deltaB - 0.02 * tauSlab;
            if (!(deltaB > deltaWall + 1e-11 * (1.0 + diag)) || !(etaMax > 0)) return 0;

            bool allInPPlus = true, allInPMinus = true;
            double bMinN = double.PositiveInfinity, bMaxN = double.NegativeInfinity;
            for (int i = 0; i < 8; ++i) {
                double nv = nOut.Dot(sc.Corners[i]);
                if (nv < bMinN) bMinN = nv;
                if (nv > bMaxN) bMaxN = nv;
                double sv = nv - alpha;
                if (sv <= deltaB) allInPPlus = false;
                if (sv >= -deltaB) allInPMinus = false;
            }

            // Rule E4 wall-band shortcut (0 AABB queries -> Empty!)
            if (d > 0 && allInPMinus && bMinN >= alpha - 2.0 * ad + deltaB + slack) return 1;
            if (d < 0 && allInPPlus && bMaxN <= alpha + 2.0 * ad - deltaB - slack) return 1;

            // Step 4: Certified AABB Query #1 on directional extrusion B_ext (guarantees Corollary 1A for x+ = x + (deltaB+etaMax)*sideWant*nOut!)
            double rhoB = deltaB + etaMax + slack;
            Vector3d extDir = (sideWant * rhoB) * nOut;
            AxisAlignedBox3d Bext = new AxisAlignedBox3d(
                new Vector3d(B.Min.x + Math.Min(0.0, extDir.x), B.Min.y + Math.Min(0.0, extDir.y), B.Min.z + Math.Min(0.0, extDir.z)),
                new Vector3d(B.Max.x + Math.Max(0.0, extDir.x), B.Max.y + Math.Max(0.0, extDir.y), B.Max.z + Math.Max(0.0, extDir.z)));
            AxisAlignedBox3d clearBox = ClipBoxByHalfSpaceAABB(Bext, nOut, d > 0 ? (alpha + deltaB) : -(alpha - deltaB), d > 0, sc.ClipCorners, sc.ClipS);
            double epsBox = 1e-11 * (1.0 + diag);
            if (clearBox.Max.x >= clearBox.Min.x) {
                double adUpSq = (ad + slack) * (ad + slack);
                double cutoff = d > 0 ? (alpha + deltaB - ad - slack) : (alpha - deltaB + ad + slack);
                sc.Clear.Set(Bext, nOut, d > 0 ? alpha + deltaB : alpha - deltaB, d > 0);
                bool viol1 = tree.HasHalfSpaceViolation(ref clearBox, ref nOut, d > 0, adUpSq, cutoff, epsBox, ProveClearParts ? sc.Clear : null, out int witnessTri);
                if (viol1) {
                    if (witnessTri >= 0 && witnessTri != seedTid && RuleE3Prunes(mesh, seedTid, witnessTri, B.Center, sc.Corners, ad, slack))
                        return 1; // Empty!
                    return 0;
                }
                // Verify side of clearBox (inherit cellSide ONLY if B itself intersects clearBox!)
                bool bHitsClear = d > 0 ? (bMaxN >= alpha + deltaB) : (bMinN <= alpha - deltaB);
                if (cellSide == 0 || !bHitsClear) {
                    CellCorners(Bext, sc.BPadCorners);
                    Vector3d pClear = d > 0 ? MaxCornerAlong(sc.BPadCorners, nOut) : MinCornerAlong(sc.BPadCorners, nOut);
                    if (!sc.HasLastClear || pClear.Distance(sc.LastClearPt) >= ad - 2.0 * slack) {
                        bool ins = tree.IsInside(pClear);
                        if (ins != wantInside) return 0;
                        sc.LastClearPt = pClear;
                        sc.HasLastClear = true;
                    }
                }
            }
            if ((d > 0 && allInPPlus) || (d < 0 && allInPMinus)) return 1; // Rule E4 clear-side Empty!

            // Step 5: Certified AABB Query #2 (ONLY if P_deep (outward) or P_outer (inward) is non-empty!)
            bool needDeep = d > 0 ? (bMinN < alpha - 2.0 * ad + deltaB + slack) : (bMaxN > alpha + 2.0 * ad - deltaB - slack);
            if (needDeep) {
                double deepCut = d > 0 ? (alpha - 2.0 * ad + deltaB + slack) : (alpha + 2.0 * ad - deltaB - slack);
                AxisAlignedBox3d deepBox = d > 0
                    ? ClipBoxByHalfSpaceAABB(B, nOut, -deepCut, false, sc.ClipCorners, sc.ClipS)
                    : ClipBoxByHalfSpaceAABB(B, nOut, deepCut, true, sc.ClipCorners, sc.ClipS);
                if (deepBox.Max.x >= deepBox.Min.x) {
                    deepBox.Expand(slack);
                    if (tree.HasBoxIntersection(ref deepBox, ref nOut, d > 0, deepCut, epsBox))
                        return 0;
                    Vector3d pDeep = d > 0 ? MinCornerAlong(sc.Corners, nOut) : MaxCornerAlong(sc.Corners, nOut);
                    bool insDeep = tree.IsInside(pDeep);
                    if (d > 0 && !insDeep) return 0;
                    if (d < 0 && insDeep) return 0;
                }
            }
            // If all 8 corners are on the wall/deep side and Step 5 passed, entire box has constant sign -> Empty!
            if ((d > 0 && allInPMinus) || (d < 0 && allInPPlus)) return 1;

            // Step 6: Evaluate any slab-grazing corners & verify single-patch sign change on B's 8 corners
            int mask = 0;
            int span = 1 << k;
            int fx0 = cellI << k, fy0 = cellJ << k, fz0 = cellL << k;
            double cap = ad + 2.0 * h;
            for (int i = 0; i < 8; ++i) {
                double sv = nOut.Dot(sc.Corners[i]) - alpha;
                bool insideOffset;
                if (sv > deltaB) insideOffset = false;
                else if (sv < -deltaB) insideOffset = true;
                else {
                    double dsq;
                    int tt = tree.FindNearestTriangle(sc.Corners[i], out dsq, cap);
                    double uu = (tt == DMesh3.InvalidID) ? cap : Math.Min(Math.Sqrt(dsq), cap);
                    double fval = d - sideWant * uu;
                    insideOffset = fval > 0;
                    if (grazedOut == null) grazedOut = new List<(long, sbyte, double)>(4);
                    long nk = OctreeKey.Pack3(
                        fx0 + ((i & 1) != 0 ? span : 0),
                        fy0 + (((i >> 1) & 1) != 0 ? span : 0),
                        fz0 + (((i >> 2) & 1) != 0 ? span : 0));
                    grazedOut.Add((nk, insideOffset ? (sbyte)1 : (sbyte)-1, fval));
                }
                if (insideOffset) mask |= (1 << i);
            }
            if (mask == 0 || mask == 255 || !IsSinglePatchMask(mask)) return 0;

            accepted = new OctreeLeaf {
                Level = (byte)k, I = cellI, J = cellJ, L = cellL,
                Kind = LeafKind.Certified,
                PlaneN = nOut, PlaneAlpha = alpha, SlabDelta = deltaB, EtaMax = etaMax,
                SeedTriId = seedTid, HasSignChange = true
            };
            return 2;
        }

        // Fixed Rule E3: 8-corner convex combination using CertifiedTriangleBounds.PointTriangleUpper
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

        // =========================================================================
        // Stage 3: Fast Certified Band Proof (O(1) Corollary 1A + band_deviation)
        // =========================================================================
        internal struct TriCertMeta
        {
            public OctreeLeaf L0, L1, L2, L3; // 1 (fan in cell), 2 (dual face in fan), or 4 (same-level quad)
            public byte LeafCount;            // 1, 2, or 4 (0 => always send to band_deviation)
            public byte Axis0, Axis1;         // dividing plane axes for 2-leaf / 4-leaf clipping
            public double Plane0, Plane1;     // dividing plane coordinates
        }

        sealed class BandCertScratch
        {
            public readonly List<Vector3d> BufA = new List<Vector3d>(6);
            public readonly List<Vector3d> BufB = new List<Vector3d>(6);
            public readonly List<Vector3d> PolyNeg = new List<Vector3d>(6);
            public readonly List<Vector3d> PolyPos = new List<Vector3d>(6);
        }

        double CertifyAdaptiveBand(
            DMesh3 mesh, SlabAABBTree tree, DMesh3 result, List<TriCertMeta> triMeta,
            double d, double tol, double near, out int uncertified, out DMesh3 bad, double[] perTriangle = null, List<int> badTriangles = null, double[] known = null)
        {
            bad = null;
            int nTris = result.MaxTriangleID;
            double[] slabDevs = new double[nTris];
            bool[] needsFineCert = new bool[nTris];
            double diag = result.CachedBounds.DiagonalLength;
            double epsDot = 1e-11 * (1.0 + diag);

            Action<int, BandCertScratch> checkTri = (tid, sc) => {
                if (!result.IsTriangle(tid)) return;
                if (known != null && known[tid] >= 0) { slabDevs[tid] = known[tid]; return; }
                if (tid >= triMeta.Count || triMeta[tid].LeafCount == 0) {
                    needsFineCert[tid] = true;
                    return;
                }
                TriCertMeta meta = triMeta[tid];
                Index3i tv = result.GetTriangle(tid);
                Vector3d v0 = result.GetVertex(tv.a), v1 = result.GetVertex(tv.b), v2 = result.GetVertex(tv.c);
                if (TryCertifyTriangleBySlabs(ref meta, ref v0, ref v1, ref v2, near, epsDot, sc, out double devT)) {
                    slabDevs[tid] = devT;
                } else {
                    needsFineCert[tid] = true;
                }
            };
            if (UseParallel && nTris >= 256) gParallel.ForRange(nTris, () => new BandCertScratch(), checkTri);
            else {
                var sc = new BandCertScratch();
                for (int tid = 0; tid < nTris; ++tid) checkTri(tid, sc);
            }

            double maxSlabDev = 0;
            long slabCnt = 0, fineCnt = 0;
            DMesh3 unexempt = null;
            var vertRemap = new Dictionary<int, int>();
            var unexemptAs = new List<int>();

            for (int tid = 0; tid < nTris; ++tid) {
                if (!result.IsTriangle(tid)) continue;
                if (!needsFineCert[tid]) {
                    slabCnt++;
                    if (slabDevs[tid] > maxSlabDev) maxSlabDev = slabDevs[tid];
                    if (perTriangle != null) perTriangle[tid] = slabDevs[tid];
                    continue;
                }
                fineCnt++;
                // Downgrade any SlabLeaf whose emitted triangle failed Corollary 1A so Stage 4 checks it completely!
                if (tid < triMeta.Count) {
                    TriCertMeta meta = triMeta[tid];
                    if (meta.L0 != null && meta.L0.Level > 0) meta.L0.SlabValidForCert = false;
                    if (meta.L1 != null && meta.L1.Level > 0) meta.L1.SlabValidForCert = false;
                    if (meta.L2 != null && meta.L2.Level > 0) meta.L2.SlabValidForCert = false;
                    if (meta.L3 != null && meta.L3.Level > 0) meta.L3.SlabValidForCert = false;
                }
                if (unexempt == null) unexempt = new DMesh3(MeshComponents.None);
                Index3i tv = result.GetTriangle(tid);
                int a = MapVert(result, unexempt, vertRemap, tv.a);
                int b = MapVert(result, unexempt, vertRemap, tv.b);
                int c = MapVert(result, unexempt, vertRemap, tv.c);
                unexempt.AppendTriangle(a, b, c); unexemptAs.Add(tid);
            }

            SlabCertifiedTriangles = slabCnt;
            FineBandTriangles = fineCnt;

            if (unexempt == null || unexempt.TriangleCount == 0) {
                uncertified = 0;
                return maxSlabDev;
            }
            var badTids = new List<int>();
            double[] fineDevs = perTriangle != null ? new double[unexempt.MaxTriangleID] : null;
            double fineDev = MeshOffset.band_deviation(
                mesh, tree, unexempt, d, tol, Math.Min(12, MaxBandSplitDepth + MoreDepthForBigCells), UseParallel,
                out uncertified, badTids, 0, CancelF, fineDevs, limitFor: result.TriangleCount);
            for (int i = 0; fineDevs != null && i < unexemptAs.Count; ++i) perTriangle[unexemptAs[i]] = fineDevs[i];
            if (badTriangles != null) foreach (int tid in badTids) badTriangles.Add(unexemptAs[tid]);
            if (uncertified > 0) {
                bad = new DMesh3(MeshComponents.None);
                if (badTids.Count == uncertified)      // (else: not known which, and bad stays empty)
                    foreach (int tid in badTids) {
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        unexempt.GetTriVertices(tid, ref a, ref b, ref c);
                        bad.AppendTriangle(bad.AppendVertex(a), bad.AppendVertex(b), bad.AppendVertex(c));
                    }
            }
            return Math.Max(maxSlabDev, fineDev);
        }

        static int MapVert(DMesh3 src, DMesh3 dst, Dictionary<int, int> remap, int vid)
        {
            if (remap.TryGetValue(vid, out int nv)) return nv;
            nv = dst.AppendVertex(src.GetVertex(vid));
            remap[vid] = nv;
            return nv;
        }

        bool TryCertifyTriangleBySlabs(ref TriCertMeta meta, ref Vector3d v0, ref Vector3d v1, ref Vector3d v2, double near, double epsDot, BandCertScratch sc, out double dev)
        {
            dev = double.PositiveInfinity;
            if (meta.LeafCount == 1) {
                OctreeLeaf L = meta.L0;
                if (L == null || L.Level == 0 || !L.SlabValidForCert) return false;
                double e0 = Math.Abs(L.PlaneN.Dot(v0) - L.PlaneAlpha) + epsDot;
                double e1 = Math.Abs(L.PlaneN.Dot(v1) - L.PlaneAlpha) + epsDot;
                double e2 = Math.Abs(L.PlaneN.Dot(v2) - L.PlaneAlpha) + epsDot;
                double mx = Math.Max(e0, Math.Max(e1, e2));
                if (!(mx <= L.EtaMax)) return false;
                double dUp = ExactInterval.Up(L.SlabDelta + mx);
                if (!(dUp <= near)) return false;
                dev = dUp;
                return true;
            }

            // Clip triangle against 1 plane (2 leaves) or 2 planes (4 leaves)
            // L0/L1 (or L0..L3) correspond to quadrant signs:
            //   LeafCount == 2: L0 has x[Axis0] <= Plane0, L1 has x[Axis0] >= Plane0
            //   LeafCount == 4: q = 0 (-,-), q = 1 (+,-), q = 2 (+,+), q = 3 (-,+) wrt (Axis0, Axis1)
            if (meta.LeafCount == 2) {
                if (meta.L0 == null || meta.L0.Level == 0 || !meta.L0.SlabValidForCert) return false;
                if (meta.L1 == null || meta.L1.Level == 0 || !meta.L1.SlabValidForCert) return false;
                double maxDev = 0;
                sc.BufA.Clear(); sc.BufA.Add(v0); sc.BufA.Add(v1); sc.BufA.Add(v2);
                SplitPolyByAxisPlane(sc.BufA, meta.Axis0, meta.Plane0, sc.PolyNeg, sc.PolyPos);
                if (!CheckClippedPiece(sc.PolyNeg, meta.L0, near, epsDot, ref maxDev)) return false;
                if (!CheckClippedPiece(sc.PolyPos, meta.L1, near, epsDot, ref maxDev)) return false;
                dev = maxDev;
                return true;
            }

            if (meta.LeafCount == 4) {
                if (meta.L0 == null || meta.L0.Level == 0 || !meta.L0.SlabValidForCert) return false;
                if (meta.L1 == null || meta.L1.Level == 0 || !meta.L1.SlabValidForCert) return false;
                if (meta.L2 == null || meta.L2.Level == 0 || !meta.L2.SlabValidForCert) return false;
                if (meta.L3 == null || meta.L3.Level == 0 || !meta.L3.SlabValidForCert) return false;
                sc.BufA.Clear(); sc.BufA.Add(v0); sc.BufA.Add(v1); sc.BufA.Add(v2);
                SplitPolyByAxisPlane(sc.BufA, meta.Axis0, meta.Plane0, sc.PolyNeg, sc.PolyPos);
                double maxDev = 0;
                // Axis0 <= Plane0: q=0 (Axis1 <= Plane1) -> L0, q=3 (Axis1 >= Plane1) -> L3
                if (sc.PolyNeg.Count >= 3) {
                    SplitPolyByAxisPlane(sc.PolyNeg, meta.Axis1, meta.Plane1, sc.BufA, sc.BufB);
                    if (!CheckClippedPiece(sc.BufA, meta.L0, near, epsDot, ref maxDev)) return false;
                    if (!CheckClippedPiece(sc.BufB, meta.L3, near, epsDot, ref maxDev)) return false;
                }
                // Axis0 >= Plane0: q=1 (Axis1 <= Plane1) -> L1, q=2 (Axis1 >= Plane1) -> L2
                if (sc.PolyPos.Count >= 3) {
                    SplitPolyByAxisPlane(sc.PolyPos, meta.Axis1, meta.Plane1, sc.BufA, sc.BufB);
                    if (!CheckClippedPiece(sc.BufA, meta.L1, near, epsDot, ref maxDev)) return false;
                    if (!CheckClippedPiece(sc.BufB, meta.L2, near, epsDot, ref maxDev)) return false;
                }
                dev = maxDev;
                return true;
            }
            return false;
        }

        static bool CheckClippedPiece(List<Vector3d> poly, OctreeLeaf L, double near, double epsDot, ref double maxDev)
        {
            if (poly.Count == 0) return true;
            double mx = 0;
            for (int i = 0; i < poly.Count; ++i) {
                double e = Math.Abs(L.PlaneN.Dot(poly[i]) - L.PlaneAlpha) + epsDot;
                if (e > mx) mx = e;
            }
            if (!(mx <= L.EtaMax)) return false;
            double dUp = ExactInterval.Up(L.SlabDelta + mx);
            if (!(dUp <= near)) return false;
            if (dUp > maxDev) maxDev = dUp;
            return true;
        }

        static void SplitPolyByAxisPlane(List<Vector3d> poly, int axis, double plane, List<Vector3d> negOut, List<Vector3d> posOut)
        {
            negOut.Clear(); posOut.Clear();
            int n = poly.Count;
            if (n == 0) return;
            Vector3d a = poly[n - 1];
            double da = a[axis] - plane;
            for (int i = 0; i < n; ++i) {
                Vector3d b = poly[i];
                double db = b[axis] - plane;
                if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                    double t = da / (da - db);
                    Vector3d mid = Vector3d.Lerp(a, b, t);
                    mid[axis] = plane;
                    negOut.Add(mid);
                    posOut.Add(mid);
                }
                if (db <= 0) negOut.Add(b);
                if (db >= 0) posOut.Add(b);
                a = b; da = db;
            }
        }

        // =========================================================================
        // Geometry & Bitmask Helpers
        // =========================================================================
        internal static void CellCorners(AxisAlignedBox3d b, Vector3d[] out8)
        {
            out8[0] = new Vector3d(b.Min.x, b.Min.y, b.Min.z);
            out8[1] = new Vector3d(b.Max.x, b.Min.y, b.Min.z);
            out8[2] = new Vector3d(b.Min.x, b.Max.y, b.Min.z);
            out8[3] = new Vector3d(b.Max.x, b.Max.y, b.Min.z);
            out8[4] = new Vector3d(b.Min.x, b.Min.y, b.Max.z);
            out8[5] = new Vector3d(b.Max.x, b.Min.y, b.Max.z);
            out8[6] = new Vector3d(b.Min.x, b.Max.y, b.Max.z);
            out8[7] = new Vector3d(b.Max.x, b.Max.y, b.Max.z);
        }

        static readonly int[][] MaskFaces = {
            new[]{0,1,3,2}, new[]{4,5,7,6}, new[]{0,1,5,4},
            new[]{2,3,7,6}, new[]{0,2,6,4}, new[]{1,3,7,5}
        };

        internal static bool IsSinglePatchMask(int mask)
        {
            for (int f = 0; f < 6; ++f) {
                int[] fc = MaskFaces[f];
                int a = (mask >> fc[0]) & 1, b = (mask >> fc[1]) & 1;
                int c = (mask >> fc[2]) & 1, dd = (mask >> fc[3]) & 1;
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

        static readonly int[] BoxEdge0 = { 0, 2, 4, 6, 0, 1, 4, 5, 0, 1, 2, 3 };
        static readonly int[] BoxEdge1 = { 1, 3, 5, 7, 2, 3, 6, 7, 4, 5, 6, 7 };

        static AxisAlignedBox3d ClipBoxByHalfSpaceAABB(AxisAlignedBox3d box, Vector3d n, double rhs, bool keepGreater, Vector3d[] c, double[] s)
        {
            Vector3d nn = keepGreater ? n : -n;
            CellCorners(box, c);
            AxisAlignedBox3d outBox = AxisAlignedBox3d.Empty;
            for (int i = 0; i < 8; ++i) {
                s[i] = nn.Dot(c[i]) - rhs;
                if (s[i] >= 0) outBox.Contain(c[i]);
            }
            for (int e = 0; e < 12; ++e) {
                int a = BoxEdge0[e], b = BoxEdge1[e];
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

        static void ConvexHull2D(Vector3d[] pts, Vector3d u, Vector3d v, Vector2d[] p, List<Vector2d> h)
        {
            for (int i = 0; i < 8; ++i) p[i] = new Vector2d(u.Dot(pts[i]), v.Dot(pts[i]));
            Array.Sort(p, (a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y));
            h.Clear();
            for (int i = 0; i < 8; ++i) {
                while (h.Count >= 2 && Cross2(h[h.Count - 2], h[h.Count - 1], p[i]) <= 1e-14) h.RemoveAt(h.Count - 1);
                h.Add(p[i]);
            }
            int lower = h.Count + 1;
            for (int i = 6; i >= 0; --i) {
                while (h.Count >= lower && Cross2(h[h.Count - 2], h[h.Count - 1], p[i]) <= 1e-14) h.RemoveAt(h.Count - 1);
                h.Add(p[i]);
            }
            if (h.Count > 1) h.RemoveAt(h.Count - 1);
        }

        static double Cross2(Vector2d o, Vector2d a, Vector2d b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);

        static void ClipTriToConvex2D(Vector2d a, Vector2d b, Vector2d c, List<Vector2d> qPoly, List<Vector2d> output, List<Vector2d> inp)
        {
            output.Clear();
            output.Add(a); output.Add(b); output.Add(c);
            int m = qPoly.Count;
            for (int i = 0; i < m && output.Count > 0; ++i) {
                Vector2d e0 = qPoly[i], e1 = qPoly[(i + 1) % m];
                inp.Clear();
                for (int k = 0; k < output.Count; ++k) inp.Add(output[k]);
                output.Clear();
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
