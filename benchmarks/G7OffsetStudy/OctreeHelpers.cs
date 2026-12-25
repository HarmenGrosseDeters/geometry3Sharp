using System;
using System.Collections.Generic;
using g3;

namespace G7OffsetStudy
{
    public enum LeafKind : byte
    {
        Empty = 0,
        Certified = 1,   // Dominated (Design B) or SlabLeaf (Design C)
        Collar = 2,      // Certified leaf 26-adjacent to a Fine/Competing leaf (not exempted from cover_offset or Band!)
        Fine = 3         // Competing (B) or FineLeaf (C), always level 0
    }

    public sealed class OctreeLeaf
    {
        public byte Level;
        public int I, J, L;      // coordinates at this level (fine cell coords = (I<<Level, J<<Level, L<<Level))
        public LeafKind Kind;

        // Shared analytic / slab metadata (used by B and C for balancing inheritance, Hermite, and soundness audits)
        public Vector3d PlaneN;
        public double PlaneAlpha;
        public double SlabDelta;     // half-slab width (Design C) or flatness delta_P (Design B)
        public int FeatureKind;      // B: 1=Plane1a, 2=Plane1b, 3=EdgeCyl, 4=VertSph, 5=SingleTri, 6=Slab2; C: 1=Slab
        public int FeatureId;        // patch id, edge id, vertex id, or seed tri id
        public int PartnerPatchId;   // B: partner patch for Slab2
        public double PartnerAlpha;  // B: second plane alpha
        public bool HasSignChange;   // false => grazing/empty in B/C, never AutoCovered
    }

    public static class OctreeKey
    {
        const int Bits = 20;
        const long Mask = (1L << Bits) - 1;
        public static long Pack(int level, int i, int j, int l)
            => ((long)level << 60) | ((long)l << 40) | ((long)j << 20) | (long)i;
        public static long Pack3(int i, int j, int l)
            => ((long)l << 40) | ((long)j << 20) | (long)i;
        public static int UnpackLevel(long k) => (int)((ulong)k >> 60);
        public static int UnpackI(long k) => (int)(k & Mask);
        public static int UnpackJ(long k) => (int)((k >> 20) & Mask);
        public static int UnpackL(long k) => (int)((k >> 40) & Mask);
    }

    /// <summary>
    /// Fast exact spatial lookup over an octree partition (levels 0..K) for 2:1 balancing,
    /// collar marking, minimal edge enumeration, Band lookup, cover_offset SkipBox, and soundness audits.
    /// </summary>
    public sealed class BalancedOctree
    {
        public readonly Vector3d Origin;
        public readonly double H;
        public readonly int Nx, Ny, Nz; // node dims (cells = Nx-1, Ny-1, Nz-1)
        public readonly int MaxLevel;
        public readonly Dictionary<long, OctreeLeaf> Leaves = new Dictionary<long, OctreeLeaf>();

        // Index of all non-empty leaves by level for fast range queries
        public readonly Dictionary<long, OctreeLeaf>[] ByLevel;

        public BalancedOctree(Vector3d origin, double h, int nx, int ny, int nz, int maxLevel)
        {
            Origin = origin; H = h; Nx = nx; Ny = ny; Nz = nz; MaxLevel = maxLevel;
            ByLevel = new Dictionary<long, OctreeLeaf>[maxLevel + 1];
            for (int k = 0; k <= maxLevel; ++k) ByLevel[k] = new Dictionary<long, OctreeLeaf>();
        }

        public void AddLeaf(OctreeLeaf leaf)
        {
            long key = OctreeKey.Pack(leaf.Level, leaf.I, leaf.J, leaf.L);
            Leaves[key] = leaf;
            ByLevel[leaf.Level][OctreeKey.Pack3(leaf.I, leaf.J, leaf.L)] = leaf;
        }

        public void RemoveLeaf(OctreeLeaf leaf)
        {
            long key = OctreeKey.Pack(leaf.Level, leaf.I, leaf.J, leaf.L);
            Leaves.Remove(key);
            ByLevel[leaf.Level].Remove(OctreeKey.Pack3(leaf.I, leaf.J, leaf.L));
        }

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

        /// <summary>
        /// Locate the leaf containing fine cell (fx, fy, fz), or null if outside grid / pruned as Empty.
        /// </summary>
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

        public OctreeLeaf FindLeafAtPoint(Vector3d p)
        {
            int fx = (int)Math.Floor((p.x - Origin.x) / H);
            int fy = (int)Math.Floor((p.y - Origin.y) / H);
            int fz = (int)Math.Floor((p.z - Origin.z) / H);
            return FindLeafAtFineCell(fx, fy, fz);
        }

        /// <summary>
        /// Enforce face-and-edge 2:1 balance bottom-up (levels 0 .. MaxLevel-2).
        /// splitLeaf callback splits a Certified leaf at level m into up to 8 children at m-1 (inheriting certificate, 0 AABB queries).
        /// </summary>
        public void Balance2To1(Action<OctreeLeaf, List<OctreeLeaf>> splitLeaf)
        {
            var toSplit = new List<OctreeLeaf>();
            var children = new List<OctreeLeaf>(8);
            for (int k = 0; k <= MaxLevel - 2; ++k) {
                if (ByLevel[k].Count == 0) continue;
                // Check all 26 neighbors of each active level-k leaf's parent at level k+1
                var checkedHigher = new HashSet<long>();
                toSplit.Clear();
                foreach (var kv in ByLevel[k]) {
                    OctreeLeaf leaf = kv.Value;
                    if (leaf.Kind == LeafKind.Empty) continue;
                    int pi = leaf.I >> 1, pj = leaf.J >> 1, pl = leaf.L >> 1;
                    // For each higher level m >= k + 2, inspect the 26-neighborhood at level k+1 shifted up
                    for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        int ni = pi + dx, nj = pj + dy, nl = pl + dz;
                        if (ni < 0 || nj < 0 || nl < 0) continue;
                        int fx = ni << (k + 1), fy = nj << (k + 1), fz = nl << (k + 1);
                        if (fx >= Nx - 1 || fy >= Ny - 1 || fz >= Nz - 1) continue;
                        // Find if there's an existing leaf at level m >= k + 2 containing (fx, fy, fz)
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
                // Split top-down until every flagged higher leaf is at most level k + 1
                if (toSplit.Count > 0) {
                    toSplit.Sort((a, b) => b.Level.CompareTo(a.Level));
                    var q = new Queue<OctreeLeaf>(toSplit);
                    while (q.Count > 0) {
                        OctreeLeaf cur = q.Dequeue();
                        if (!ByLevel[cur.Level].ContainsKey(OctreeKey.Pack3(cur.I, cur.J, cur.L))) continue;
                        if (cur.Level <= k + 1) continue;
                        RemoveLeaf(cur);
                        children.Clear();
                        splitLeaf(cur, children);
                        foreach (var ch in children) {
                            if (ch.Kind == LeafKind.Empty) continue;
                            AddLeaf(ch);
                            if (ch.Level > k + 1) q.Enqueue(ch);
                        }
                    }
                }
            }
        }

        readonly HashSet<long> busy16 = new HashSet<long>();
        readonly HashSet<long> busy4 = new HashSet<long>();

        /// <summary>
        /// Mark every Certified leaf 26-adjacent to any Fine leaf (level 0) as Collar.
        /// Also any Certified leaf with !HasSignChange stays Collar (never AutoCovered).
        /// Builds O(1) coarse occupancy sets (4h and 16h blocks) for fast IsBoxProvenCoveredOrEmpty.
        /// </summary>
        public void MarkCollars()
        {
            // First: any Certified leaf without a sign change cannot be AutoCovered (Attack B Killer 6 / Attack C Killer 1 fix)
            foreach (var leaf in Leaves.Values)
                if (leaf.Kind == LeafKind.Certified && !leaf.HasSignChange)
                    leaf.Kind = LeafKind.Collar;

            // Any Certified leaf 26-adjacent to a Fine (level 0) leaf becomes Collar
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

            // Build coarse occupancy sets over all Fine and Collar leaves for O(1) box-skip queries!
            busy4.Clear(); busy16.Clear();
            foreach (var leaf in Leaves.Values) {
                if (leaf.Kind != LeafKind.Fine && leaf.Kind != LeafKind.Collar) continue;
                int span = 1 << leaf.Level;
                int fx0 = leaf.I << leaf.Level, fy0 = leaf.J << leaf.Level, fz0 = leaf.L << leaf.Level;
                int fx1 = fx0 + span - 1, fy1 = fy0 + span - 1, fz1 = fz0 + span - 1;
                for (int bz = fz0 >> 2; bz <= fz1 >> 2; ++bz)
                for (int by = fy0 >> 2; by <= fy1 >> 2; ++by)
                for (int bx = fx0 >> 2; bx <= fx1 >> 2; ++bx) {
                    busy4.Add(OctreeKey.Pack3(bx, by, bz));
                    busy16.Add(OctreeKey.Pack3(bx >> 2, by >> 2, bz >> 2));
                }
            }
        }

        /// <summary>
        /// Returns true iff EVERY point in the cube [y - r, y + r] lies inside Empty space or interior Certified leaves
        /// (ZERO overlap with any Fine or Collar leaf!). O(1) via 16h -> 4h -> fine hierarchy.
        /// </summary>
        public bool IsBoxProvenCoveredOrEmpty(Vector3d y, double r)
        {
            int x0 = Math.Max(0, (int)Math.Floor((y.x - r - Origin.x) / H));
            int y0 = Math.Max(0, (int)Math.Floor((y.y - r - Origin.y) / H));
            int z0 = Math.Max(0, (int)Math.Floor((y.z - r - Origin.z) / H));
            int x1 = Math.Min(Nx - 2, (int)Math.Floor((y.x + r - Origin.x) / H));
            int y1 = Math.Min(Ny - 2, (int)Math.Floor((y.y + r - Origin.y) / H));
            int z1 = Math.Min(Nz - 2, (int)Math.Floor((y.z + r - Origin.z) / H));
            if (x0 > x1 || y0 > y1 || z0 > z1) return true;

            // Level-16h fast rejection (O(1) for patches up to 16h!)
            bool any16 = false;
            for (int lz = z0 >> 4; lz <= z1 >> 4 && !any16; ++lz)
            for (int ly = y0 >> 4; ly <= y1 >> 4 && !any16; ++ly)
            for (int lx = x0 >> 4; lx <= x1 >> 4 && !any16; ++lx)
                if (busy16.Contains(OctreeKey.Pack3(lx, ly, lz))) any16 = true;
            if (!any16) return true;

            // If patch is large (> 2h), check 4h blocks only (conservative: if any 4h block is busy, return false -> split!)
            if ((x1 - x0) >= 4 || (y1 - y0) >= 4 || (z1 - z0) >= 4) {
                for (int lz = z0 >> 2; lz <= z1 >> 2; ++lz)
                for (int ly = y0 >> 2; ly <= y1 >> 2; ++ly)
                for (int lx = x0 >> 2; lx <= x1 >> 2; ++lx)
                    if (busy4.Contains(OctreeKey.Pack3(lx, ly, lz))) return false;
                return true;
            }

            // Small patch (<= 4 cells wide): exact check on all levels 0..MaxLevel
            for (int k = 0; k <= MaxLevel; ++k) {
                if (ByLevel[k].Count == 0) continue;
                int ix0 = x0 >> k, ix1 = x1 >> k;
                int iy0 = y0 >> k, iy1 = y1 >> k;
                int iz0 = z0 >> k, iz1 = z1 >> k;
                for (int l = iz0; l <= iz1; ++l)
                for (int j = iy0; j <= iy1; ++j)
                for (int i = ix0; i <= ix1; ++i) {
                    if (ByLevel[k].TryGetValue(OctreeKey.Pack3(i, j, l), out OctreeLeaf leaf)) {
                        if (leaf.Kind == LeafKind.Fine || leaf.Kind == LeafKind.Collar)
                            return false;
                    }
                }
            }
            return true;
        }

        public static double BoxBoxLowerSq(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            double gx = Math.Max(0.0, Math.Max(a.Min.x - b.Max.x, b.Min.x - a.Max.x));
            double gy = Math.Max(0.0, Math.Max(a.Min.y - b.Max.y, b.Min.y - a.Max.y));
            double gz = Math.Max(0.0, Math.Max(a.Min.z - b.Max.z, b.Min.z - a.Max.z));
            double mag = Math.Max(
                Math.Max(Math.Abs(a.Min.x), Math.Abs(a.Max.x)),
                Math.Max(Math.Max(Math.Abs(a.Min.y), Math.Abs(a.Max.y)), Math.Max(Math.Abs(a.Min.z), Math.Abs(a.Max.z))));
            mag = Math.Max(mag, Math.Max(
                Math.Max(Math.Abs(b.Min.x), Math.Abs(b.Max.x)),
                Math.Max(Math.Max(Math.Abs(b.Min.y), Math.Abs(b.Max.y)), Math.Max(Math.Abs(b.Min.z), Math.Abs(b.Max.z)))));
            double eps = 4e-15 * (1.0 + mag);
            gx = Math.Max(0.0, gx - eps);
            gy = Math.Max(0.0, gy - eps);
            gz = Math.Max(0.0, gz - eps);
            return (gx * gx + gy * gy + gz * gz) * (1.0 - 1e-14);
        }

        public static void CellCorners(AxisAlignedBox3d b, Vector3d[] out8)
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

        /// <summary>
        /// Soundness audit: verify against the baseline MeshOffset result mesh (in the same scaled frame!)
        /// that ZERO vertices of Result_DC fall inside an Empty leaf (with margin > 0.5*h to ignore DC jitter),
        /// and count how many vertices fall inside Certified/Collar/Fine leaves.
        /// </summary>
        public (int emptyViolations, int slabViolations, int checkedVerts) AuditAgainstBaseline(
            DMesh3 baselineScaled, DMeshAABBTree3 inputTree, double d, double tol)
        {
            if (baselineScaled == null || baselineScaled.VertexCount == 0) return (0, 0, 0);
            int emptyViol = 0, slabViol = 0, checkedV = 0;
            double ad = Math.Abs(d);
            bool wantInside = d < 0;
            int step = Math.Max(1, baselineScaled.VertexCount / 20000);
            int idx = 0;
            foreach (int vid in baselineScaled.VertexIndices()) {
                if ((idx++ % step) != 0) continue;
                Vector3d p = baselineScaled.GetVertex(vid);
                // First verify p is actually near L (DC vertex could be slightly shifted)
                checkedV++;
                OctreeLeaf leaf = FindLeafAtPoint(p);
                if (leaf == null || leaf.Kind == LeafKind.Empty) {
                    // Verify with exact distance if p truly lies on L (within 0.05*h) AND is strictly inside an empty cell
                    double dsq;
                    int tid = inputTree.FindNearestTriangle(p, out dsq);
                    double u = tid != DMesh3.InvalidID ? Math.Sqrt(dsq) : double.PositiveInfinity;
                    bool ins = inputTree.IsInside(p);
                    if (ins == wantInside && Math.Abs(u - ad) < 0.05 * H) {
                        // Make sure p is not just grazing the boundary of a non-empty cell
                        bool nearActive = false;
                        double eps = 0.02 * H;
                        for (int dz = -1; dz <= 1 && !nearActive; dz += 2)
                        for (int dy = -1; dy <= 1 && !nearActive; dy += 2)
                        for (int dx = -1; dx <= 1 && !nearActive; dx += 2) {
                            var nb = FindLeafAtPoint(p + new Vector3d(dx * eps, dy * eps, dz * eps));
                            if (nb != null && nb.Kind != LeafKind.Empty) nearActive = true;
                        }
                        if (!nearActive) emptyViol++;
                    }
                } else if ((leaf.Kind == LeafKind.Certified || leaf.Kind == LeafKind.Collar) && leaf.FeatureKind == 1) {
                    // Check planar slab containment on true offset projection
                    double err = Math.Abs(leaf.PlaneN.Dot(p) - leaf.PlaneAlpha);
                    if (err > tol + 0.5 * H) {
                        double dsq;
                        int tid = inputTree.FindNearestTriangle(p, out dsq);
                        double u = Math.Sqrt(dsq);
                        if (Math.Abs(u - ad) < 0.02 * H && inputTree.IsInside(p) == wantInside)
                            slabViol++;
                    }
                }
            }
            return (emptyViol, slabViol, checkedV);
        }
    }
}
