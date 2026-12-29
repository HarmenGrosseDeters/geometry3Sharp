// Clean-room implementation of Winding Number Normal Consistency (WNNC) strictly from:
// S. Lin, Z. Shi, Y. Liu, "Fast and Globally Consistent Normal Orientation based on the
// Winding Number Normal Consistency", ACM TOG / SIGGRAPH Asia 2024, arXiv:2405.16634v2.
// No author source code was read or used.
using System;
using System.Diagnostics;
using System.Threading.Tasks;
using g3;

namespace WnncProto
{
    public sealed class WnncOptions
    {
        public int Iterations = 40;
        public double BaseW1 = 0.002;
        public double BaseW2 = 0.016;
        public double NoiseScaleW1 = 2.5; // w1 = max(BaseW1, NoiseScaleW1 * noiseSigmaNorm)
        public double NoiseRatioW2 = 4.0; // w2 = max(BaseW2, NoiseRatioW2 * w1)
        public double OpeningC = 2.0;
        public int MaxDepth = 15;
        public int LeafCapacity = 16;
        public bool Parallel = true;
        public bool ExactBruteForce = false; // for self-test verification only
    }

    public sealed class WnncResult
    {
        public Vector3d[] UnitNormals;
        public double[] MuX, MuY, MuZ; // solved oriented surface elements in normalized frame
        public double NormScale;       // world -> normalized scale
        public double UsedW1, UsedW2;
        public double ResidualRms;
        public double ResidualMean;
        public double WnncAgreeFrac;
        public long OctreeMs;
        public long SolveMs;
        public int PointCount;
    }

    public static class WnncOrient
    {
        const double InvFourPi = 1.0 / (4.0 * Math.PI);
        const double FitHalfExtent = 10.0 / 11.0; // [-1, 1]^3 with 1/11 margin (paper Sec 5.1.1)

        struct OctNode
        {
            public double Cx, Cy, Cz;      // box center
            public double Width;           // cube side length
            public int Start, Count;       // range in point permutation array (valid for leaves)
            public int ChildBase;          // index of first child (8 contiguous), or -1 if leaf
            public int ChildMask;          // bit k set if child k exists
            public int Level;
            // Per-evaluation representative (rebuilt bottom-up)
            public double RepX, RepY, RepZ;
            public double VecX, VecY, VecZ;
            public double Scalar;
            public double Weight;
        }

        sealed class Octree
        {
            public readonly double[] Px, Py, Pz; // reordered point coords in normalized frame
            public readonly int[] OrigIdx;       // reordered -> original index
            public readonly int[] InvIdx;        // original -> reordered index
            public readonly OctNode[] Nodes;
            public readonly int[] LevelStart;    // for parallel/sequential bottom-up sweep
            public readonly int MaxLevel;
            public readonly int N;

            public Octree(double[] x, double[] y, double[] z, int maxDepth, int leafCap)
            {
                N = x.Length;
                int[] perm = new int[N];
                for (int i = 0; i < N; i++) perm[i] = i;

                double minX = double.PositiveInfinity, minY = minX, minZ = minX;
                double maxX = double.NegativeInfinity, maxY = maxX, maxZ = maxX;
                for (int i = 0; i < N; i++) {
                    if (x[i] < minX) minX = x[i]; if (x[i] > maxX) maxX = x[i];
                    if (y[i] < minY) minY = y[i]; if (y[i] > maxY) maxY = y[i];
                    if (z[i] < minZ) minZ = z[i]; if (z[i] > maxZ) maxZ = z[i];
                }
                double cx = 0.5 * (minX + maxX), cy = 0.5 * (minY + maxY), cz = 0.5 * (minZ + maxZ);
                double width = Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ));
                if (width <= 0) width = 1.0;

                // Build recursively via breadth-first level grouping so Nodes is compact & level-ordered
                var list = new System.Collections.Generic.List<OctNode>(Math.Max(16, N / 4));
                var scratch = new int[N];
                var counts = new int[8];
                var offsets = new int[8];
                var curLevel = new System.Collections.Generic.List<int>(1);
                var nextLevel = new System.Collections.Generic.List<int>(8);
                var levelStarts = new System.Collections.Generic.List<int>(16);

                list.Add(new OctNode { Cx = cx, Cy = cy, Cz = cz, Width = width, Start = 0, Count = N, ChildBase = -1, Level = 0 });
                curLevel.Add(0);
                int maxLv = 0;

                while (curLevel.Count > 0) {
                    levelStarts.Add(list.Count - curLevel.Count);
                    nextLevel.Clear();
                    for (int li = 0; li < curLevel.Count; li++) {
                        int nid = curLevel[li];
                        OctNode node = list[nid];
                        if (node.Count <= leafCap || node.Level >= maxDepth)
                            continue;
                        // Count points in each of 8 octants
                        Array.Clear(counts, 0, 8);
                        int start = node.Start, end = start + node.Count;
                        double ncx = node.Cx, ncy = node.Cy, ncz = node.Cz;
                        for (int i = start; i < end; i++) {
                            int idx = perm[i];
                            int oct = (x[idx] >= ncx ? 1 : 0) | (y[idx] >= ncy ? 2 : 0) | (z[idx] >= ncz ? 4 : 0);
                            counts[oct]++;
                        }
                        int nonEmpty = 0;
                        for (int o = 0; o < 8; o++) if (counts[o] > 0) nonEmpty++;
                        if (nonEmpty <= 1) continue; // avoid degenerate infinite splits (coincident points)

                        int run = start;
                        int childBase = list.Count;
                        int mask = 0;
                        double hw = 0.5 * node.Width;
                        double qw = 0.25 * node.Width;
                        int nextLv = node.Level + 1;
                        if (nextLv > maxLv) maxLv = nextLv;

                        for (int o = 0; o < 8; o++) {
                            offsets[o] = run;
                            if (counts[o] > 0) {
                                mask |= 1 << o;
                                double ocx = ncx + ((o & 1) != 0 ? qw : -qw);
                                double ocy = ncy + ((o & 2) != 0 ? qw : -qw);
                                double ocz = ncz + ((o & 4) != 0 ? qw : -qw);
                                int cid = list.Count;
                                list.Add(new OctNode {
                                    Cx = ocx, Cy = ocy, Cz = ocz, Width = hw,
                                    Start = run, Count = counts[o], ChildBase = -1, Level = nextLv
                                });
                                nextLevel.Add(cid);
                                run += counts[o];
                            }
                        }
                        // Partition perm[start..end) into scratch and copy back
                        for (int i = start; i < end; i++) {
                            int idx = perm[i];
                            int oct = (x[idx] >= ncx ? 1 : 0) | (y[idx] >= ncy ? 2 : 0) | (z[idx] >= ncz ? 4 : 0);
                            scratch[offsets[oct]++] = idx;
                        }
                        Array.Copy(scratch, start, perm, start, node.Count);

                        node.ChildBase = childBase;
                        node.ChildMask = mask;
                        list[nid] = node;
                    }
                    var tmp = curLevel; curLevel = nextLevel; nextLevel = tmp;
                }
                levelStarts.Add(list.Count);

                Nodes = list.ToArray();
                LevelStart = levelStarts.ToArray();
                MaxLevel = maxLv;
                OrigIdx = perm;
                InvIdx = new int[N];
                Px = new double[N]; Py = new double[N]; Pz = new double[N];
                for (int i = 0; i < N; i++) {
                    int orig = perm[i];
                    InvIdx[orig] = i;
                    Px[i] = x[orig]; Py[i] = y[orig]; Pz[i] = z[orig];
                }
            }

            public void UpdateVectorReps(double[] vx, double[] vy, double[] vz)
            {
                // Traverse bottom-up level by level (compact BFS order)
                for (int lv = MaxLevel; lv >= 0; lv--) {
                    int a = LevelStart[lv], b = LevelStart[lv + 1];
                    for (int nid = a; nid < b; nid++) {
                        ref OctNode node = ref Nodes[nid];
                        double wx = 0, wy = 0, wz = 0, sx = 0, sy = 0, sz = 0, wsum = 0;
                        if (node.ChildBase < 0) {
                            int end = node.Start + node.Count;
                            for (int i = node.Start; i < end; i++) {
                                double lx = vx[i], ly = vy[i], lz = vz[i];
                                double m = Math.Sqrt(lx * lx + ly * ly + lz * lz);
                                sx += lx; sy += ly; sz += lz;
                                if (m > 0) {
                                    wx += m * Px[i]; wy += m * Py[i]; wz += m * Pz[i];
                                    wsum += m;
                                }
                            }
                        } else {
                            int cid = node.ChildBase;
                            int mask = node.ChildMask;
                            for (int o = 0; o < 8; o++) {
                                if ((mask & (1 << o)) == 0) continue;
                                ref OctNode ch = ref Nodes[cid++];
                                sx += ch.VecX; sy += ch.VecY; sz += ch.VecZ;
                                double m = ch.Weight;
                                if (m > 0) {
                                    wx += m * ch.RepX; wy += m * ch.RepY; wz += m * ch.RepZ;
                                    wsum += m;
                                }
                            }
                        }
                        node.VecX = sx; node.VecY = sy; node.VecZ = sz;
                        node.Weight = wsum;
                        if (wsum > 0) {
                            double inv = 1.0 / wsum;
                            node.RepX = wx * inv; node.RepY = wy * inv; node.RepZ = wz * inv;
                        } else {
                            node.RepX = node.Cx; node.RepY = node.Cy; node.RepZ = node.Cz;
                        }
                    }
                }
            }

            public void UpdateScalarReps(double[] s)
            {
                for (int lv = MaxLevel; lv >= 0; lv--) {
                    int a = LevelStart[lv], b = LevelStart[lv + 1];
                    for (int nid = a; nid < b; nid++) {
                        ref OctNode node = ref Nodes[nid];
                        double wx = 0, wy = 0, wz = 0, sum = 0, wsum = 0;
                        if (node.ChildBase < 0) {
                            int end = node.Start + node.Count;
                            for (int i = node.Start; i < end; i++) {
                                double sv = s[i];
                                double m = Math.Abs(sv);
                                sum += sv;
                                if (m > 0) {
                                    wx += m * Px[i]; wy += m * Py[i]; wz += m * Pz[i];
                                    wsum += m;
                                }
                            }
                        } else {
                            int cid = node.ChildBase;
                            int mask = node.ChildMask;
                            for (int o = 0; o < 8; o++) {
                                if ((mask & (1 << o)) == 0) continue;
                                ref OctNode ch = ref Nodes[cid++];
                                sum += ch.Scalar;
                                double m = ch.Weight;
                                if (m > 0) {
                                    wx += m * ch.RepX; wy += m * ch.RepY; wz += m * ch.RepZ;
                                    wsum += m;
                                }
                            }
                        }
                        node.Scalar = sum;
                        node.Weight = wsum;
                        if (wsum > 0) {
                            double inv = 1.0 / wsum;
                            node.RepX = wx * inv; node.RepY = wy * inv; node.RepZ = wz * inv;
                        } else {
                            node.RepX = node.Cx; node.RepY = node.Cy; node.RepZ = node.Cz;
                        }
                    }
                }
            }
        }

        // Normalize points into [-10/11, 10/11]^3 (isotropic scaling).
        static double Normalize(Vector3d[] pts, out double[] nx, out double[] ny, out double[] nz)
        {
            int n = pts.Length;
            nx = new double[n]; ny = new double[n]; nz = new double[n];
            double minX = double.PositiveInfinity, minY = minX, minZ = minX;
            double maxX = double.NegativeInfinity, maxY = maxX, maxZ = maxX;
            for (int i = 0; i < n; i++) {
                var p = pts[i];
                if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
            }
            double cx = 0.5 * (minX + maxX), cy = 0.5 * (minY + maxY), cz = 0.5 * (minZ + maxZ);
            double halfMax = 0.5 * Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ));
            double scale = halfMax > 0 ? FitHalfExtent / halfMax : 1.0;
            for (int i = 0; i < n; i++) {
                nx[i] = (pts[i].x - cx) * scale;
                ny[i] = (pts[i].y - cy) * scale;
                nz[i] = (pts[i].z - cz) * scale;
            }
            return scale;
        }

        static int ChildCount(int mask)
        {
            int c = 0;
            for (int o = 0; o < 8; o++) if ((mask & (1 << o)) != 0) c++;
            return c;
        }

        static void ApplyA(Octree tree, double[] vx, double[] vy, double[] vz, double[] outS, double w, double cOpen, bool parallel)
        {
            tree.UpdateVectorReps(vx, vy, vz);
            int n = tree.N;
            double w2 = w * w;
            double c2 = cOpen * cOpen;
            double[] px = tree.Px, py = tree.Py, pz = tree.Pz;
            OctNode[] nodes = tree.Nodes;

            void EvalOne(int i)
            {
                double xi = px[i], yi = py[i], zi = pz[i];
                double acc = 0.0;
                // Explicit small stack (maxDepth 15 => <= 128 entries)
                Span<int> stack = stackalloc int[160];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    ref OctNode nd = ref nodes[stack[--sp]];
                    if (nd.Weight <= 0) continue;
                    double hw = 0.5 * nd.Width;
                    double fdx = Math.Abs(xi - nd.Cx) + hw;
                    double fdy = Math.Abs(yi - nd.Cy) + hw;
                    double fdz = Math.Abs(zi - nd.Cz) + hw;
                    if (fdx * fdx + fdy * fdy + fdz * fdz < w2) continue;

                    double dx = xi - nd.RepX, dy = yi - nd.RepY, dz = zi - nd.RepZ;
                    double d2 = dx * dx + dy * dy + dz * dz;
                    if (d2 > c2 * nd.Width * nd.Width && d2 >= w2) {
                        double invR = 1.0 / Math.Sqrt(d2);
                        double invR3 = invR * invR * invR * InvFourPi;
                        acc -= (dx * nd.VecX + dy * nd.VecY + dz * nd.VecZ) * invR3;
                    } else if (nd.ChildBase >= 0) {
                        int cnt = ChildCount(nd.ChildMask);
                        int cb = nd.ChildBase;
                        for (int k = 0; k < cnt; k++) stack[sp++] = cb + k;
                    } else {
                        int end = nd.Start + nd.Count;
                        for (int j = nd.Start; j < end; j++) {
                            double rx = xi - px[j], ry = yi - py[j], rz = zi - pz[j];
                            double r2 = rx * rx + ry * ry + rz * rz;
                            if (r2 < w2) continue;
                            double invR = 1.0 / Math.Sqrt(r2);
                            double invR3 = invR * invR * invR * InvFourPi;
                            acc -= (rx * vx[j] + ry * vy[j] + rz * vz[j]) * invR3;
                        }
                    }
                }
                outS[i] = acc;
            }

            if (parallel) Parallel.For(0, n, EvalOne);
            else for (int i = 0; i < n; i++) EvalOne(i);
        }

        static void ApplyAT(Octree tree, double[] s, double[] outX, double[] outY, double[] outZ, double w, double cOpen, bool parallel)
        {
            tree.UpdateScalarReps(s);
            int n = tree.N;
            double w2 = w * w;
            double c2 = cOpen * cOpen;
            double[] px = tree.Px, py = tree.Py, pz = tree.Pz;
            OctNode[] nodes = tree.Nodes;

            void EvalOne(int i)
            {
                double xi = px[i], yi = py[i], zi = pz[i];
                double ax = 0.0, ay = 0.0, az = 0.0;
                Span<int> stack = stackalloc int[160];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    ref OctNode nd = ref nodes[stack[--sp]];
                    if (nd.Weight <= 0) continue;
                    double hw = 0.5 * nd.Width;
                    double fdx = Math.Abs(xi - nd.Cx) + hw;
                    double fdy = Math.Abs(yi - nd.Cy) + hw;
                    double fdz = Math.Abs(zi - nd.Cz) + hw;
                    if (fdx * fdx + fdy * fdy + fdz * fdz < w2) continue;

                    double dx = xi - nd.RepX, dy = yi - nd.RepY, dz = zi - nd.RepZ;
                    double d2 = dx * dx + dy * dy + dz * dz;
                    if (d2 > c2 * nd.Width * nd.Width && d2 >= w2) {
                        double invR = 1.0 / Math.Sqrt(d2);
                        double k = nd.Scalar * invR * invR * invR * InvFourPi;
                        ax += dx * k; ay += dy * k; az += dz * k;
                    } else if (nd.ChildBase >= 0) {
                        int cnt = ChildCount(nd.ChildMask);
                        int cb = nd.ChildBase;
                        for (int k = 0; k < cnt; k++) stack[sp++] = cb + k;
                    } else {
                        int end = nd.Start + nd.Count;
                        for (int j = nd.Start; j < end; j++) {
                            double rx = xi - px[j], ry = yi - py[j], rz = zi - pz[j];
                            double r2 = rx * rx + ry * ry + rz * rz;
                            if (r2 < w2) continue;
                            double invR = 1.0 / Math.Sqrt(r2);
                            double k = s[j] * invR * invR * invR * InvFourPi;
                            ax += rx * k; ay += ry * k; az += rz * k;
                        }
                    }
                }
                outX[i] = ax; outY[i] = ay; outZ[i] = az;
            }

            if (parallel) Parallel.For(0, n, EvalOne);
            else for (int i = 0; i < n; i++) EvalOne(i);
        }

        // G(mu)_i = -grad F(x_i; mu) = sum_{r>=w} (mu_j / (4pi r^3) - 3 (y.mu_j) y / (4pi r^5)), y = x_i - x_j.
        // Assumes UpdateVectorReps(vx, vy, vz) has ALREADY been called for (vx, vy, vz) if reuseReps=true.
        static void ApplyG(Octree tree, double[] vx, double[] vy, double[] vz, double[] outX, double[] outY, double[] outZ, double w, double cOpen, bool parallel, bool reuseReps)
        {
            if (!reuseReps) tree.UpdateVectorReps(vx, vy, vz);
            int n = tree.N;
            double w2 = w * w;
            double c2 = cOpen * cOpen;
            double[] px = tree.Px, py = tree.Py, pz = tree.Pz;
            OctNode[] nodes = tree.Nodes;

            void EvalOne(int i)
            {
                double xi = px[i], yi = py[i], zi = pz[i];
                double ax = 0.0, ay = 0.0, az = 0.0;
                Span<int> stack = stackalloc int[160];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    ref OctNode nd = ref nodes[stack[--sp]];
                    if (nd.Weight <= 0) continue;
                    double hw = 0.5 * nd.Width;
                    double fdx = Math.Abs(xi - nd.Cx) + hw;
                    double fdy = Math.Abs(yi - nd.Cy) + hw;
                    double fdz = Math.Abs(zi - nd.Cz) + hw;
                    if (fdx * fdx + fdy * fdy + fdz * fdz < w2) continue;

                    double dx = xi - nd.RepX, dy = yi - nd.RepY, dz = zi - nd.RepZ;
                    double d2 = dx * dx + dy * dy + dz * dz;
                    if (d2 > c2 * nd.Width * nd.Width && d2 >= w2) {
                        double invR2 = 1.0 / d2;
                        double invR = Math.Sqrt(invR2);
                        double invR3 = invR2 * invR * InvFourPi;
                        double dot3 = 3.0 * (dx * nd.VecX + dy * nd.VecY + dz * nd.VecZ) * invR2 * invR3;
                        ax += nd.VecX * invR3 - dot3 * dx;
                        ay += nd.VecY * invR3 - dot3 * dy;
                        az += nd.VecZ * invR3 - dot3 * dz;
                    } else if (nd.ChildBase >= 0) {
                        int cnt = ChildCount(nd.ChildMask);
                        int cb = nd.ChildBase;
                        for (int k = 0; k < cnt; k++) stack[sp++] = cb + k;
                    } else {
                        int end = nd.Start + nd.Count;
                        for (int j = nd.Start; j < end; j++) {
                            double rx = xi - px[j], ry = yi - py[j], rz = zi - pz[j];
                            double r2 = rx * rx + ry * ry + rz * rz;
                            if (r2 < w2) continue;
                            double invR2 = 1.0 / r2;
                            double invR = Math.Sqrt(invR2);
                            double invR3 = invR2 * invR * InvFourPi;
                            double dot3 = 3.0 * (rx * vx[j] + ry * vy[j] + rz * vz[j]) * invR2 * invR3;
                            ax += vx[j] * invR3 - dot3 * rx;
                            ay += vy[j] * invR3 - dot3 * ry;
                            az += vz[j] * invR3 - dot3 * rz;
                        }
                    }
                }
                outX[i] = ax; outY[i] = ay; outZ[i] = az;
            }

            if (parallel) Parallel.For(0, n, EvalOne);
            else for (int i = 0; i < n; i++) EvalOne(i);
        }

        // Exact O(N^2) reference operators for self-test only
        static void BruteA(double[] px, double[] py, double[] pz, double[] vx, double[] vy, double[] vz, double[] outS, double w)
        {
            int n = px.Length;
            double w2 = w * w;
            for (int i = 0; i < n; i++) {
                double acc = 0, xi = px[i], yi = py[i], zi = pz[i];
                for (int j = 0; j < n; j++) {
                    double dx = xi - px[j], dy = yi - py[j], dz = zi - pz[j];
                    double r2 = dx * dx + dy * dy + dz * dz;
                    if (r2 < w2) continue;
                    double invR = 1.0 / Math.Sqrt(r2);
                    acc -= (dx * vx[j] + dy * vy[j] + dz * vz[j]) * (invR * invR * invR * InvFourPi);
                }
                outS[i] = acc;
            }
        }

        static void BruteAT(double[] px, double[] py, double[] pz, double[] s, double[] outX, double[] outY, double[] outZ, double w)
        {
            int n = px.Length;
            double w2 = w * w;
            for (int i = 0; i < n; i++) {
                double ax = 0, ay = 0, az = 0, xi = px[i], yi = py[i], zi = pz[i];
                for (int j = 0; j < n; j++) {
                    double dx = xi - px[j], dy = yi - py[j], dz = zi - pz[j];
                    double r2 = dx * dx + dy * dy + dz * dz;
                    if (r2 < w2) continue;
                    double invR = 1.0 / Math.Sqrt(r2);
                    double k = s[j] * invR * invR * invR * InvFourPi;
                    ax += dx * k; ay += dy * k; az += dz * k;
                }
                outX[i] = ax; outY[i] = ay; outZ[i] = az;
            }
        }

        static void BruteG(double[] px, double[] py, double[] pz, double[] vx, double[] vy, double[] vz, double[] outX, double[] outY, double[] outZ, double w)
        {
            int n = px.Length;
            double w2 = w * w;
            for (int i = 0; i < n; i++) {
                double ax = 0, ay = 0, az = 0, xi = px[i], yi = py[i], zi = pz[i];
                for (int j = 0; j < n; j++) {
                    double dx = xi - px[j], dy = yi - py[j], dz = zi - pz[j];
                    double r2 = dx * dx + dy * dy + dz * dz;
                    if (r2 < w2) continue;
                    double invR2 = 1.0 / r2;
                    double invR = Math.Sqrt(invR2);
                    double invR3 = invR2 * invR * InvFourPi;
                    double dot3 = 3.0 * (dx * vx[j] + dy * vy[j] + dz * vz[j]) * invR2 * invR3;
                    ax += vx[j] * invR3 - dot3 * dx;
                    ay += vy[j] * invR3 - dot3 * dy;
                    az += vz[j] * invR3 - dot3 * dz;
                }
                outX[i] = ax; outY[i] = ay; outZ[i] = az;
            }
        }

        public static WnncResult Orient(Vector3d[] pts, double noiseSigmaWorld, WnncOptions opt = null)
        {
            opt = opt ?? new WnncOptions();
            int n = pts.Length;
            var sw = Stopwatch.StartNew();
            double scale = Normalize(pts, out double[] nx, out double[] ny, out double[] nz);
            double sigmaNorm = Math.Max(0.0, noiseSigmaWorld * scale);
            double w1 = Math.Max(opt.BaseW1, opt.NoiseScaleW1 * sigmaNorm);
            double w2 = Math.Max(opt.BaseW2, opt.NoiseRatioW2 * w1);

            var tree = new Octree(nx, ny, nz, opt.MaxDepth, opt.LeafCapacity);
            long octreeMs = sw.ElapsedMilliseconds;
            sw.Restart();

            double[] mux = new double[n], muy = new double[n], muz = new double[n];
            double[] rx = new double[n], ry = new double[n], rz = new double[n];
            double[] gx = new double[n], gy = new double[n], gz = new double[n];
            double[] s = new double[n], e = new double[n], ar = new double[n];

            int iters = Math.Max(1, opt.Iterations);
            for (int iter = 0; iter < iters; iter++) {
                double t = iters > 1 ? (double)iter / (iters - 1) : 1.0;
                double w = w2 * (1.0 - t) + w1 * t;

                // 1. grad_step(mu; A_w, b=0.5)
                if (iter == 0) {
                    Array.Clear(s, 0, n);
                } else if (opt.ExactBruteForce) {
                    BruteA(tree.Px, tree.Py, tree.Pz, mux, muy, muz, s, w);
                } else {
                    ApplyA(tree, mux, muy, muz, s, w, opt.OpeningC, opt.Parallel);
                }

                for (int i = 0; i < n; i++) e[i] = 0.5 - s[i];
                if (opt.ExactBruteForce)
                    BruteAT(tree.Px, tree.Py, tree.Pz, e, rx, ry, rz, w);
                else
                    ApplyAT(tree, e, rx, ry, rz, w, opt.OpeningC, opt.Parallel);

                if (opt.ExactBruteForce)
                    BruteA(tree.Px, tree.Py, tree.Pz, rx, ry, rz, ar, w);
                else
                    ApplyA(tree, rx, ry, rz, ar, w, opt.OpeningC, opt.Parallel);

                double rr = 0, arar = 0;
                for (int i = 0; i < n; i++) {
                    rr += rx[i] * rx[i] + ry[i] * ry[i] + rz[i] * rz[i];
                    arar += ar[i] * ar[i];
                }
                if (arar > 0 && double.IsFinite(rr / arar)) {
                    double alpha = rr / arar;
                    for (int i = 0; i < n; i++) {
                        mux[i] += alpha * rx[i];
                        muy[i] += alpha * ry[i];
                        muz[i] += alpha * rz[i];
                    }
                }

                // 2. WNNC update: mu_hat = G_w(mu), rescale keeping |mu_i|
                if (opt.ExactBruteForce)
                    BruteG(tree.Px, tree.Py, tree.Pz, mux, muy, muz, gx, gy, gz, w);
                else
                    ApplyG(tree, mux, muy, muz, gx, gy, gz, w, opt.OpeningC, opt.Parallel, false);

                for (int i = 0; i < n; i++) {
                    double ml = Math.Sqrt(mux[i] * mux[i] + muy[i] * muy[i] + muz[i] * muz[i]);
                    double gl = Math.Sqrt(gx[i] * gx[i] + gy[i] * gy[i] + gz[i] * gz[i]);
                    if (gl > 0 && ml > 0) {
                        double f = ml / gl;
                        mux[i] = gx[i] * f;
                        muy[i] = gy[i] * f;
                        muz[i] = gz[i] * f;
                    }
                }
            }

            // Final consistency & residual evaluation at w1
            if (opt.ExactBruteForce) {
                BruteA(tree.Px, tree.Py, tree.Pz, mux, muy, muz, s, w1);
                BruteG(tree.Px, tree.Py, tree.Pz, mux, muy, muz, gx, gy, gz, w1);
            } else {
                ApplyA(tree, mux, muy, muz, s, w1, opt.OpeningC, opt.Parallel);
                ApplyG(tree, mux, muy, muz, gx, gy, gz, w1, opt.OpeningC, opt.Parallel, true);
            }

            double sumS = 0, sumSqErr = 0;
            int agree = 0;
            for (int i = 0; i < n; i++) {
                double diff = s[i] - 0.5;
                sumS += s[i];
                sumSqErr += diff * diff;
                double dot = mux[i] * gx[i] + muy[i] * gy[i] + muz[i] * gz[i];
                if (dot > 0) agree++;
            }

            long solveMs = sw.ElapsedMilliseconds;
            var unitN = new Vector3d[n];
            var muXo = new double[n]; var muYo = new double[n]; var muZo = new double[n];
            for (int i = 0; i < n; i++) {
                int orig = tree.OrigIdx[i];
                double vx = mux[i], vy = muy[i], vz = muz[i];
                muXo[orig] = vx; muYo[orig] = vy; muZo[orig] = vz;
                double l = Math.Sqrt(vx * vx + vy * vy + vz * vz);
                unitN[orig] = l > 0 ? new Vector3d(vx / l, vy / l, vz / l) : Vector3d.Zero;
            }

            return new WnncResult {
                UnitNormals = unitN,
                MuX = muXo, MuY = muYo, MuZ = muZo,
                NormScale = scale,
                UsedW1 = w1, UsedW2 = w2,
                ResidualRms = Math.Sqrt(sumSqErr / Math.Max(1, n)),
                ResidualMean = sumS / Math.Max(1, n),
                WnncAgreeFrac = (double)agree / Math.Max(1, n),
                OctreeMs = octreeMs,
                SolveMs = solveMs,
                PointCount = n
            };
        }

        // Self-test on synthetic unit sphere (1,000 pts) before running any real model.
        public static bool RunSelfTest()
        {
            const int n = 1000;
            var pts = new Vector3d[n];
            var truth = new Vector3d[n];
            double golden = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < n; i++) {
                double y = 1.0 - (i / (double)(n - 1)) * 2.0;
                double r = Math.Sqrt(Math.Max(0, 1.0 - y * y));
                double theta = golden * i;
                var d = new Vector3d(Math.Cos(theta) * r, y, Math.Sin(theta) * r).Normalized;
                pts[i] = d;
                truth[i] = d;
            }

            // 1. Check treecode vs brute-force O(N^2) on A, A^T, G and adjoint <s, A mu> == <A^T s, mu>
            Normalize(pts, out double[] nx, out double[] ny, out double[] nz);
            var tree = new Octree(nx, ny, nz, 15, 16);
            var rng = new Random(42);
            double[] vx = new double[n], vy = new double[n], vz = new double[n], sv = new double[n];
            for (int i = 0; i < n; i++) {
                vx[i] = rng.NextDouble() - 0.5;
                vy[i] = rng.NextDouble() - 0.5;
                vz[i] = rng.NextDouble() - 0.5;
                sv[i] = rng.NextDouble() - 0.5;
            }
            double w = 0.05;
            double[] aT = new double[n], aB = new double[n];
            double[] atTx = new double[n], atTy = new double[n], atTz = new double[n];
            double[] atBx = new double[n], atBy = new double[n], atBz = new double[n];
            double[] gTx = new double[n], gTy = new double[n], gTz = new double[n];
            double[] gBx = new double[n], gBy = new double[n], gBz = new double[n];

            ApplyA(tree, vx, vy, vz, aT, w, 2.0, false);
            BruteA(tree.Px, tree.Py, tree.Pz, vx, vy, vz, aB, w);
            ApplyG(tree, vx, vy, vz, gTx, gTy, gTz, w, 2.0, false, true);
            BruteG(tree.Px, tree.Py, tree.Pz, vx, vy, vz, gBx, gBy, gBz, w);
            ApplyAT(tree, sv, atTx, atTy, atTz, w, 2.0, false);
            BruteAT(tree.Px, tree.Py, tree.Pz, sv, atBx, atBy, atBz, w);

            double RelErr1(double[] a, double[] b)
            {
                double num = 0, den = 0;
                for (int i = 0; i < a.Length; i++) { double d = a[i] - b[i]; num += d * d; den += b[i] * b[i]; }
                return den > 0 ? Math.Sqrt(num / den) : 0;
            }
            double RelErr3(double[] ax, double[] ay, double[] az, double[] bx, double[] by, double[] bz)
            {
                double num = 0, den = 0;
                for (int i = 0; i < ax.Length; i++) {
                    double dx = ax[i] - bx[i], dy = ay[i] - by[i], dz = az[i] - bz[i];
                    num += dx * dx + dy * dy + dz * dz;
                    den += bx[i] * bx[i] + by[i] * by[i] + bz[i] * bz[i];
                }
                return den > 0 ? Math.Sqrt(num / den) : 0;
            }
            double errA = RelErr1(aT, aB);
            double errAT = RelErr3(atTx, atTy, atTz, atBx, atBy, atBz);
            double errG = RelErr3(gTx, gTy, gTz, gBx, gBy, gBz);

            double lhs = 0, rhs = 0;
            for (int i = 0; i < n; i++) {
                lhs += sv[i] * aB[i];
                rhs += vx[i] * atBx[i] + vy[i] * atBy[i] + vz[i] * atBz[i];
            }
            double adjErr = Math.Abs(lhs - rhs) / Math.Max(1e-15, Math.Abs(lhs));

            // 2. Run WNNC orientation on 1,000-pt unit sphere (treecode)
            var res = Orient(pts, 0.0, new WnncOptions { Parallel = true });
            int right = 0; double dotSum = 0;
            for (int i = 0; i < n; i++) {
                double d = res.UnitNormals[i].Dot(truth[i]);
                if (d > 0) right++;
                dotSum += d;
            }
            double fracRight = (double)right / n;
            double meanDot = dotSum / n;

            Console.WriteLine($"SELF-TEST (1000-pt unit sphere, w={w}, c=2.0):");
            Console.WriteLine($"  treecode vs brute-force rel L2: A={errA:P2}, A^T={errAT:P2}, G={errG:P2}");
            Console.WriteLine($"  adjoint |<s,A mu>-<A^T s,mu>|/|<s,A mu>| = {adjErr:E3}");
            Console.WriteLine($"  WNNC sphere: right={right}/{n} ({fracRight:P2}), mean_dot={meanDot:F4}, resRms={res.ResidualRms:F4}, resMean={res.ResidualMean:F4}, agree={res.WnncAgreeFrac:P2}, time={res.OctreeMs + res.SolveMs}ms");

            bool ok = errA < 0.02 && errAT < 0.02 && errG < 0.02 && adjErr < 1e-12 && fracRight == 1.0;
            Console.WriteLine($"  SELF-TEST RESULT: {(ok ? "PASS" : "FAIL")}");
            return ok;
        }
    }
}
