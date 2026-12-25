// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Stratified samples for the volume IoU of meshes with more than MeshRepairMetrics.MaxSampledComponents connected components.
    /// There sample_region gives up the boxes around the components and samples the whole box of both meshes; for parts far apart that box
    /// is mostly empty space (the #1930 plate scene with 32 parts: a box of volume 961k around solids of about 8), no sample hits the input,
    /// the IoU is NaN and the closed-parts fallback, which does not judge extra volume, accepted a blob of 10 times the volume with 1.
    /// <para>
    /// The box is split on a uniform grid into two strata: the core, the cells that the box of any connected component of either mesh meets
    /// (the triangles' bounds, so a closed component's solid lies in it), and the rest. Both are sampled, the core with 7/8 of the samples, the
    /// rest with 1/8 (each from its own list of cells: a cell picked uniformly, a point in it), so the estimate stays unbiased wherever the solids are (an open component's winding solid
    /// can reach beyond its box). With V1, V2 the strata's volumes, n_s the samples of stratum s and b_s, u_s, o_s its samples in both
    /// solids, in their union and in only one,
    ///   IoU = (V1 b1 / n1 + V2 b2 / n2) / (V1 u1 / n1 + V2 u2 / n2),
    /// the Horvitz-Thompson estimate of each volume (stratified random sampling: Cochran, Sampling Techniques, 3rd ed., 1977, ch. 5) and their
    /// ratio. The cells are marked with a 3D difference array (8 updates per box, one prefix sum over the grid), so the cost is the number
    /// of boxes plus the number of cells, at most MaxCells; V1 is a count of cells, exact.
    /// </para>
    /// Deterministic: one Random(seed) draws the points in a fixed order, the inside tests run in parallel into arrays by index, and the counts
    /// are summed serially. 2^k scale invariant: the cell is a power of two (rounded up from the parts' median extent), so a 2^k scaled scene
    /// has the same grid, the same points scaled and the same counts. Cost on an input without a solid (the estimators come here only after
    /// the region found none): the build and a pilot of PilotSamples samples of both strata, which find none either (the full pass runs only after a hit).
    /// <para>
    /// Residual limit of the pilot: a solid below about 1/3000 of the core's volume (7/8 of 4096 samples in the core: hit with probability
    /// about 1 - e^-1 at 1/3584) is often missed by it; the estimate is then NaN as before #1985, and the closed-parts fallback of #1932 decides,
    /// which does not judge extra volume and can read 1. Accepted for the pilot's cost (coordinator, #1993 review).
    /// </para>
    /// </summary>
    internal sealed class SampleStrata
    {
        /// <summary> the grid has at most this many cells (the cells are at least as large as the box's volume divided by it) </summary>
        internal const int MaxCells = 1 << 21;
        /// <summary> the share of the samples drawn from the rest (outside the core) </summary>
        internal const double RestShare = 1.0 / 8;
        /// <summary> samples drawn first (core and rest as in the full pass); only if one of them is in the reference's solid do the full stratified samples follow </summary>
        internal const int PilotSamples = 4096;

        readonly AxisAlignedBox3d box;
        readonly int nx, ny, nz;
        readonly double cx, cy, cz;
        readonly bool[] core;               // the dense grid (null when the core is sparse)
        readonly HashSet<long> coreSet;     // the sparse core: cell keys x | y << 21 | z << 42 (null when the grid is dense)
        readonly long[] coreCells;          // the core's cells, in index order: dense (z ny + y) nx + x, sparse the key
        readonly int[] restCells;           // the dense rest; sparse: not stored, a cell is drawn uniformly and drawn again if it is in the core
        /// <summary> the volumes of the core and of the rest (the box minus the core) </summary>
        internal readonly double CoreVolume, RestVolume;
        /// <summary>
        /// the same as the numbers of cells (the weights of the estimates): the volumes are the cell volume times these, which underflows for a scene of 2^-900
        /// (cx cy cz is 2^-2700) and rounds differently from one scale to the next, so the estimates use the counts, which a 2^k scaled scene has the same
        /// </summary>
        readonly double coreWeight, restWeight;
        /// <summary> true when the core covers a certified empty-rest box cover so restWeight is provably 0 (not statistical) </summary>
        internal readonly bool EmptyRestCertified;
        /// <summary> strata built on this thread (Build runs on the caller's thread, in the Lazy of SampleRegion): for tests of the sharing in has_solid </summary>
        [ThreadStatic] internal static int BuildsOnThisThread;

        SampleStrata(AxisAlignedBox3d box, List<AxisAlignedBox3d> parts, bool emptyRestCertified = false)
        {
            this.box = box;
            EmptyRestCertified = emptyRestCertified;
            // the cell: the median of the parts' largest extents (a part meets a few cells), rounded up to a power of two (exact under 2^k
            // scales), doubled until the grid has at most MaxCells cells
            var sizes = new List<double>();
            foreach (var b in parts) sizes.Add(Math.Max(b.Width, Math.Max(b.Height, b.Depth)));
            sizes.Sort();
            double cell = sizes.Count > 0 ? sizes[sizes.Count / 2] : 0;
            if (!(cell > 0)) cell = Math.Max(box.Width, Math.Max(box.Height, box.Depth));
            cell = pow2_at_least(cell);
            nx = dims(box.Width, cell); ny = dims(box.Height, cell); nz = dims(box.Depth, cell);
            // (the product in double: each factor is at most MaxCells = 2^21, so a long product could reach 2^63 and wrap; in double it is
            // exact up to 2^53 and rounds, never wraps, above)
            // A grid of more than MaxCells cells (a box far larger than its parts, #2005: 100 unit boxes and a far sheet in a box of 6000 x 120 x 120) is not
            // made coarser until it fits: its core, the cells the parts meet, is kept as a set (at most MaxCells cells: the sum of the parts' cell ranges
            // bounds it, the cell is doubled until it does, and until the core is at most half of the grid, so that the rest, drawn by rejection, needs two
            // draws on average), the cells stay as small as the parts and the core's share of the samples hits their solids
            // as densely as the parts fill their cells
            HashSet<long> sparse = null;
            while ((double)nx * ny * nz > MaxCells) {
                double ranges = 0;
                double dx = box.Width / nx, dy = box.Height / ny, dz = box.Depth / nz;
                foreach (var b in parts) {
                    int x0, x1, y0, y1, z0, z1;
                    if (emptyRestCertified) {
                        certified_axis_range(b.Min.x, b.Max.x, box.Min.x, dx, nx, out x0, out x1);
                        certified_axis_range(b.Min.y, b.Max.y, box.Min.y, dy, ny, out y0, out y1);
                        certified_axis_range(b.Min.z, b.Max.z, box.Min.z, dz, nz, out z0, out z1);
                    } else {
                        x0 = index(b.Min.x, box.Min.x, dx, nx); x1 = index(b.Max.x, box.Min.x, dx, nx);
                        y0 = index(b.Min.y, box.Min.y, dy, ny); y1 = index(b.Max.y, box.Min.y, dy, ny);
                        z0 = index(b.Min.z, box.Min.z, dz, nz); z1 = index(b.Max.z, box.Min.z, dz, nz);
                    }
                    ranges += (double)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
                    if (ranges > MaxCells)
                        break;
                }
                if (ranges <= MaxCells) {
                    sparse = sparse_core(parts, nx, ny, nz);
                    if (2.0 * sparse.Count <= (double)nx * ny * nz)
                        break;
                    sparse = null;
                }
                cell *= 2;
                nx = dims(box.Width, cell); ny = dims(box.Height, cell); nz = dims(box.Depth, cell);
            }
            cx = box.Width / nx; cy = box.Height / ny; cz = box.Depth / nz;
            if (sparse != null) {
                coreSet = sparse;
                var keys = new List<long>(sparse);
                keys.Sort();
                coreCells = keys.ToArray();
                restCells = null;
                double cellVol = cx * cy * cz;
                CoreVolume = coreCells.Length * cellVol;
                RestVolume = emptyRestCertified ? 0 : Math.Max(0, ((double)nx * ny * nz - coreCells.Length) * cellVol);
                coreWeight = coreCells.Length;
                restWeight = emptyRestCertified ? 0 : Math.Max(0, (double)nx * ny * nz - coreCells.Length);
                return;
            }
            // the cells each part meets: +1 / -1 at the corners of its cell range (a 3D difference array), then the prefix sums
            int sx = nx + 1, sy = ny + 1, sz = nz + 1;
            var diff = new int[(long)sx * sy * sz];
            foreach (var b in parts) {
                int x0, x1, y0, y1, z0, z1;
                if (emptyRestCertified) {
                    certified_axis_range(b.Min.x, b.Max.x, box.Min.x, cx, nx, out x0, out x1); ++x1;
                    certified_axis_range(b.Min.y, b.Max.y, box.Min.y, cy, ny, out y0, out y1); ++y1;
                    certified_axis_range(b.Min.z, b.Max.z, box.Min.z, cz, nz, out z0, out z1); ++z1;
                } else {
                    x0 = index(b.Min.x, box.Min.x, cx, nx); x1 = index(b.Max.x, box.Min.x, cx, nx) + 1;
                    y0 = index(b.Min.y, box.Min.y, cy, ny); y1 = index(b.Max.y, box.Min.y, cy, ny) + 1;
                    z0 = index(b.Min.z, box.Min.z, cz, nz); z1 = index(b.Max.z, box.Min.z, cz, nz) + 1;
                }
                for (int c = 0; c < 8; ++c) {
                    int x = (c & 1) == 0 ? x0 : x1, y = (c & 2) == 0 ? y0 : y1, z = (c & 4) == 0 ? z0 : z1;
                    int sign = (((c & 1) ^ ((c >> 1) & 1) ^ ((c >> 2) & 1)) == 0) ? 1 : -1;
                    diff[((long)z * sy + y) * sx + x] += sign;
                }
            }
            for (int z = 0; z < sz; ++z)
                for (int y = 0; y < sy; ++y)
                    for (int x = 0; x < sx; ++x) {
                        long i = ((long)z * sy + y) * sx + x;
                        if (x > 0) diff[i] += diff[i - 1];
                        if (y > 0) diff[i] += diff[i - sx];
                        if (z > 0) diff[i] += diff[i - (long)sx * sy];
                        if (x > 0 && y > 0) diff[i] -= diff[i - sx - 1];
                        if (x > 0 && z > 0) diff[i] -= diff[i - (long)sx * sy - 1];
                        if (y > 0 && z > 0) diff[i] -= diff[i - (long)sx * sy - sx];
                        if (x > 0 && y > 0 && z > 0) diff[i] += diff[i - (long)sx * sy - sx - 1];
                    }
            core = new bool[nx * ny * nz];
            var list = new List<int>();
            var rest = new List<int>();
            for (int z = 0; z < nz; ++z)
                for (int y = 0; y < ny; ++y)
                    for (int x = 0; x < nx; ++x) {
                        int c = (z * ny + y) * nx + x;
                        if (diff[((long)z * sy + y) * sx + x] > 0) {
                            core[c] = true;
                            list.Add(c);
                        } else {
                            rest.Add(c);
                        }
                    }
            coreCells = list.Select(i => (long)i).ToArray();
            restCells = rest.ToArray();
            double cellVolume = cx * cy * cz;
            CoreVolume = coreCells.Length * cellVolume;
            RestVolume = emptyRestCertified ? 0 : Math.Max(0, (double)(core.Length - coreCells.Length) * cellVolume);
            coreWeight = coreCells.Length;
            restWeight = emptyRestCertified ? 0 : Math.Max(0, (double)(core.Length - coreCells.Length));
        }

        // the cells the parts meet, as keys (the ranges are those of index() on the grid nx x ny x nz)
        HashSet<long> sparse_core(List<AxisAlignedBox3d> parts, int gx, int gy, int gz)
        {
            double sx = box.Width / gx, sy = box.Height / gy, sz = box.Depth / gz;
            var set = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (var b in parts) {
                int x0, x1, y0, y1, z0, z1;
                if (EmptyRestCertified) {
                    certified_axis_range(b.Min.x, b.Max.x, box.Min.x, sx, gx, out x0, out x1);
                    certified_axis_range(b.Min.y, b.Max.y, box.Min.y, sy, gy, out y0, out y1);
                    certified_axis_range(b.Min.z, b.Max.z, box.Min.z, sz, gz, out z0, out z1);
                } else {
                    x0 = index(b.Min.x, box.Min.x, sx, gx); x1 = index(b.Max.x, box.Min.x, sx, gx);
                    y0 = index(b.Min.y, box.Min.y, sy, gy); y1 = index(b.Max.y, box.Min.y, sy, gy);
                    z0 = index(b.Min.z, box.Min.z, sz, gz); z1 = index(b.Max.z, box.Min.z, sz, gz);
                }
                for (int z = z0; z <= z1; ++z)
                    for (int y = y0; y <= y1; ++y)
                        for (int x = x0; x <= x1; ++x)
                            set.Add(key(x, y, z));
            }
            return set;
        }

        // Outward-safe inclusive cell range [i0, i1] so no grid cell outside [i0, i1] can contain any point of [lo, hi]
        // under binary64 rounding of box.Min + (i + u) * cell (u in [0, 1)). Uses O(1) fast path + O(log n) binary search
        // so large-offset / UTM inputs where ulp(min) >> cell never scan O(n) cells linearly.
        static void certified_axis_range(double lo, double hi, double min, double cell, int n, out int i0, out int i1)
        {
            i0 = index(lo, min, cell, n);
            if (i0 > 0 && ExactInterval.Up(min + ExactInterval.Up(i0 * cell)) >= lo) {
                if (i0 == 1 || ExactInterval.Up(min + ExactInterval.Up((i0 - 1) * cell)) < lo) {
                    --i0;
                } else if (ExactInterval.Up(min + ExactInterval.Up(0.0)) >= lo) {
                    i0 = 0;
                } else {
                    int a = 0, b = i0 - 1;
                    while (a < b) {
                        int mid = a + ((b - a + 1) >> 1);
                        if (ExactInterval.Up(min + ExactInterval.Up(mid * cell)) < lo)
                            a = mid;
                        else
                            b = mid - 1;
                    }
                    i0 = a;
                }
            }
            i1 = index(hi, min, cell, n);
            if (i1 < n - 1 && ExactInterval.Down(min + ExactInterval.Down((i1 + 1) * cell)) <= hi) {
                if (i1 == n - 2 || ExactInterval.Down(min + ExactInterval.Down((i1 + 2) * cell)) > hi) {
                    ++i1;
                } else if (ExactInterval.Down(min + ExactInterval.Down((double)n * cell)) <= hi) {
                    i1 = n - 1;
                } else {
                    int a = i1 + 1, b = n - 1;
                    while (a < b) {
                        int mid = a + ((b - a) >> 1);
                        if (ExactInterval.Down(min + ExactInterval.Down((mid + 1) * cell)) > hi)
                            b = mid;
                        else
                            a = mid + 1;
                    }
                    i1 = a;
                }
            }
        }

        static long key(int x, int y, int z) { return ((long)z << 42) | ((long)y << 21) | (long)x; }

        // the smallest power of two at least x > 0 (exact: from the exponent bits)
        static double pow2_at_least(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            if (e == 0 || e == 0x7FF)
                return x;       // (subnormal or not finite: left as it is; the doubling loop and dims bound the grid)
            double p = BitConverter.Int64BitsToDouble((long)e << 52);       // 2^(e - 1023) <= x
            return p == x ? p : 2 * p;
        }

        static int dims(double extent, double cell)
        {
            double n = Math.Ceiling(extent / cell);
            return (int)Math.Max(1, Math.Min(MaxCells, n));
        }

        static int index(double v, double min, double cell, int n)
        {
            int i = (int)Math.Floor((v - min) / cell);
            return Math.Max(0, Math.Min(n - 1, i));
        }

        /// <summary> the strata of box for the connected components of a and b (b may be null); null if there is no component with area </summary>
        internal static SampleStrata Build(AxisAlignedBox3d box, DMesh3 a, DMesh3 b)
        {
            var parts = new List<AxisAlignedBox3d>();
            add_components(a, box, parts);
            if (b != null && b.TriangleCount > 0)
                add_components(b, box, parts);
            if (parts.Count == 0 || !(box.Width > 0 && box.Height > 0 && box.Depth > 0))
                return null;
            BuildsOnThisThread++;
            return new SampleStrata(box, parts);
        }

        /// <summary>
        /// Strata whose core covers a solid-angle-certified box cover (<see cref="VolumeEmptyRestCertificate"/>):
        /// every point of both solids in <paramref name="box"/> is proven to lie inside the core, so the rest
        /// stratum has exact zero weight (<c>restWeight = 0</c>) and receives no samples (#2142 lever 2a).
        /// </summary>
        internal static SampleStrata BuildCertified(AxisAlignedBox3d box, List<AxisAlignedBox3d> certifiedBoxes)
        {
            if (certifiedBoxes == null || certifiedBoxes.Count == 0 || !VolumeEmptyRestCertificate.IsFinitePositiveBox(box))
                return null;
            var parts = new List<AxisAlignedBox3d>(certifiedBoxes.Count);
            for (int i = 0; i < certifiedBoxes.Count; ++i) {
                AxisAlignedBox3d b = certifiedBoxes[i];
                if (!VolumeEmptyRestCertificate.IsFiniteBox(b))
                    return null;
                b = new AxisAlignedBox3d(Math.Max(b.Min.x, box.Min.x), Math.Max(b.Min.y, box.Min.y), Math.Max(b.Min.z, box.Min.z),
                    Math.Min(b.Max.x, box.Max.x), Math.Min(b.Max.y, box.Max.y), Math.Min(b.Max.z, box.Max.z));
                if (b.Max.x - b.Min.x >= 0 && b.Max.y - b.Min.y >= 0 && b.Max.z - b.Min.z >= 0)
                    parts.Add(b);
            }
            if (parts.Count == 0)
                return null;
            BuildsOnThisThread++;
            return new SampleStrata(box, parts, emptyRestCertified: true);
        }

        static void add_components(DMesh3 mesh, AxisAlignedBox3d clip, List<AxisAlignedBox3d> parts)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            foreach (var comp in comps.Components) {
                // (no test of the area: the area of a part of extent 2^-300 underflows to 0 and the part would be left out at that scale and kept at unit size; a
                // part of zero area is a degenerate triangle, one more cell of the core)
                var b = AxisAlignedBox3d.Empty;
                foreach (int tid in comp.Indices)
                    b.Contain(mesh.GetTriBounds(tid));
                // (clipped by hand: AxisAlignedBox3d.Intersect returns the empty box for a flat part, a sheet, which would leave it out of the core)
                b = new AxisAlignedBox3d(Math.Max(b.Min.x, clip.Min.x), Math.Max(b.Min.y, clip.Min.y), Math.Max(b.Min.z, clip.Min.z),
                    Math.Min(b.Max.x, clip.Max.x), Math.Min(b.Max.y, clip.Max.y), Math.Min(b.Max.z, clip.Max.z));
                if (b.Max.x - b.Min.x >= 0 && b.Max.y - b.Min.y >= 0 && b.Max.z - b.Min.z >= 0)
                    parts.Add(b);
            }
        }

        /// <summary> the core has a cell </summary>
        internal bool HasCore { get { return coreWeight > 0; } }

        internal bool InCore(Vector3d p) { return in_core(p); }

        bool in_core(Vector3d p)
        {
            int x = index(p.x, box.Min.x, cx, nx), y = index(p.y, box.Min.y, cy, ny), z = index(p.z, box.Min.z, cz, nz);
            return coreSet != null ? coreSet.Contains(key(x, y, z)) : core[(z * ny + y) * nx + x];
        }

        /// <summary> a uniform point of the core (a cell picked uniformly, a point in it) </summary>
        internal Vector3d NextCore(Random rnd)
        {
            long c = coreCells[Math.Min(coreCells.Length - 1, (int)(rnd.NextDouble() * coreCells.Length))];
            int x, y, z;
            if (coreSet != null) { x = (int)(c & 0x1FFFFF); y = (int)((c >> 21) & 0x1FFFFF); z = (int)(c >> 42); }
            else { x = (int)(c % nx); y = (int)((c / nx) % ny); z = (int)(c / ((long)nx * ny)); }
            return new Vector3d(box.Min.x + (x + rnd.NextDouble()) * cx, box.Min.y + (y + rnd.NextDouble()) * cy, box.Min.z + (z + rnd.NextDouble()) * cz);
        }

        /// <summary> a uniform point of the rest (a cell of the rest picked uniformly, a point in it: no rejection, so no unbounded loop) </summary>
        internal Vector3d NextRest(Random rnd)
        {
            int x, y, z;
            if (coreSet != null) {
                // (a cell of the grid drawn uniformly, drawn again if it is in the core: the core is at most half of the grid, two draws on average; after 64 draws,
                // which has a probability of 2^-64, the first cell of the rest from the last draw on, so that the loop is bounded)
                x = y = z = 0;
                for (int tries = 0; ; ++tries) {
                    x = Math.Min(nx - 1, (int)(rnd.NextDouble() * nx)); y = Math.Min(ny - 1, (int)(rnd.NextDouble() * ny)); z = Math.Min(nz - 1, (int)(rnd.NextDouble() * nz));
                    if (coreSet.Contains(key(x, y, z)) == false)
                        break;
                    if (tries >= 64) {
                        while (coreSet.Contains(key(x, y, z))) {
                            if (++x == nx) { x = 0; if (++y == ny) { y = 0; z = (z + 1) % nz; } }
                        }
                        break;
                    }
                }
            } else {
                int c = restCells[Math.Min(restCells.Length - 1, (int)(rnd.NextDouble() * restCells.Length))];
                x = c % nx; y = (c / nx) % ny; z = c / (nx * ny);
            }
            return new Vector3d(box.Min.x + (x + rnd.NextDouble()) * cx, box.Min.y + (y + rnd.NextDouble()) * cy, box.Min.z + (z + rnd.NextDouble()) * cz);
        }

        // a pilot of PilotSamples points of both strata, split as the full pass (Random(seed ^ 0x5bd1e995)): how many are in the reference's solid?
        // (if none, the full pass is not run: an input without a solid costs the build and the pilot only)
        int pilot_hit_count(Func<Vector3d, bool> referenceInside, int seed)
        {
            var rnd = new Random(seed ^ 0x5bd1e995);
            split(PilotSamples, out int n1, out int n2);
            var pts = new Vector3d[n1 + n2];
            for (int k = 0; k < n1; ++k) pts[k] = NextCore(rnd);
            for (int k = n1; k < pts.Length; ++k) pts[k] = NextRest(rnd);
            int hit = 0;
            gParallel.BlockStartEnd(0, pts.Length - 1, (start, end) => {
                int mine = 0;
                for (int k = start; k <= end; ++k)
                    if (referenceInside(pts[k])) ++mine;
                if (mine > 0) System.Threading.Interlocked.Add(ref hit, mine);
            }, 256, false);
            return hit;
        }

        bool pilot_hits(Func<Vector3d, bool> referenceInside, int seed) { return pilot_hit_count(referenceInside, seed) > 0; }

        /// <summary> the share of the pilot's samples (drawn as the full pass draws them) that are in the reference's solid: the strata's hits per sample </summary>
        internal double PilotHitRate(Func<Vector3d, bool> referenceInside, int seed)
        {
            return (double)pilot_hit_count(referenceInside, seed) / PilotSamples;
        }

        // the counts of one stratum: samples, in both solids, in only the input's, in only the result's
        internal struct Counts
        {
            public int N, Both, OnlyIn, OnlyOut;
            public int Union => Both + OnlyIn + OnlyOut;
            public int OnlyOne => OnlyIn + OnlyOut;
            public int Input => Both + OnlyIn;
        }

        // draws n1 core and n2 rest points (in this order, from rnd) and classifies them; adds to the counts
        void sample(Random rnd, int n1, int n2, Func<Vector3d, bool> a, Func<Vector3d, bool> b, bool serial, ref Counts c1, ref Counts c2)
        {
            int n = n1 + n2;
            var pts = new Vector3d[n];
            for (int k = 0; k < n1; ++k) pts[k] = NextCore(rnd);
            for (int k = n1; k < n; ++k) pts[k] = NextRest(rnd);
            var cls = new byte[n];
            if (n > 0)
                gParallel.BlockStartEnd(0, n - 1, (start, end) => {
                    for (int k = start; k <= end; ++k)
                        cls[k] = (byte)((a(pts[k]) ? 1 : 0) | (b(pts[k]) ? 2 : 0));
                }, 256, serial);
            for (int k = 0; k < n; ++k) {
                if (k < n1) add(ref c1, cls[k]); else add(ref c2, cls[k]);
            }
        }

        static void add(ref Counts c, byte cls)
        {
            c.N++;
            if (cls == 3) c.Both++; else if (cls == 1) c.OnlyIn++; else if (cls == 2) c.OnlyOut++;
        }

        // the samples of each stratum for a total of n (the rest gets RestShare, the core the remainder; one stratum all if the other is empty)
        void split(int n, out int n1, out int n2)
        {
            if (!(restWeight > 0)) { n1 = n; n2 = 0; return; }
            if (!(coreWeight > 0)) { n1 = 0; n2 = n; return; }
            n2 = (int)Math.Round(n * RestShare);
            n1 = n - n2;
        }

        // the estimated volume of count k of stratum c (V k / n)
        static double vol(double V, int k, int n) { return n > 0 ? V * k / n : 0; }

        /// <summary> the volume IoU (missing, extra as MeshRepairMetrics.VolumeIoU); NaN if no sample is in the reference's solid </summary>
        internal double VolumeIoU(Func<Vector3d, bool> referenceInside, Func<Vector3d, bool> resultInside, out double missing, out double extra,
            int samples, int seed, bool serial, bool pilotAlreadyPassed = false)
        {
            missing = extra = 0;
            if (!pilotAlreadyPassed && pilot_hits(referenceInside, seed) == false)
                return double.NaN;
            var c1 = new Counts(); var c2 = new Counts();
            split(samples, out int n1, out int n2);
            sample(new Random(seed), n1, n2, referenceInside, resultInside, serial, ref c1, ref c2);
            double input = vol(coreWeight, c1.Input, c1.N) + vol(restWeight, c2.Input, c2.N);
            if (c1.Input + c2.Input == 0)
                return double.NaN;
            missing = (vol(coreWeight, c1.OnlyIn, c1.N) + vol(restWeight, c2.OnlyIn, c2.N)) / input;
            extra = (vol(coreWeight, c1.OnlyOut, c1.N) + vol(restWeight, c2.OnlyOut, c2.N)) / input;
            return iou(c1, c2);
        }

        double iou(Counts c1, Counts c2)
        {
            double both = vol(coreWeight, c1.Both, c1.N) + vol(restWeight, c2.Both, c2.N);
            double union = vol(coreWeight, c1.Union, c1.N) + vol(restWeight, c2.Union, c2.N);
            return union > 0 ? both / union : double.NaN;
        }

        /// <summary>
        /// MeshRepairMetrics.VolumeIoUAtLeast on the strata: rounds of samples (samples / 32, then doubling), each split between the strata as
        /// above; after each round the share p = 1 - IoU of the union in only one solid gets an interval from four Wilson intervals (per stratum
        /// the share a_s of its samples in the union and the share q_s of those in only one solid, each at BonferroniZ(z, 4), so that together
        /// they miss at most as often as one interval at z). p = (w1 a1 q1 + w2 a2 q2) / (w1 a1 + w2 a2) with w_s = V_s is monotone in each
        /// variable on its own (a weighted mean of q1 and q2, increasing in both; in a_s increasing or decreasing as q_s is above or below the
        /// other), so its bounds are at the 16 corners of the intervals. The answer is given as soon as they lie on one side of 1 - minIoU and
        /// a sample has been in the input's solid. iou is the estimate from the samples used; NaN (and true) if none was in the input's solid.
        /// </summary>
        internal bool VolumeIoUAtLeast(Func<Vector3d, bool> referenceInside, Func<Vector3d, bool> resultInside, double minIoU, out double iou_,
            int samples, int seed, double z, MeshRepairMetrics.VolumeCheckStats stats, bool pilotAlreadyPassed = false)
        {
            if (!pilotAlreadyPassed && pilot_hits(referenceInside, seed) == false) {
                iou_ = double.NaN;
                return true;
            }
            var rnd = new Random(seed);
            var c1 = new Counts(); var c2 = new Counts();
            int done = 0, round = Math.Max(1, samples / 32);
            double maxShare = 1 - minIoU, pLow = 0, pHigh = 1;
            double zEach = restWeight > 0 ? MeshRepairMetrics.BonferroniZ(z, 4) : z;
            while (done < samples) {
                int count = Math.Min(samples, done + round) - done;
                split(count, out int n1, out int n2);
                sample(rnd, n1, n2, referenceInside, resultInside, false, ref c1, ref c2);
                done += count;
                round = done;
                bool decidable = c1.Input + c2.Input > 0;
                if (decidable) {
                    if (restWeight > 0)
                        interval(c1, c2, zEach, out pLow, out pHigh);
                    else if (c1.Union > 0) {
                        MeshRepairMetrics.wilson(c1.OnlyOne, c1.Union, z, out pLow, out pHigh);
                        pLow = Math.Max(0, pLow); pHigh = Math.Min(1, pHigh);
                    }
                }
                if (done < samples && decidable && (pHigh < maxShare || pLow > maxShare))
                    break;
            }
            if (stats != null) {
                // (added to the region's samples of the first pass, which found no point in the input's solid)
                stats.Samples += done;
                stats.UnionSamples += c1.Union + c2.Union;
                stats.IoULow = 1 - pHigh;
                stats.IoUHigh = 1 - pLow;
            }
            if (c1.Input + c2.Input == 0) {
                iou_ = double.NaN;
                return true;
            }
            iou_ = iou(c1, c2);
            return iou_ >= minIoU;
        }

        // the interval of p = 1 - IoU (see VolumeIoUAtLeast)
        internal void interval(Counts c1, Counts c2, double zEach, out double pLow, out double pHigh)
        {
            stratum_intervals(c1, zEach, out double a1Lo, out double a1Hi, out double q1Lo, out double q1Hi);
            stratum_intervals(c2, zEach, out double a2Lo, out double a2Hi, out double q2Lo, out double q2Hi);
            pLow = double.MaxValue; pHigh = double.MinValue;
            foreach (double a1 in new[] { a1Lo, a1Hi })
                foreach (double a2 in new[] { a2Lo, a2Hi })
                    foreach (double q1 in new[] { q1Lo, q1Hi })
                        foreach (double q2 in new[] { q2Lo, q2Hi }) {
                            // (a stratum without samples yet has a in [0, 1] and q in [0, 1]: it widens the interval, as it should)
                            double w1 = coreWeight * a1, w2 = restWeight * a2;
                            if (!(w1 + w2 > 0)) { pLow = Math.Min(pLow, 0); pHigh = Math.Max(pHigh, 1); continue; }
                            double p = (w1 * q1 + w2 * q2) / (w1 + w2);
                            pLow = Math.Min(pLow, p);
                            pHigh = Math.Max(pHigh, p);
                        }
        }

        internal static void stratum_intervals(Counts c, double z, out double aLo, out double aHi, out double qLo, out double qHi)
        {
            aLo = 0; aHi = 1; qLo = 0; qHi = 1;
            if (c.N > 0) {
                MeshRepairMetrics.wilson(c.Union, c.N, z, out aLo, out aHi);
                aLo = Math.Max(0, aLo); aHi = Math.Min(1, aHi);
            }
            if (c.Union > 0) {
                MeshRepairMetrics.wilson(c.OnlyOne, c.Union, z, out qLo, out qHi);
                qLo = Math.Max(0, qLo); qHi = Math.Min(1, qHi);
            }
        }
    }

    /// <summary>
    /// Exact empty-rest certificate and conservative component-box cover for generalized winding solids (#2142 lever 2a;
    /// proof note in <c>docs/internal/design/VOLUME_EMPTY_REST_CERTIFICATE.md</c>).
    /// <para>
    /// Every winding-closed component (all edges interior manifold with opposite triangle traversal, <c>∂C = 0</c>) has
    /// exact winding number <c>0</c> outside its triangle AABB (halo radius <c>0</c>). Every open component <c>i</c> of
    /// upward-rounded area <c>A_i^hi</c> receives a conservative outward-rounded halo radius <c>R_i</c> certified by the
    /// nearest-box solid-angle bound: for every point <c>p</c> outside all padded open boxes <c>B_j^+</c>, letting
    /// <c>i = argmin_j d(p, box_j)</c>, triangle inequality gives <c>d(p, box_j) &gt;= max(R_j, d(box_i, box_j) / 2)</c>,
    /// and every <c>i</c> is verified in outward-rounded floating point (<see cref="ExactInterval"/>) to satisfy
    /// <c>sum_j A_j^hi / (4 pi_lo d_ij^2) &lt;= 0.40 &lt; 0.50</c>. Thus the rest of the scene box outside the returned
    /// boxes contains exact zero volume of both solids.
    /// </para>
    /// </summary>
    internal static class VolumeEmptyRestCertificate
    {
        static readonly double PiLo = ExactInterval.Down(Math.PI);
        static readonly double FourPiLo = ExactInterval.Down(4.0 * PiLo);
        static readonly double Sqrt2Up = ExactInterval.Up(Math.Sqrt(2.0));

        /// <summary> Certified solid-angle winding cap (&lt; 0.5, leaving a 0.10 margin for FastWindingNumber approximation). </summary>
        internal const double WindingCap = 0.4;
        const double UniversalTargetCap = 0.399;
        const double InitialSelfTarget = 0.35;
        const int MaxPairwiseOpen = 256;
        internal const int MaxCertifiedOpenComponents = 1024;
        internal const int MaxCertifiedBoxes = 4096;
        const int MaxPruneActiveScan = 64;

        internal static bool IsFiniteBox(AxisAlignedBox3d b)
        {
            return b.Min.IsFinite && b.Max.IsFinite
                && b.Min.x <= b.Max.x && b.Min.y <= b.Max.y && b.Min.z <= b.Max.z
                && b.Width >= 0.0 && !double.IsInfinity(b.Width)
                && b.Height >= 0.0 && !double.IsInfinity(b.Height)
                && b.Depth >= 0.0 && !double.IsInfinity(b.Depth);
        }

        internal static bool IsFinitePositiveBox(AxisAlignedBox3d b)
        {
            return b.Min.IsFinite && b.Max.IsFinite
                && b.Width > 0.0 && !double.IsInfinity(b.Width)
                && b.Height > 0.0 && !double.IsInfinity(b.Height)
                && b.Depth > 0.0 && !double.IsInfinity(b.Depth);
        }

        /// <summary>
        /// Builds a certified component-box cover of <paramref name="input"/> (and optional <paramref name="result"/>) clipped
        /// to <paramref name="clip"/>. Returns true iff every component of both meshes was certified with finite outward-rounded
        /// bounds so that the complement in <paramref name="clip"/> contains exact zero volume of both winding solids.
        /// Bails out early (returning false) if open components exceed <see cref="MaxCertifiedOpenComponents"/>, total boxes
        /// exceed <see cref="MaxCertifiedBoxes"/>, or a single clipped box already reaches <paramref name="maxSingleBoxVolume"/>.
        /// </summary>
        internal static bool TryBuild(DMesh3 input, DMesh3 result, AxisAlignedBox3d clip, out List<AxisAlignedBox3d> boxes, out int componentCount,
            double maxSingleBoxVolume = double.PositiveInfinity)
        {
            boxes = new List<AxisAlignedBox3d>();
            componentCount = 0;
            if (input == null || !IsFinitePositiveBox(clip))
                return false;
            if (!TryAddMesh(input, clip, boxes, ref componentCount, maxSingleBoxVolume))
                return false;
            if (result != null && result.TriangleCount > 0 && !TryAddMesh(result, clip, boxes, ref componentCount, maxSingleBoxVolume))
                return false;
            if (boxes.Count > MaxCertifiedBoxes)
                return false;
            if (boxes.Count > 1)
                boxes = PruneContained(boxes);
            return true;
        }

        static bool TryAddMesh(DMesh3 mesh, AxisAlignedBox3d clip, List<AxisAlignedBox3d> outBoxes, ref int componentCount, double maxSingleBoxVolume)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            componentCount += comps.Count;

            var openBoxes = new List<AxisAlignedBox3d>();
            var openAreasHi = new List<double>();

            foreach (var comp in comps.Components) {
                var box = AxisAlignedBox3d.Empty;
                foreach (int tid in comp.Indices) {
                    Index3i t = mesh.GetTriangle(tid);
                    Vector3d v0 = mesh.GetVertex(t.a), v1 = mesh.GetVertex(t.b), v2 = mesh.GetVertex(t.c);
                    if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite)
                        return false;
                    box.Contain(v0);
                    box.Contain(v1);
                    box.Contain(v2);
                }
                if (!IsFiniteBox(box))
                    return false;

                if (IsWindingClosedComponent(mesh, comp.Indices)) {
                    AxisAlignedBox3d clipped = box.Intersect(clip);
                    if (IsFinitePositiveBox(clipped)) {
                        if (clipped.Volume >= maxSingleBoxVolume || outBoxes.Count + openBoxes.Count >= MaxCertifiedBoxes)
                            return false;
                        outBoxes.Add(clipped);
                    }
                    continue;
                }

                // Cap open components before area/Stokes/halo work so large triangle soups bail out in O(MaxCertifiedOpenComponents).
                if (openBoxes.Count >= MaxCertifiedOpenComponents)
                    return false;

                double areaHi = 0.0;
                foreach (int tid in comp.Indices) {
                    double ta = TriangleAreaUpper(mesh, tid);
                    if (!(ta >= 0.0) || double.IsInfinity(ta))
                        return false;
                    if (ta > 0.0)
                        areaHi = ExactInterval.Up(areaHi + ta);
                    if (double.IsInfinity(areaHi))
                        return false;
                }
                if (!(areaHi > 0.0))
                    continue;       // zero-area degenerate triangles contribute 0 solid angle everywhere

                // Stokes / boundary-cap bound: for any open component C with boundary 1-chain ∂C, the cone
                // C̃ = q * (-∂C) from apex q ∈ box(∂C) ⊆ box(C) satisfies ∂(C + C̃) = 0, so outside box(C),
                // w_C(p) = -w_{C̃}(p) and |w_C(p)| <= Area(C̃) / (4π d(p, box(∂C))^2). When Area(C̃) < Area(C)
                // (e.g. a closed shell with a small hole), keep tight box(C) and only pad box(∂C) by Area(C̃).
                if (TryBoundaryCapUpper(mesh, comp.Indices, out AxisAlignedBox3d bdyBox, out double capAreaHi) && capAreaHi < areaHi) {
                    AxisAlignedBox3d clippedBox = box.Intersect(clip);
                    if (IsFinitePositiveBox(clippedBox)) {
                        if (clippedBox.Volume >= maxSingleBoxVolume || outBoxes.Count + openBoxes.Count >= MaxCertifiedBoxes)
                            return false;
                        outBoxes.Add(clippedBox);
                    }
                    if (capAreaHi > 0.0) {
                        if (openBoxes.Count >= MaxCertifiedOpenComponents || outBoxes.Count + openBoxes.Count >= MaxCertifiedBoxes)
                            return false;
                        openBoxes.Add(bdyBox);
                        openAreasHi.Add(capAreaHi);
                    }
                    continue;
                }

                if (outBoxes.Count + openBoxes.Count >= MaxCertifiedBoxes)
                    return false;
                openBoxes.Add(box);
                openAreasHi.Add(areaHi);
            }

            if (openBoxes.Count == 0)
                return true;

            if (!TryComputeCertifiedHalos(openBoxes, openAreasHi, out double[] radii))
                return false;

            for (int i = 0; i < openBoxes.Count; ++i) {
                AxisAlignedBox3d b = openBoxes[i];
                double r = radii[i];
                if (!(r > 0.0) || double.IsInfinity(r))
                    return false;
                var padded = new AxisAlignedBox3d(
                    ExactInterval.Down(b.Min.x - r), ExactInterval.Down(b.Min.y - r), ExactInterval.Down(b.Min.z - r),
                    ExactInterval.Up(b.Max.x + r), ExactInterval.Up(b.Max.y + r), ExactInterval.Up(b.Max.z + r));
                if (!IsFiniteBox(padded))
                    return false;
                AxisAlignedBox3d clipped = padded.Intersect(clip);
                if (IsFinitePositiveBox(clipped)) {
                    if (clipped.Volume >= maxSingleBoxVolume || outBoxes.Count >= MaxCertifiedBoxes)
                        return false;
                    outBoxes.Add(clipped);
                }
            }
            return true;
        }

        // Sufficient O(|T_c|) check for ∂C = 0: every edge of the component has two incident triangles in C
        // traversing the edge in opposite directions. Any boundary or inconsistently oriented edge falls back to open.
        static bool IsWindingClosedComponent(DMesh3 mesh, int[] tris)
        {
            if (tris.Length < 4)
                return false;
            for (int i = 0; i < tris.Length; ++i) {
                Index3i te = mesh.GetTriEdges(tris[i]);
                for (int e = 0; e < 3; ++e) {
                    int eid = te[e];
                    Index2i et = mesh.GetEdgeT(eid);
                    if (et.b == DMesh3.InvalidID)
                        return false;
                    // Check each interior edge once (when visiting its lower-id triangle).
                    if (et.a != tris[i])
                        continue;
                    Index2i ev = mesh.GetEdgeV(eid);
                    Index3i ta = mesh.GetTriangle(et.a), tb = mesh.GetTriangle(et.b);
                    if (EdgeForward(ta, ev.a, ev.b) == EdgeForward(tb, ev.a, ev.b))
                        return false;
                }
            }
            return true;
        }

        static bool EdgeForward(Index3i tri, int a, int b)
        {
            return (tri.a == a && tri.b == b) || (tri.b == a && tri.c == b) || (tri.c == a && tri.a == b);
        }

        // Outward-rounded upper bound on the exact area of triangle (v0, v1, v2) using ExactInterval.
        static double TriangleAreaUpper(Vector3d v0, Vector3d v1, Vector3d v2)
        {
            if (v0 == v1 || v1 == v2 || v2 == v0)
                return 0.0;
            ExactInterval ex = ExactInterval.Of(v1.x) - ExactInterval.Of(v0.x);
            ExactInterval ey = ExactInterval.Of(v1.y) - ExactInterval.Of(v0.y);
            ExactInterval ez = ExactInterval.Of(v1.z) - ExactInterval.Of(v0.z);
            ExactInterval fx = ExactInterval.Of(v2.x) - ExactInterval.Of(v0.x);
            ExactInterval fy = ExactInterval.Of(v2.y) - ExactInterval.Of(v0.y);
            ExactInterval fz = ExactInterval.Of(v2.z) - ExactInterval.Of(v0.z);
            ExactInterval cx = ey * fz - ez * fy;
            ExactInterval cy = ez * fx - ex * fz;
            ExactInterval cz = ex * fy - ey * fx;
            double sqHi = (cx * cx + cy * cy + cz * cz).Hi;
            if (!(sqHi >= 0.0) || double.IsInfinity(sqHi))
                return double.PositiveInfinity;
            if (sqHi == 0.0)
                return 0.0;
            double lenHi = ExactInterval.Up(Math.Sqrt(sqHi));
            return ExactInterval.Up(0.5 * lenHi);
        }

        static double TriangleAreaUpper(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            return TriangleAreaUpper(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
        }

        // Computes an outward-rounded upper bound on the area of the cone cap C̃ = q * (-∂C) closing the net
        // boundary 1-chain ∂C of component tris, with apex q = 0.5*min + 0.5*max ∈ bdyBox ⊆ box(C).
        static bool TryBoundaryCapUpper(DMesh3 mesh, int[] tris, out AxisAlignedBox3d bdyBox, out double capAreaHi)
        {
            bdyBox = AxisAlignedBox3d.Empty;
            capAreaHi = double.PositiveInfinity;
            var netEdges = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = mesh.GetTriangle(tris[i]);
                AddDirectedEdge(netEdges, t.a, t.b);
                AddDirectedEdge(netEdges, t.b, t.c);
                AddDirectedEdge(netEdges, t.c, t.a);
            }

            var bdyEdges = new List<long>();
            foreach (var kv in netEdges) {
                if (kv.Value != 0)
                    bdyEdges.Add(kv.Key);
            }
            if (bdyEdges.Count == 0) {
                capAreaHi = 0.0;
                return true;
            }

            bdyEdges.Sort();
            for (int i = 0; i < bdyEdges.Count; ++i) {
                long key = bdyEdges[i];
                int lo = (int)(key >> 32), hi = (int)(key & 0xFFFFFFFF);
                bdyBox.Contain(mesh.GetVertex(lo));
                bdyBox.Contain(mesh.GetVertex(hi));
            }
            if (!IsFiniteBox(bdyBox))
                return false;

            // 0.5*Min + 0.5*Max never overflows and scales bit-exact under 2^k in the normal range;
            // clamping to [Min, Max] is a no-op for normals and preserves q ∈ bdyBox even for subnormals.
            var q = new Vector3d(
                SafeMidpoint(bdyBox.Min.x, bdyBox.Max.x),
                SafeMidpoint(bdyBox.Min.y, bdyBox.Max.y),
                SafeMidpoint(bdyBox.Min.z, bdyBox.Max.z));
            if (!q.IsFinite)
                return false;

            double sumHi = 0.0;
            for (int i = 0; i < bdyEdges.Count; ++i) {
                long key = bdyEdges[i];
                int lo = (int)(key >> 32), hi = (int)(key & 0xFFFFFFFF);
                long mult = Math.Abs((long)netEdges[key]);
                double ta = TriangleAreaUpper(q, mesh.GetVertex(lo), mesh.GetVertex(hi));
                if (!(ta >= 0.0) || double.IsInfinity(ta))
                    return false;
                if (ta > 0.0) {
                    double term = mult == 1 ? ta : ExactInterval.Up(mult * ta);
                    if (double.IsInfinity(term))
                        return false;
                    sumHi = ExactInterval.Up(sumHi + term);
                    if (double.IsInfinity(sumHi))
                        return false;
                }
            }
            capAreaHi = sumHi;
            return true;
        }

        static double SafeMidpoint(double lo, double hi)
        {
            double m = 0.5 * lo + 0.5 * hi;
            if (m < lo) return lo;
            if (m > hi) return hi;
            return m;
        }

        static void AddDirectedEdge(Dictionary<long, int> netEdges, int u, int v)
        {
            if (u == v) return;
            bool fwd = u < v;
            long key = fwd ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);
            netEdges[key] = (netEdges.TryGetValue(key, out int cur) ? cur : 0) + (fwd ? 1 : -1);
        }

        static double AxisGapLower(double aMin, double aMax, double bMin, double bMax)
        {
            if (aMax < bMin) {
                double g = ExactInterval.Down(bMin - aMax);
                return g > 0.0 ? g : 0.0;
            }
            if (bMax < aMin) {
                double g = ExactInterval.Down(aMin - bMax);
                return g > 0.0 ? g : 0.0;
            }
            return 0.0;
        }

        // Conservative lower bound on the squared Euclidean distance between two closed boxes.
        internal static double BoxDistSqLower(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            double gx = AxisGapLower(a.Min.x, a.Max.x, b.Min.x, b.Max.x);
            double gy = AxisGapLower(a.Min.y, a.Max.y, b.Min.y, b.Max.y);
            double gz = AxisGapLower(a.Min.z, a.Max.z, b.Min.z, b.Max.z);
            double sx = gx > 0.0 ? Math.Max(0.0, ExactInterval.Down(gx * gx)) : 0.0;
            double sy = gy > 0.0 ? Math.Max(0.0, ExactInterval.Down(gy * gy)) : 0.0;
            double sz = gz > 0.0 ? Math.Max(0.0, ExactInterval.Down(gz * gz)) : 0.0;
            double sxy = (sx > 0.0 && sy > 0.0) ? Math.Max(0.0, ExactInterval.Down(sx + sy)) : (sx + sy);
            return (sxy > 0.0 && sz > 0.0) ? Math.Max(0.0, ExactInterval.Down(sxy + sz)) : (sxy + sz);
        }

        static double CertifiedRadius(double areaHi, double tauLo)
        {
            if (!(areaHi > 0.0) || !(tauLo > 0.0))
                return double.PositiveInfinity;
            double denomLo = ExactInterval.Down(FourPiLo * tauLo);
            if (!(denomLo > 0.0))
                return double.PositiveInfinity;
            double r2Hi = ExactInterval.Up(areaHi / denomLo);
            if (!(r2Hi > 0.0) || double.IsInfinity(r2Hi))
                return double.PositiveInfinity;
            return ExactInterval.Up(Math.Sqrt(r2Hi));
        }

        // Computes conservative halo radii radii[0..k-1] for k open components and verifies in outward-rounded
        // floating point that for every nearest-box case i, the solid-angle upper bound U_i <= WindingCap (0.40).
        static bool TryComputeCertifiedHalos(List<AxisAlignedBox3d> boxes, List<double> areasHi, out double[] radii)
        {
            int k = boxes.Count;
            radii = new double[k];
            double tauUniv = ExactInterval.Down(UniversalTargetCap / k);
            var rUniv = new double[k];
            for (int i = 0; i < k; ++i) {
                double ru = CertifiedRadius(areasHi[i], tauUniv);
                if (!(ru > 0.0) || double.IsInfinity(ru))
                    return false;
                rUniv[i] = ru;
            }

            if (k == 1) {
                radii[0] = rUniv[0];
                double r2Lo = ExactInterval.Down(radii[0] * radii[0]);
                double denomLo = ExactInterval.Down(FourPiLo * r2Lo);
                if (!(denomLo > 0.0))
                    return false;
                return ExactInterval.Up(areasHi[0] / denomLo) <= WindingCap;
            }

            if (k > MaxPairwiseOpen) {
                double total = 0.0;
                for (int i = 0; i < k; ++i) {
                    radii[i] = rUniv[i];
                    double r2Lo = ExactInterval.Down(radii[i] * radii[i]);
                    double denomLo = ExactInterval.Down(FourPiLo * r2Lo);
                    if (!(denomLo > 0.0))
                        return false;
                    double term = ExactInterval.Up(areasHi[i] / denomLo);
                    total = ExactInterval.Up(total + term);
                    if (!(total <= WindingCap))
                        return false;
                }
                return true;
            }

            // Pairwise nearest-box refinement: start at a single-component halo (tau = 0.35) and only grow
            // components whose nearest-box solid-angle sum exceeds 0.40 (capped at the guaranteed universal radius).
            for (int i = 0; i < k; ++i) {
                double r0 = CertifiedRadius(areasHi[i], InitialSelfTarget);
                radii[i] = r0 < rUniv[i] ? r0 : rUniv[i];
            }

            var halfD2Lo = new double[k * k];
            for (int i = 0; i < k; ++i) {
                for (int j = i + 1; j < k; ++j) {
                    double hd2 = Math.Max(0.0, ExactInterval.Down(0.25 * BoxDistSqLower(boxes[i], boxes[j])));
                    halfD2Lo[i * k + j] = hd2;
                    halfD2Lo[j * k + i] = hd2;
                }
            }

            var r2LoArr = new double[k];
            var grow = new bool[k];
            for (int iter = 0; iter < 16; ++iter) {
                for (int i = 0; i < k; ++i)
                    r2LoArr[i] = ExactInterval.Down(radii[i] * radii[i]);

                bool allOk = true;
                Array.Clear(grow, 0, k);
                for (int i = 0; i < k; ++i) {
                    double denomI = ExactInterval.Down(FourPiLo * r2LoArr[i]);
                    if (!(denomI > 0.0))
                        return false;
                    double sum = ExactInterval.Up(areasHi[i] / denomI);
                    int row = i * k;
                    for (int j = 0; j < k; ++j) {
                        if (j == i) continue;
                        double d2Lo = r2LoArr[j] >= halfD2Lo[row + j] ? r2LoArr[j] : halfD2Lo[row + j];
                        double denomJ = ExactInterval.Down(FourPiLo * d2Lo);
                        if (!(denomJ > 0.0))
                            return false;
                        sum = ExactInterval.Up(sum + ExactInterval.Up(areasHi[j] / denomJ));
                    }
                    if (!(sum <= WindingCap)) {
                        allOk = false;
                        grow[i] = true;
                        for (int j = 0; j < k; ++j) {
                            if (j != i && r2LoArr[j] >= halfD2Lo[row + j])
                                grow[j] = true;
                        }
                    }
                }
                if (allOk)
                    return true;

                bool changed = false;
                for (int i = 0; i < k; ++i) {
                    if (!grow[i] || radii[i] >= rUniv[i]) continue;
                    double next = ExactInterval.Up(radii[i] * Sqrt2Up);
                    if (!(next < rUniv[i])) next = rUniv[i];
                    if (next > radii[i]) {
                        radii[i] = next;
                        changed = true;
                    }
                }
                if (!changed)
                    break;
            }

            // Final fallback: universal radii with explicit outward-rounded verification.
            double checkSum = 0.0;
            for (int i = 0; i < k; ++i) {
                radii[i] = rUniv[i];
                double r2Lo = ExactInterval.Down(radii[i] * radii[i]);
                double denomLo = ExactInterval.Down(FourPiLo * r2Lo);
                if (!(denomLo > 0.0))
                    return false;
                checkSum = ExactInterval.Up(checkSum + ExactInterval.Up(areasHi[i] / denomLo));
                if (!(checkSum <= WindingCap))
                    return false;
            }
            return true;
        }

        // Bounded sweep-line pruning removing boxes contained in another box (including exact duplicates):
        // O(C log C + C * min(k_x, MaxPruneActiveScan)) strictly bounded, never O(C^2) even when all boxes share X-extent.
        // Lexicographic order ensures exact duplicates are adjacent and any box B containing A appears before A; original order is restored afterward.
        static List<AxisAlignedBox3d> PruneContained(List<AxisAlignedBox3d> boxes)
        {
            int n = boxes.Count;
            int[] order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            Array.Sort(order, (i, j) => {
                AxisAlignedBox3d a = boxes[i], b = boxes[j];
                int c = a.Min.x.CompareTo(b.Min.x); if (c != 0) return c;
                c = b.Max.x.CompareTo(a.Max.x); if (c != 0) return c;
                c = a.Min.y.CompareTo(b.Min.y); if (c != 0) return c;
                c = b.Max.y.CompareTo(a.Max.y); if (c != 0) return c;
                c = a.Min.z.CompareTo(b.Min.z); if (c != 0) return c;
                c = b.Max.z.CompareTo(a.Max.z); if (c != 0) return c;
                return i.CompareTo(j);
            });

            var active = new List<int>();
            var keptIndices = new List<int>(n);
            for (int idx = 0; idx < n; ++idx) {
                int i = order[idx];
                AxisAlignedBox3d bi = boxes[i];
                // Exact duplicates are adjacent in lexicographic order; drop them in O(1) even when active is large.
                if (idx > 0 && boxes[order[idx - 1]].Contains(bi))
                    continue;
                active.RemoveAll(j => boxes[j].Max.x < bi.Min.x);
                bool contained = false;
                int scanLimit = active.Count < MaxPruneActiveScan ? active.Count : MaxPruneActiveScan;
                for (int a = 0; a < scanLimit; ++a) {
                    if (boxes[active[a]].Contains(bi)) {
                        contained = true;
                        break;
                    }
                }
                if (!contained) {
                    if (active.Count < MaxPruneActiveScan)
                        active.Add(i);
                    keptIndices.Add(i);
                }
            }
            keptIndices.Sort();
            var kept = new List<AxisAlignedBox3d>(keptIndices.Count);
            for (int i = 0; i < keptIndices.Count; ++i)
                kept.Add(boxes[keptIndices[i]]);
            return kept;
        }
    }
}
