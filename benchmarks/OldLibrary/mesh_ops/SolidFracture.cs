using System;
using System.Linq;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Threading;
using gs;

namespace g3
{
    /// <summary>Result code of <see cref="SolidFracture.Compute"/>.</summary>
    public enum SolidFractureStatus
    {
        /// <summary>Compute() was not called yet.</summary>
        NotComputed = 0,
        /// <summary>The pieces are set.</summary>
        Success,
        /// <summary>No solid, no seeds, a non-finite or repeated seed, or a non-finite vertex (see Error).</summary>
        InvalidInput,
        /// <summary>The solid is not closed in the winding number sense.</summary>
        OpenInput,
        /// <summary>The exact partition refused the input or the rounded result is not clean (see Error); there are no pieces.</summary>
        PartitionFailed,
        /// <summary>Cancellation was cancelled.</summary>
        Cancelled
    }

    /// <summary>
    /// Breaks a closed solid into irregular pieces that fit back together. Every seed gets the part of the solid that is
    /// nearer to it than to any other seed (its Voronoi cell). The cells are built from the Delaunay tetrahedralization of
    /// the seeds, every face once for both of its cells, and the solid is split along them by <see cref="ExactMeshPartition"/>.
    /// So the pieces do not overlap, leave no gap, and two neighbouring pieces have the same triangles on their common
    /// surface, bit for bit. A cell that cuts the solid in several parts gives several pieces.
    /// </summary>
    public sealed partial class SolidFracture
    {
        /// <summary>One piece.</summary>
        public sealed class Piece
        {
            /// <summary>The piece as a closed mesh with outward normals. Triangle groups: see <see cref="InteriorGroup"/>.</summary>
            public DMesh3 Mesh { get; internal set; }
            /// <summary>Index of the seed whose cell holds most of the piece's volume (the lowest one of equals).</summary>
            public int SeedIndex { get; internal set; }
            /// <summary>Volume of the piece.</summary>
            public double Volume { get; internal set; }
        }

        /// <summary>Two pieces with a common surface.</summary>
        public readonly struct Contact
        {
            /// <summary>Index into <see cref="Pieces"/>, the smaller one.</summary>
            public readonly int PieceA;
            /// <summary>Index into <see cref="Pieces"/>.</summary>
            public readonly int PieceB;
            /// <summary>Area of the common surface.</summary>
            public readonly double Area;
            internal Contact(int a, int b, double area) { PieceA = a; PieceB = b; Area = area; }
        }

        /// <summary>The solid (not modified).</summary>
        public DMesh3 Solid { get; }

        /// <summary>
        /// The seeds. Seeds may lie outside the solid, up to 1e6 times the solid's diagonal from its centre: a cell
        /// vertex is rounded to double, so its error grows with its distance.
        /// </summary>
        public IReadOnlyList<Vector3d> Seeds { get; }

        /// <summary>
        /// A piece with less than this fraction of the mean piece volume (solid volume / seed count) is joined with the
        /// neighbour it shares the largest area with, so that the result has no crumbs. 0 keeps every piece. Default 0.01.
        /// </summary>
        public double MinPieceFraction = 0.01;

        /// <summary>
        /// How far the break faces leave the flat faces between the cells, as a fraction of the solid's diagonal (mostly less
        /// than twice this, never more than 3.5 times). 0, the default, keeps them flat. After the cut, the break faces are
        /// split into triangles with edges of at most a sixth of <see cref="RoughnessSize"/> and moved by a noise that depends
        /// only on the position, so both pieces at a face still have the same triangles. Vertices on the solid's surface only
        /// move within a flat part of it with one triangle group, so the surface and the borders of its groups stay where they
        /// were, and no vertex moves farther than half its distance from the surface. Where rough faces would cross each other
        /// they stay flatter.
        /// </summary>
        public double Roughness = 0;

        /// <summary>The size of the bumps of rough break faces, as a fraction of the solid's diagonal. Default 0.2.</summary>
        public double RoughnessSize = 0.2;

        /// <summary>Picks the noise of rough break faces.</summary>
        public int RoughnessSeed = 0;

        /// <summary>
        /// Triangle group of the new (inner) surfaces, for a second material. Triangles on the solid's surface keep the
        /// group of the solid's triangle (0 if the solid has no groups). Default -1: one above the largest group of the
        /// solid, or 1. <see cref="InteriorGroup"/> is the group that was used.
        /// </summary>
        public int InteriorGroupID = -1;

        /// <summary>The triangle group of the inner surfaces in the last Success result.</summary>
        public int InteriorGroup { get; private set; } = -1;

        /// <summary>
        /// solid parts that Solid stores with both sides of every triangle (files made for renderers have them, #3729) cancel to nothing in the winding number. true (default): the operation uses a copy
        /// with the side that faces out of each such part, as SolidBooleanPipeline.DoubledPartsMode does. false: the mesh as given
        /// </summary>
        public bool ReadOneSide = true;

        /// <summary>Cancels Compute().</summary>
        public CancellationToken Cancellation;

        /// <summary>Result code of the last Compute().</summary>
        public SolidFractureStatus Status { get; private set; }

        /// <summary>
        /// True if the last result was computed with every seed moved by up to 1e-7 of the solid's diagonal along each axis. That is done
        /// when the cells of the seeds as given give pieces that are not clean, eg where a cut only touches a cavity. Seeds close
        /// to each other for their distance from the solid move less, and all cells are shifted together by up to 1e-7 of the
        /// diagonal, so that no cut lands in another place. The moves are the same on every platform.
        /// </summary>
        public bool SeedsMoved { get; private set; }

        /// <summary> the parts of Solid that are stored with both sides, or null if there are none. With UnclearSides look at the result: a solid may be missing in it; with NestedParts a hollow space may be filled </summary>
        public SolidBooleanDoubledInput DoubledInput { get; private set; }

        /// <summary>What went wrong, or null.</summary>
        public string Error { get; private set; }

        /// <summary>The pieces, ordered by seed index; empty unless Status is Success.</summary>
        public IReadOnlyList<Piece> Pieces { get; private set; } = new Piece[0];

        /// <summary>The pairs of pieces that touch in a surface, ordered by piece indices.</summary>
        public IReadOnlyList<Contact> Contacts { get; private set; } = new Contact[0];

        /// <summary>Creates the operation; call <see cref="Compute"/>.</summary>
        public SolidFracture(DMesh3 solid, IReadOnlyList<Vector3d> seeds)
        {
            Solid = solid;
            Seeds = seeds;
        }

        /// <summary>
        /// <paramref name="count"/> seeds spread evenly inside the solid, the same on every platform for the same arguments.
        /// Returns fewer if the solid fills so little of its bounding box that 1000 tries per seed do not find enough.
        /// </summary>
        public static List<Vector3d> RandomSeeds(DMesh3 solid, int count, int randomSeed)
        {
            if (solid == null)
                throw new ArgumentNullException(nameof(solid));
            AxisAlignedBox3d box = triangle_bounds(solid);
            var rng = new SplitMix((ulong)randomSeed);
            return sample(solid, count, () => new Vector3d(
                box.Min.x + rng.NextDouble() * box.Width,
                box.Min.y + rng.NextDouble() * box.Height,
                box.Min.z + rng.NextDouble() * box.Depth));
        }

        /// <summary>
        /// <paramref name="count"/> seeds inside the solid, dense near <paramref name="impact"/> and sparse away from it, so
        /// that the pieces are small where the solid was hit. <paramref name="radius"/> is the largest distance of a seed
        /// from the impact point. The same on every platform for the same arguments.
        /// </summary>
        public static List<Vector3d> ImpactSeeds(DMesh3 solid, Vector3d impact, double radius, int count, int randomSeed)
        {
            if (solid == null)
                throw new ArgumentNullException(nameof(solid));
            var rng = new SplitMix((ulong)randomSeed);
            return sample(solid, count, () => {
                Vector3d d;
                double len2;
                do {
                    d = new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1);
                    len2 = d.LengthSquared;
                } while (len2 > 1 || len2 < 1e-6);
                double u = rng.NextDouble();
                return impact + d * (radius * u * u / Math.Sqrt(len2));
            });
        }

        // the bounds of the triangles: vertices that no triangle uses change nothing
        static AxisAlignedBox3d triangle_bounds(DMesh3 mesh)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                box.Contain(mesh.GetVertex(t.a));
                box.Contain(mesh.GetVertex(t.b));
                box.Contain(mesh.GetVertex(t.c));
            }
            return box;
        }

        static List<Vector3d> sample(DMesh3 solid, int count, Func<Vector3d> next)
        {
            var result = new List<Vector3d>(Math.Max(0, count));
            if (count <= 0 || solid.TriangleCount == 0)
                return result;
            var tree = new DMeshAABBTree3(new DoubledPartsReading(solid, true).Mesh, true);
            for (long tries = 0; tries < 1000L * count && result.Count < count; ++tries) {
                Vector3d p = next();
                if (tree.WindingNumber(p) > 0.5)
                    result.Add(p);
            }
            return result;
        }

        struct SplitMix
        {
            ulong state;
            public SplitMix(ulong seed) { state = seed; }
            public double NextDouble()
            {
                ulong z = state += 0x9E3779B97F4A7C15UL;
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                return ((z ^ (z >> 31)) >> 11) * (1.0 / (1UL << 53));
            }
        }

        // a closed triangle soup with shared vertex indices, during the assembly of the pieces
        sealed class Soup
        {
            public List<Vector3d> V = new List<Vector3d>();
            public List<Index3i> T = new List<Index3i>();
            public List<int> G = new List<int>();
            public int Seed;
            public SortedDictionary<int, double> SeedVolumes = new SortedDictionary<int, double>();
            public double Volume;
        }

        /// <summary>Computes the pieces. Returns true if Status is Success.</summary>
        public bool Compute()
        {
            var reading = new DoubledPartsReading(Solid, ReadOneSide);
            read = reading.Mesh;
            DoubledInput = reading.Doubled;
            try {
                return computeAsRead();
            } finally {
                read = null;
            }
        }

        DMesh3 read;        // (Solid, or the copy with one side of its doubled parts)

        bool computeAsRead()
        {
            SeedsMoved = false;
            JoinedAsGiven = false;
            bool done = compute(0, false);
            JoinedAsGiven = Joined;
            if (done)
                return true;
            // moved seeds keep their cells; if that fails and the seeds as given were joined, the moved ones are joined too,
            // at their corners within 1e-9 of an edge
            for (int k = 0; k < (JoinedAsGiven ? 4 : 2) && Status == SolidFractureStatus.PartitionFailed; ++k) {
                SeedsMoved = true;
                if (compute(1 + k % 2, k >= 2))
                    return true;
            }
            return false;
        }

        /// <summary>The last attempt of the last Compute() joined cell corners that lie on other cell edges to them before the split.</summary>
        internal bool Joined { get; private set; }

        /// <summary>The first attempt of the last Compute(), with the seeds as given, joined cell corners.</summary>
        internal bool JoinedAsGiven { get; private set; }

        bool compute(int attempt, bool join)
        {
            Joined = join;
            Status = SolidFractureStatus.NotComputed;
            Error = null;
            Pieces = new Piece[0];
            Contacts = new Contact[0];
            InteriorGroup = -1;

            if (Solid == null || Solid.TriangleCount == 0)
                return fail(SolidFractureStatus.InvalidInput, "the solid is null or empty");
            if (Seeds == null || Seeds.Count == 0)
                return fail(SolidFractureStatus.InvalidInput, "there are no seeds");
            if (!(MinPieceFraction >= 0) || double.IsInfinity(MinPieceFraction))
                return fail(SolidFractureStatus.InvalidInput, "MinPieceFraction must be finite and >= 0");
            if (!(Roughness >= 0 && Roughness <= 1) || !(RoughnessSize >= 0.01 && RoughnessSize <= 100))
                return fail(SolidFractureStatus.InvalidInput, "Roughness must be in [0, 1] and RoughnessSize in [0.01, 100]");
            // without the vertices that no triangle uses (triangle ids stay)
            DMesh3 solid = read;
            foreach (int vid in read.VertexIndices()) {
                if (read.GetVtxTriangleCount(vid) == 0) {
                    if (solid == read)
                        solid = new DMesh3(read);
                    solid.RemoveVertex(vid);
                }
            }
            foreach (int vid in solid.VertexIndices()) {
                if (!solid.GetVertex(vid).IsFinite)
                    return fail(SolidFractureStatus.InvalidInput, "the solid has a non-finite vertex");
            }
            AxisAlignedBox3d solidBox = triangle_bounds(solid);
            AxisAlignedBox3d allBox = solidBox;
            foreach (Vector3d seed in Seeds) {
                if (!seed.IsFinite)
                    return fail(SolidFractureStatus.InvalidInput, "a seed is not finite");
                if (seed.Distance(solidBox.Center) > 1e6 * solidBox.DiagonalLength)
                    return fail(SolidFractureStatus.InvalidInput, "a seed is farther from the solid than 1e6 times its diagonal");
                allBox.Contain(seed);
            }
            if (!(solidBox.MaxDim > 0))
                return fail(SolidFractureStatus.InvalidInput, "the solid has no extent");
            if (!(largest_coordinate(allBox) < 1e100))
                return fail(SolidFractureStatus.InvalidInput, "a coordinate is beyond 1e100");

            Vector3d cellShift = Vector3d.Zero;
            List<DMesh3> cells;
            List<int> cellSeed;
            IReadOnlyList<Vector3d> seeds = Seeds;
            if (attempt > 0) {
                var rng = new SplitMix((ulong)attempt);
                double reach = 1e-7 * solidBox.DiagonalLength;
                // moving two seeds by m moves the cut between them by about m * (their distance from the solid) / (their
                // distance from each other). Where that factor is large the seeds move less, and all cells are shifted together.
                // Nearly repeated seeds hold back only themselves: holding back every seed for them left all cells as
                // degenerate as before (#3586)
                double factor = 1;
                var own = new double[Seeds.Count];
                for (int i = 0; i < own.Length; ++i)
                    own[i] = 1;
                bool shifted = false;
                for (int i = 0; i < Seeds.Count; ++i) {
                    double fromSolid = Seeds[i].Distance(solidBox.Center) + solidBox.DiagonalLength;
                    for (int j = 0; j < i; ++j) {
                        double f = 20 * Seeds[i].Distance(Seeds[j]) / (fromSolid + Seeds[j].Distance(solidBox.Center));
                        if (f < 1)
                            shifted = true;
                        if (f < 1e-3) {
                            own[i] = Math.Min(own[i], f);
                            own[j] = Math.Min(own[j], f);
                        } else {
                            factor = Math.Min(factor, f);
                        }
                    }
                }
                if (shifted)
                    cellShift = reach * new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1);
                var moved = new Vector3d[Seeds.Count];
                for (int i = 0; i < moved.Length; ++i) {
                    var d = new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1);
                    moved[i] = Seeds[i] + reach * Math.Min(factor, own[i]) * d;
                    allBox.Contain(moved[i]);
                }
                seeds = moved;
            }
            if (!build_cells(attempt == 0, seeds, cellShift, solidBox, allBox, out cells, out cellSeed))
                return false;
            if (Cancellation.IsCancellationRequested)
                return fail(SolidFractureStatus.Cancelled, "cancelled");

            int n = cells.Count;
            var inputs = new List<DMesh3>(n + 1) { solid };
            inputs.AddRange(cells);
            var partition = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                // the cell surfaces cancel, so inside the solid the cell windings add up to 1 and one of them is positive;
                // material n + 1 would be a gap and is checked below
                MaterialOf = w => {
                    if (w[0] < 0)
                        return w.Length + 1;   // inside an inside-out part
                    if (w[0] == 0)
                        return 0;
                    for (int i = 1; i < w.Length; ++i) {
                        if (w[i] > 0)
                            return i;
                    }
                    return w.Length;
                },
                StrictRounding = true,
                TrackFaceProvenance = true,
                Cancellation = Cancellation
            };
            if (!partition.Compute()) {
                SolidFractureStatus status = partition.Status == PartitionStatus.OpenInput ? SolidFractureStatus.OpenInput
                    : partition.Status == PartitionStatus.Cancelled ? SolidFractureStatus.Cancelled
                    : SolidFractureStatus.PartitionFailed;
                return fail(status, partition.Error);
            }
            if (Array.IndexOf(partition.MaterialIds, n + 2) >= 0)
                return fail(SolidFractureStatus.InvalidInput, "the solid has inside-out parts");
            if (Array.IndexOf(partition.MaterialIds, n + 1) >= 0)
                return fail(SolidFractureStatus.PartitionFailed, "a part of the solid is in no cell");

            int interior = InteriorGroupID;
            if (interior < 0) {
                interior = 1;
                if (solid.HasTriangleGroups) {
                    foreach (int tid in solid.TriangleIndices()) {
                        int g = solid.GetTriangleGroup(tid);
                        if (g == int.MaxValue)
                            return fail(SolidFractureStatus.InvalidInput, "no triangle group is left for the inner surfaces; set InteriorGroupID");
                        interior = Math.Max(interior, g + 1);
                    }
                }
            }

            var soups = new List<Soup>();
            foreach (int material in partition.MaterialIds) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                add_parts(partition, material, cellSeed[material - 1], interior, soups);
            }

            if (soups.Count == 0)
                return fail(SolidFractureStatus.InvalidInput, "the solid encloses no volume");
            merge_small(soups, MinPieceFraction * total_volume(soups) / Seeds.Count);
            if (Cancellation.IsCancellationRequested)
                return fail(SolidFractureStatus.Cancelled, "cancelled");
            if (Roughness > 0 && !roughen(solid, solidBox, soups))
                return false;
            if (!output(soups))
                return false;
            InteriorGroup = interior;
            Status = SolidFractureStatus.Success;
            return true;
        }

        bool fail(SolidFractureStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }

        static double largest_coordinate(AxisAlignedBox3d box)
        {
            double m = Math.Max(Math.Max(Math.Abs(box.Min.x), Math.Abs(box.Min.y)), Math.Abs(box.Min.z));
            return Math.Max(m, Math.Max(Math.Max(Math.Abs(box.Max.x), Math.Abs(box.Max.y)), Math.Abs(box.Max.z)));
        }

        // the circumcentre of a tetrahedron, computed exactly and rounded once. Floating point is arbitrarily wrong for the
        // flat tetrahedra of seeds on a common sphere (a rotated grid) or far apart, and the cells would not be the seeds'
        static Vector3d circumcentre(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            var m = new BigInteger[12];
            var e = new int[12];
            int emin = int.MaxValue;
            for (int i = 0; i < 12; ++i) {
                Vector3d p = i < 3 ? a : i < 6 ? b : i < 9 ? c : d;
                ExactPoint3.Decompose(p[i % 3], out m[i], out e[i]);
                if (!m[i].IsZero)
                    emin = Math.Min(emin, e[i]);
            }
            for (int i = 0; i < 12; ++i)
                m[i] = m[i].IsZero ? m[i] : m[i] << (e[i] - emin);

            BigInteger ux = m[3] - m[0], uy = m[4] - m[1], uz = m[5] - m[2];
            BigInteger vx = m[6] - m[0], vy = m[7] - m[1], vz = m[8] - m[2];
            BigInteger wx = m[9] - m[0], wy = m[10] - m[1], wz = m[11] - m[2];
            BigInteger uu = ux * ux + uy * uy + uz * uz, vv = vx * vx + vy * vy + vz * vz, ww = wx * wx + wy * wy + wz * wz;
            BigInteger vwx = vy * wz - vz * wy, vwy = vz * wx - vx * wz, vwz = vx * wy - vy * wx;
            BigInteger wux = wy * uz - wz * uy, wuy = wz * ux - wx * uz, wuz = wx * uy - wy * ux;
            BigInteger uvx = uy * vz - uz * vy, uvy = uz * vx - ux * vz, uvz = ux * vy - uy * vx;
            // not zero: the cells of Delaunay3 have positive volume
            BigInteger den = 2 * (ux * vwx + uy * vwy + uz * vwz);
            return new Vector3d(
                ExactPoint3.ToDouble(m[0] * den + uu * vwx + vv * wux + ww * uvx, den, emin),
                ExactPoint3.ToDouble(m[1] * den + uu * vwy + vv * wuy + ww * uvy, den, emin),
                ExactPoint3.ToDouble(m[2] * den + uu * vwz + vv * wuz + ww * uvz, den, emin));
        }

        static double total_volume(List<Soup> soups)
        {
            double sum = 0;
            foreach (Soup s in soups)
                sum += s.Volume;
            return sum;
        }

        // ---- the cells ----

        bool build_cells(bool lookForEdges, IReadOnlyList<Vector3d> seeds, Vector3d shift, AxisAlignedBox3d solidBox, AxisAlignedBox3d allBox, out List<DMesh3> cells, out List<int> cellSeed)
        {
            cells = new List<DMesh3>();
            cellSeed = new List<int>();

            // the box corners are sites too; they are so far away that their cells do not reach the solid
            double half = 16 * allBox.MaxDim;
            var box = new AxisAlignedBox3d(allBox.Center, half);
            var delaunay = new Delaunay3(box);
            var siteSeed = new List<int>();
            for (int i = 0; i < 8; ++i)
                siteSeed.Add(-1);
            int hint = -1;
            for (int i = 0; i < seeds.Count; ++i) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                Delaunay3.InsertResult r = delaunay.Insert(seeds[i], hint, 0, out int v);
                if (r != Delaunay3.InsertResult.Inserted)
                    return fail(SolidFractureStatus.InvalidInput,
                        string.Format(CultureInfo.InvariantCulture, "seed {0} repeats an earlier seed", new object[] { i }));
                while (siteSeed.Count <= v)
                    siteSeed.Add(-1);
                siteSeed[v] = i;
            }

            var centres = new List<KeyValuePair<int, Vector3d>>();
            var edges = new SortedDictionary<long, int>();
            foreach (int c in delaunay.CellIndices()) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                Index4i sites = delaunay.GetCell(c);
                Vector3d cc = circumcentre(delaunay.GetVertex(sites.a), delaunay.GetVertex(sites.b),
                    delaunay.GetVertex(sites.c), delaunay.GetVertex(sites.d));
                if (!cc.IsFinite)
                    return fail(SolidFractureStatus.InvalidInput, "a cell vertex is beyond the range of double");
                centres.Add(new KeyValuePair<int, Vector3d>(c, cc + shift));
                for (int a = 0; a < 3; ++a) {
                    for (int b = a + 1; b < 4; ++b) {
                        int i = delaunay.CellVertex(c, a), j = delaunay.CellVertex(c, b);
                        if (i > j) { int t = i; i = j; j = t; }
                        if (j < 8)
                            continue;
                        long key = ((long)i << 32) | (uint)j;
                        if (!edges.ContainsKey(key))
                            edges[key] = c;
                    }
                }
            }

            // one vertex per tetrahedron, its circumcentre; equal or nearly equal ones (cospherical sites) are one vertex
            // (at least a few units of the last place of the coordinates: rounding alone moves a vertex that far)
            double tolerance = Math.Max(1e-10 * solidBox.DiagonalLength, largest_coordinate(solidBox) * (8 * MathUtil.Epsilon));
            double reach = Math.Max(1e-7 * solidBox.DiagonalLength, tolerance);
            if (!cell_faces(delaunay, centres, edges, tolerance, solidBox.Center, out List<Vector3d> points, out List<Ring> rings))
                return false;
            // a vertex on another edge, as where many seeds lie on one circle: the faces there are slivers that the partition
            // cannot round, or only very slowly. For the seeds as given, nearly equal vertices are then one and every edge
            // takes in the vertices on it, within a wider reach. Where that leaves vertices just beyond the reach the slivers
            // have a width, and the seeds are moved instead. Moved seeds keep their cells
            var finder = new OnEdge(points, Math.Max(1e-9 * solidBox.DiagonalLength, tolerance));
            if (lookForEdges && any_on_an_edge(finder, rings, null)) {
                if (!cell_faces(delaunay, centres, edges, reach, solidBox.Center, out List<Vector3d> joined, out List<Ring> joinedRings))
                    return false;
                var narrow = new OnEdge(joined, reach);
                var wide = new OnEdge(joined, 10 * reach);
                // (only corners within the solid's box decide: far out, where no cut meets the solid, corners are less exact)
                AxisAlignedBox3d around = solidBox;
                around.Expand(1e-9 * solidBox.DiagonalLength);
                if (!joinedRings.Any(r => Enumerable.Range(0, r.Points.Length).Any(k =>
                        wide.Between(r.Points[k], r.Next(k)).Count(v => around.Contains(joined[v]))
                            > narrow.Between(r.Points[k], r.Next(k)).Count(v => around.Contains(joined[v]))))) {
                    Joined = true;
                    points = joined;
                    rings = joinedRings;
                    finder = narrow;
                } else {
                    if (any_on_an_edge(finder, rings, v => around.Contains(points[v])))
                        return fail(SolidFractureStatus.PartitionFailed, "cell edges lie on each other");
                }
            }

            var faces = new List<Index3i>[siteSeed.Count];
            for (int v = 8; v < faces.Length; ++v)
                faces[v] = new List<Index3i>();
            var corners = new List<int>();
            foreach (Ring ring in rings) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                corners.Clear();
                bool centred = false;
                if (Joined) {
                    // the same vertices go into an edge in every face that has it, so the cell surfaces stay closed and
                    // still cancel between neighbours; a face that falls back onto a line disappears from both cells
                    for (int k = 0; k < ring.Points.Length; ++k) {
                        int a = ring.Points[k];
                        corners.Add(a);
                        List<int> inside = finder.Between(a, ring.Next(k));
                        centred |= inside.Count > 0;
                        corners.AddRange(inside);
                    }
                    remove_spikes(corners);
                } else {
                    corners.AddRange(ring.Points);
                }
                if (corners.Count < 3)
                    continue;

                int first = 0;
                for (int k = 1; k < corners.Count; ++k) {
                    if (corners[k] < corners[first])
                        first = k;
                }
                // a fan from a corner has flat triangles where three corners are on a line: then from the middle
                for (int k = 1; Joined && !centred && k + 1 < corners.Count; ++k) {
                    Vector3d x = points[corners[first]], y = points[corners[(first + k) % corners.Count]],
                        z = points[corners[(first + k + 1) % corners.Count]];
                    double longest = Math.Max(x.Distance(y), Math.Max(y.Distance(z), z.Distance(x)));
                    centred = !((y - x).Cross(z - x).Length > reach * longest);
                }
                int i = ring.A, j = ring.B;
                if (centred) {
                    Vector3d sum = Vector3d.Zero;
                    foreach (int v in corners)
                        sum += points[v];
                    int middle = points.Count;
                    points.Add(sum / corners.Count);
                    for (int k = 0; k < corners.Count; ++k)
                        add(faces, i, j, new Index3i(middle, corners[k], corners[(k + 1) % corners.Count]));
                } else {
                    for (int k = 1; k + 1 < corners.Count; ++k)
                        add(faces, i, j, new Index3i(corners[first], corners[(first + k) % corners.Count], corners[(first + k + 1) % corners.Count]));
                }
            }

            for (int v = 8; v < faces.Length; ++v) {
                if (faces[v].Count == 0)
                    continue;
                var mesh = new DMesh3(false, false, false, false);
                var map = new Dictionary<int, int>();
                foreach (Index3i f in faces[v]) {
                    var t = new Index3i(append(mesh, map, points, f.a), append(mesh, map, points, f.b), append(mesh, map, points, f.c));
                    if (mesh.AppendTriangle(t.a, t.b, t.c) < 0) {
                        // a third triangle at an edge (after welding): own vertices, the surface is the same
                        mesh.AppendTriangle(mesh.AppendVertex(points[f.a]), mesh.AppendVertex(points[f.b]), mesh.AppendVertex(points[f.c]));
                    }
                }
                // a surface has winding number 0 outside its bounding box, so a cell away from the solid changes nothing
                if (!mesh.GetBounds().Intersects(solidBox))
                    continue;
                cells.Add(mesh);
                cellSeed.Add(siteSeed[v]);
            }
            return true;
        }

        // a face of the Voronoi diagram between the sites A < B: its vertices in rotation order about A -> B
        struct Ring
        {
            public int A, B;
            public int[] Points;

            public int Next(int k) => Points[(k + 1) % Points.Length];
        }

        bool cell_faces(Delaunay3 delaunay, List<KeyValuePair<int, Vector3d>> centres, SortedDictionary<long, int> edges, double tolerance, Vector3d origin,
            out List<Vector3d> points, out List<Ring> rings)
        {
            points = new List<Vector3d>();
            rings = new List<Ring>();
            var cellPoint = new Dictionary<int, int>();
            var welder = new Welder(tolerance, origin, points);
            foreach (KeyValuePair<int, Vector3d> centre in centres)
                cellPoint[centre.Key] = welder.Add(centre.Value);
            var ring = new List<int>();
            foreach (KeyValuePair<long, int> edge in edges) {
                int i = (int)(edge.Key >> 32), j = (int)(uint)edge.Key;
                // the face of the Voronoi diagram between i and j: the circumcentres of the tetrahedra around the edge,
                // in rotation order about i -> j (from the positive orientation of the tetrahedra, not from coordinates)
                ring.Clear();
                int start = edge.Value, c = start;
                do {
                    int p = cellPoint[c];
                    if (ring.Count == 0 || ring[ring.Count - 1] != p)
                        ring.Add(p);
                    int pi = delaunay.VertexIndexIn(c, i), pj = delaunay.VertexIndexIn(c, j);
                    int k = 0;
                    while (k == pi || k == pj)
                        ++k;
                    int l = 6 - pi - pj - k;
                    if (!even(pi, pj, k, l))
                        k = l;
                    c = delaunay.Neighbour(c, k);
                    if (c < 0)
                        return fail(SolidFractureStatus.PartitionFailed, "a cell of a seed is not bounded");
                } while (c != start);
                while (ring.Count > 1 && ring[ring.Count - 1] == ring[0])
                    ring.RemoveAt(ring.Count - 1);
                if (ring.Count < 3)
                    continue;
                rings.Add(new Ring { A = i, B = j, Points = ring.ToArray() });
            }
            return true;
        }

        // some vertex (that counts) lies inside some edge
        static bool any_on_an_edge(OnEdge finder, List<Ring> rings, Predicate<int> counts)
        {
            foreach (Ring ring in rings) {
                for (int k = 0; k < ring.Points.Length; ++k) {
                    foreach (int v in finder.Between(ring.Points[k], ring.Next(k))) {
                        if (counts == null || counts(v))
                            return true;
                    }
                }
            }
            return false;
        }

        // the face's triangles for cell j, and turned over for cell i
        static void add(List<Index3i>[] faces, int i, int j, Index3i f)
        {
            if (f.a == f.b || f.b == f.c || f.a == f.c)
                return;
            if (i >= 8)
                faces[i].Add(f);
            faces[j].Add(new Index3i(f.a, f.c, f.b));
        }

        // drops repeated corners and steps that go out and back the same way
        static void remove_spikes(List<int> ring)
        {
            for (bool again = true; again && ring.Count > 1;) {
                again = false;
                for (int k = 0; k < ring.Count && ring.Count > 1; ++k) {
                    int next = (k + 1) % ring.Count;
                    if (ring[k] == ring[next]) {
                        ring.RemoveAt(next);
                        again = true;
                    } else if (ring.Count > 2 && ring[k] == ring[(k + 2) % ring.Count]) {
                        int other = (k + 2) % ring.Count;
                        ring.RemoveAt(Math.Max(next, other));
                        ring.RemoveAt(Math.Min(next, other));
                        again = true;
                    }
                }
            }
        }

        // the vertices within reach of the inside of an edge, from the lower end to the higher
        sealed class OnEdge
        {
            readonly List<Vector3d> points;
            readonly double reach;
            readonly int[] order;
            readonly double[] xs;
            readonly Dictionary<(int, int), List<int>> known = new Dictionary<(int, int), List<int>>();

            public OnEdge(List<Vector3d> points, double reach)
            {
                this.points = points;
                this.reach = reach;
                order = Enumerable.Range(0, points.Count).ToArray();
                Array.Sort(order, (a, b) => points[a].x != points[b].x ? points[a].x.CompareTo(points[b].x) : a.CompareTo(b));
                xs = order.Select(i => points[i].x).ToArray();
            }

            // in the order from a to b
            public List<int> Between(int a, int b)
            {
                int low = Math.Min(a, b), high = Math.Max(a, b);
                if (!known.TryGetValue((low, high), out List<int> list)) {
                    var found = new List<(double, int)>();
                    Vector3d p = points[low], d = points[high] - p;
                    double length2 = d.LengthSquared;
                    int k = Array.BinarySearch(xs, Math.Min(p.x, points[high].x) - reach);
                    for (k = k < 0 ? ~k : k; k < xs.Length && xs[k] <= Math.Max(p.x, points[high].x) + reach; ++k) {
                        int i = order[k];
                        if (i == low || i == high)
                            continue;
                        double t = (points[i] - p).Dot(d) / length2;
                        if (t > 0 && t < 1 && (p + t * d).Distance(points[i]) <= reach)
                            found.Add((t, i));
                    }
                    found.Sort();
                    known[(low, high)] = list = found.Select(f => f.Item2).ToList();
                }
                if (a == low)
                    return list;
                var reversed = new List<int>(list);
                reversed.Reverse();
                return reversed;
            }
        }

        static bool even(int a, int b, int c, int d)
        {
            int inversions = (a > b ? 1 : 0) + (a > c ? 1 : 0) + (a > d ? 1 : 0)
                + (b > c ? 1 : 0) + (b > d ? 1 : 0) + (c > d ? 1 : 0);
            return (inversions & 1) == 0;
        }

        static int append(DMesh3 mesh, Dictionary<int, int> map, List<Vector3d> points, int p)
        {
            if (!map.TryGetValue(p, out int v))
                map[p] = v = mesh.AppendVertex(points[p]);
            return v;
        }

        // merges points nearer than the tolerance into the first of them
        sealed class Welder
        {
            readonly double tol;
            readonly Vector3d origin;
            readonly List<Vector3d> points;
            readonly Dictionary<(long, long, long), List<int>> grid = new Dictionary<(long, long, long), List<int>>();

            public Welder(double tol, Vector3d origin, List<Vector3d> points)
            {
                this.tol = tol;
                this.origin = origin;
                this.points = points;
            }

            public int Add(Vector3d p)
            {
                long x = cell(p.x - origin.x), y = cell(p.y - origin.y), z = cell(p.z - origin.z);
                for (long dx = -1; dx <= 1; ++dx) {
                    for (long dy = -1; dy <= 1; ++dy) {
                        for (long dz = -1; dz <= 1; ++dz) {
                            if (grid.TryGetValue((x + dx, y + dy, z + dz), out List<int> near)) {
                                foreach (int q in near) {
                                    if (points[q].Distance(p) <= tol)
                                        return q;
                                }
                            }
                        }
                    }
                }
                if (!grid.TryGetValue((x, y, z), out List<int> list))
                    grid[(x, y, z)] = list = new List<int>();
                list.Add(points.Count);
                points.Add(p);
                return points.Count - 1;
            }

            long cell(double offset)
            {
                // (vertices beyond the clamp, very far from the solid, share the outermost cells)
                return (long)Math.Max(-9e15, Math.Min(9e15, Math.Floor(offset / (4 * tol))));
            }
        }

        // ---- the pieces ----

        // the connected parts of one material, each cavity with the part around it
        static void add_parts(ExactMeshPartition partition, int material, int seed, int interior, List<Soup> soups)
        {
            DMesh3 mesh = partition.ExtractMaterial(material);

            // the triangles of the partition's complex on this material, to look up what a triangle of the mesh is
            var faces = new DMesh3(false, false, false, false);
            var outer = new List<bool>();
            var source = new List<TriangleProvenance>();
            NTMesh3 complex = partition.Complex;
            for (int tid = 0; tid < complex.MaxTriangleID; ++tid) {
                if (!complex.IsTriangle(tid))
                    continue;
                Index2i im = partition.InterfaceMaterials[tid];
                if (im.a != material && im.b != material)
                    continue;
                Index3i t = complex.GetTriangle(tid);
                faces.AppendTriangle(faces.AppendVertex(complex.GetVertex(t.a)), faces.AppendVertex(complex.GetVertex(t.b)),
                    faces.AppendVertex(complex.GetVertex(t.c)));
                outer.Add(im.a == 0 || im.b == 0);
                source.Add(partition.ResultProvenance[tid]);
            }
            var byCorners = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            foreach (int f in faces.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                faces.GetTriVertices(f, ref a, ref b, ref c);
                byCorners[face_key(a, b, c)] = f;
                byCorners[face_key(a, c, b)] = f;
            }
            DMeshAABBTree3 faceTree = null;
            DMesh3 solid = partition.Inputs[0];

            int[] parent = new int[mesh.MaxVertexID];
            for (int v = 0; v < parent.Length; ++v)
                parent[v] = v;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                join(parent, t.a, t.b);
                join(parent, t.a, t.c);
            }
            var parts = new Dictionary<int, Soup>();
            var order = new List<Soup>();
            var vmap = new int[mesh.MaxVertexID];
            for (int v = 0; v < vmap.Length; ++v)
                vmap[v] = -1;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                int root = find(parent, t.a);
                if (!parts.TryGetValue(root, out Soup s)) {
                    parts[root] = s = new Soup { Seed = seed };
                    order.Add(s);
                }
                for (int k = 0; k < 3; ++k) {
                    if (vmap[t[k]] < 0) {
                        vmap[t[k]] = s.V.Count;
                        s.V.Add(mesh.GetVertex(t[k]));
                    }
                }
                s.T.Add(new Index3i(vmap[t.a], vmap[t.b], vmap[t.c]));

                // the same triangle, by its corners; only a triangle that the extraction split (a pinched edge) is looked up by place
                if (!byCorners.TryGetValue(face_key(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)), out int f)) {
                    faceTree ??= new DMeshAABBTree3(faces, true);
                    f = faceTree.FindNearestTriangle(mesh.GetTriCentroid(tid));
                }
                int group = interior;
                if (outer[f]) {
                    TriangleProvenance p = source[f];
                    group = p.MeshIndex == 0 && solid.HasTriangleGroups ? solid.GetTriangleGroup(p.SourceTriangle) : 0;
                }
                s.G.Add(group);
            }

            var shells = new List<Soup>();
            var cavities = new List<Soup>();
            foreach (Soup s in order) {
                s.Volume = signed_volume(s);
                (s.Volume >= 0 ? shells : cavities).Add(s);
            }
            if (cavities.Count > 0 && shells.Count > 0) {
                var smallestFirst = new List<Soup>(shells);
                smallestFirst.Sort((a, b) => a.Volume.CompareTo(b.Volume));
                var trees = new DMeshAABBTree3[smallestFirst.Count];
                foreach (Soup cavity in cavities) {
                    Index3i t = cavity.T[0];
                    Vector3d p = (cavity.V[t.a] + cavity.V[t.b] + cavity.V[t.c]) / 3;
                    int host = smallestFirst.Count - 1;
                    for (int i = 0; i < smallestFirst.Count - 1; ++i) {
                        trees[i] ??= new DMeshAABBTree3(to_mesh(smallestFirst[i]), true);
                        if (trees[i].WindingNumber(p) > 0.5) {
                            host = i;
                            break;
                        }
                    }
                    append_soup(smallestFirst[host], cavity);
                }
            } else {
                shells.AddRange(cavities);
            }
            foreach (Soup s in shells) {
                s.Volume = signed_volume(s);
                s.SeedVolumes[seed] = s.Volume;
                soups.Add(s);
            }
        }

        static void append_soup(Soup to, Soup from)
        {
            int offset = to.V.Count;
            to.V.AddRange(from.V);
            foreach (Index3i t in from.T)
                to.T.Add(new Index3i(t.a + offset, t.b + offset, t.c + offset));
            to.G.AddRange(from.G);
        }

        static double signed_volume(Soup s)
        {
            // about a vertex of the piece, so that large coordinates do not cancel
            Vector3d o = s.V[0];
            double sum = 0;
            foreach (Index3i t in s.T)
                sum += (s.V[t.a] - o).Dot((s.V[t.b] - o).Cross(s.V[t.c] - o));
            return sum / 6;
        }

        static DMesh3 to_mesh(Soup s)
        {
            var mesh = new DMesh3(false, false, false, true);
            foreach (Vector3d v in s.V)
                mesh.AppendVertex(v);
            for (int i = 0; i < s.T.Count; ++i) {
                Index3i t = s.T[i];
                int tid = mesh.AppendTriangle(t.a, t.b, t.c, s.G[i]);
                if (tid < 0)
                    mesh.AppendTriangle(mesh.AppendVertex(s.V[t.a]), mesh.AppendVertex(s.V[t.b]), mesh.AppendVertex(s.V[t.c]), s.G[i]);
            }
            return mesh;
        }

        static int find(int[] parent, int i)
        {
            while (parent[i] != i)
                i = parent[i] = parent[parent[i]];
            return i;
        }

        static void join(int[] parent, int a, int b)
        {
            int ra = find(parent, a), rb = find(parent, b);
            if (ra != rb)
                parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
        }

        // ---- contacts and merging ----

        // a triangle by its corner positions, starting at the smallest one (keeps the orientation)
        static (Vector3d, Vector3d, Vector3d) face_key(Vector3d a, Vector3d b, Vector3d c)
        {
            if (less(b, a) && less(b, c))
                return (b, c, a);
            if (less(c, a) && less(c, b))
                return (c, a, b);
            return (a, b, c);
        }

        static bool less(Vector3d a, Vector3d b)
        {
            if (a.x != b.x) return a.x < b.x;
            if (a.y != b.y) return a.y < b.y;
            return a.z < b.z;
        }

        static double area(Soup s, Index3i t)
        {
            return 0.5 * (s.V[t.b] - s.V[t.a]).Cross(s.V[t.c] - s.V[t.a]).Length;
        }

        // for every pair (i < j) of live pieces the area of their common triangles
        static SortedDictionary<(int, int), double> contacts(List<Soup> soups)
        {
            var owner = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            var result = new SortedDictionary<(int, int), double>();
            for (int i = 0; i < soups.Count; ++i) {
                Soup s = soups[i];
                if (s == null)
                    continue;
                foreach (Index3i t in s.T) {
                    if (owner.TryGetValue(face_key(s.V[t.a], s.V[t.c], s.V[t.b]), out int j) && j != i) {
                        result.TryGetValue((j, i), out double sum);
                        result[(j, i)] = sum + area(s, t);
                    }
                    owner[face_key(s.V[t.a], s.V[t.b], s.V[t.c])] = i;
                }
            }
            return result;
        }

        void merge_small(List<Soup> soups, double minVolume)
        {
            // the area each piece shares with each other one; a union keeps the contacts of its two parts
            var touching = new SortedDictionary<int, double>[soups.Count];
            for (int i = 0; i < soups.Count; ++i)
                touching[i] = new SortedDictionary<int, double>();
            foreach (KeyValuePair<(int, int), double> c in contacts(soups)) {
                touching[c.Key.Item1][c.Key.Item2] = c.Value;
                touching[c.Key.Item2][c.Key.Item1] = c.Value;
            }

            var small = new SortedSet<(double, int)>();
            for (int i = 0; i < soups.Count; ++i) {
                if (soups[i].Volume < minVolume)
                    small.Add((soups[i].Volume, i));
            }
            var neighbours = new List<KeyValuePair<int, double>>();
            while (small.Count > 0 && !Cancellation.IsCancellationRequested) {
                (double, int) entry = small.Min;
                small.Remove(entry);
                int i = entry.Item2;
                // the neighbours by common area, the largest first; the first one that gives a clean union
                neighbours.Clear();
                neighbours.AddRange(touching[i]);
                neighbours.Sort((a, b) => a.Value != b.Value ? b.Value.CompareTo(a.Value) : a.Key.CompareTo(b.Key));
                foreach (KeyValuePair<int, double> n in neighbours) {
                    int j = n.Key;
                    Soup union = unite(soups[j], soups[i]);
                    if (union == null)
                        continue;
                    small.Remove((soups[j].Volume, j));
                    soups[j] = union;
                    soups[i] = null;
                    foreach (KeyValuePair<int, double> other in touching[i]) {
                        touching[other.Key].Remove(i);
                        if (other.Key == j)
                            continue;
                        touching[j].TryGetValue(other.Key, out double sum);
                        touching[j][other.Key] = sum + other.Value;
                        touching[other.Key][j] = sum + other.Value;
                    }
                    if (union.Volume < minVolume)
                        small.Add((union.Volume, j));
                    break;
                }
            }
            soups.RemoveAll(s => s == null);
        }

        static bool is_clean(Soup s)
        {
            return string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(to_mesh(s)));
        }

        // the union of two neighbours: without the common triangles, joined along them only. null if that is not a clean mesh
        // (not manifold, or two sheets of it touch without sharing a vertex)
        static Soup unite(Soup a, Soup b)
        {
            var all = new Soup();
            append_soup(all, a);
            append_soup(all, b);
            var seedVolumes = new SortedDictionary<int, double>(a.SeedVolumes);
            foreach (KeyValuePair<int, double> v in b.SeedVolumes) {
                seedVolumes.TryGetValue(v.Key, out double sum);
                seedVolumes[v.Key] = sum + v.Value;
            }
            foreach (KeyValuePair<int, double> v in seedVolumes) {
                if (!seedVolumes.TryGetValue(all.Seed, out double most) || v.Value > most)
                    all.Seed = v.Key;
            }
            all.SeedVolumes = seedVolumes;
            all.Volume = a.Volume + b.Volume;

            var inA = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            for (int i = 0; i < a.T.Count; ++i) {
                Index3i t = all.T[i];
                inA[face_key(all.V[t.a], all.V[t.b], all.V[t.c])] = i;
            }
            var removed = new bool[all.T.Count];
            var parent = new int[all.V.Count];
            for (int v = 0; v < parent.Length; ++v)
                parent[v] = v;
            for (int i = a.T.Count; i < all.T.Count; ++i) {
                Index3i t = all.T[i];
                if (!inA.TryGetValue(face_key(all.V[t.a], all.V[t.c], all.V[t.b]), out int j))
                    continue;
                removed[i] = removed[j] = true;
                Index3i o = all.T[j];
                for (int k = 0; k < 3; ++k) {
                    for (int m = 0; m < 3; ++m) {
                        if (all.V[t[k]] == all.V[o[m]])
                            join(parent, t[k], o[m]);
                    }
                }
            }

            var result = new Soup { Seed = all.Seed, SeedVolumes = all.SeedVolumes, Volume = all.Volume };
            var map = new int[all.V.Count];
            for (int v = 0; v < map.Length; ++v)
                map[v] = -1;
            var halfEdges = new HashSet<(int, int)>();
            for (int i = 0; i < all.T.Count; ++i) {
                if (removed[i])
                    continue;
                Index3i t = all.T[i];
                var u = new Index3i();
                for (int k = 0; k < 3; ++k) {
                    int root = find(parent, t[k]);
                    if (map[root] < 0) {
                        map[root] = result.V.Count;
                        result.V.Add(all.V[root]);
                    }
                    u[k] = map[root];
                }
                if (!halfEdges.Add((u.a, u.b)) || !halfEdges.Add((u.b, u.c)) || !halfEdges.Add((u.c, u.a)))
                    return null;
                result.T.Add(u);
                result.G.Add(all.G[i]);
            }
            return is_clean(result) ? result : null;
        }

        bool output(List<Soup> soups)
        {
            var order = new int[soups.Count];
            for (int i = 0; i < order.Length; ++i)
                order[i] = i;
            Array.Sort(order, (a, b) => soups[a].Seed != soups[b].Seed ? soups[a].Seed.CompareTo(soups[b].Seed) : a.CompareTo(b));
            var sorted = new List<Soup>(soups.Count);
            foreach (int i in order)
                sorted.Add(soups[i]);

            var pieces = new Piece[sorted.Count];
            for (int i = 0; i < pieces.Length; ++i) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                pieces[i] = new Piece { Mesh = to_mesh(sorted[i]), SeedIndex = sorted[i].Seed, Volume = signed_volume(sorted[i]) };
                string reason = MeshRobustRepair.NotCleanReason(pieces[i].Mesh);
                if (!string.IsNullOrEmpty(reason))
                    return fail(SolidFractureStatus.PartitionFailed, "a piece is not clean: " + reason);
            }
            var list = new List<Contact>();
            foreach (KeyValuePair<(int, int), double> c in contacts(sorted))
                list.Add(new Contact(c.Key.Item1, c.Key.Item2, c.Value));
            Pieces = pieces;
            Contacts = list;
            return true;
        }
    }
}
