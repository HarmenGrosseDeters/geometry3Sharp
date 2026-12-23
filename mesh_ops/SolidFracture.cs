using System;
using System.Collections.Generic;
using System.Globalization;
using System.Threading;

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
    public sealed class SolidFracture
    {
        /// <summary>One piece.</summary>
        public sealed class Piece
        {
            /// <summary>The piece as a closed mesh with outward normals. Triangle groups: see <see cref="InteriorGroupID"/>.</summary>
            public DMesh3 Mesh { get; internal set; }
            /// <summary>Index of the seed whose cell holds most of the piece's volume.</summary>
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

        /// <summary>The seeds. Seeds may lie outside the solid.</summary>
        public IReadOnlyList<Vector3d> Seeds { get; }

        /// <summary>
        /// A piece with less than this fraction of the mean piece volume (solid volume / seed count) is joined with the
        /// neighbour it shares the largest area with, so that the result has no crumbs. 0 keeps every piece. Default 0.01.
        /// </summary>
        public double MinPieceFraction = 0.01;

        /// <summary>
        /// Triangle group of the new (inner) surfaces, for a second material. Triangles on the solid's surface keep the
        /// group of the solid's triangle (0 if the solid has no groups). Default -1: after Compute() it is one above the
        /// largest group of the solid, or 1.
        /// </summary>
        public int InteriorGroupID = -1;

        /// <summary>Cancels Compute().</summary>
        public CancellationToken Cancellation;

        /// <summary>Result code of the last Compute().</summary>
        public SolidFractureStatus Status { get; private set; }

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
            AxisAlignedBox3d box = solid.GetBounds();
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

        static List<Vector3d> sample(DMesh3 solid, int count, Func<Vector3d> next)
        {
            var result = new List<Vector3d>(Math.Max(0, count));
            if (count <= 0 || solid.TriangleCount == 0)
                return result;
            var tree = new DMeshAABBTree3(solid, true);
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
            public double SeedVolume;
            public double Volume;
        }

        /// <summary>Computes the pieces. Returns true if Status is Success.</summary>
        public bool Compute()
        {
            Status = SolidFractureStatus.NotComputed;
            Error = null;
            Pieces = new Piece[0];
            Contacts = new Contact[0];

            if (Solid == null || Solid.TriangleCount == 0)
                return fail(SolidFractureStatus.InvalidInput, "the solid is null or empty");
            if (Seeds == null || Seeds.Count == 0)
                return fail(SolidFractureStatus.InvalidInput, "there are no seeds");
            if (!(MinPieceFraction >= 0) || double.IsInfinity(MinPieceFraction))
                return fail(SolidFractureStatus.InvalidInput, "MinPieceFraction must be finite and >= 0");
            foreach (int vid in Solid.VertexIndices()) {
                if (!Solid.GetVertex(vid).IsFinite)
                    return fail(SolidFractureStatus.InvalidInput, "the solid has a non-finite vertex");
            }
            AxisAlignedBox3d solidBox = Solid.GetBounds();
            AxisAlignedBox3d allBox = solidBox;
            foreach (Vector3d s in Seeds) {
                if (!s.IsFinite)
                    return fail(SolidFractureStatus.InvalidInput, "a seed is not finite");
                allBox.Contain(s);
            }
            if (!(solidBox.MaxDim > 0))
                return fail(SolidFractureStatus.InvalidInput, "the solid has no extent");

            List<DMesh3> cells;
            List<int> cellSeed;
            if (!build_cells(solidBox, allBox, out cells, out cellSeed))
                return false;
            if (Cancellation.IsCancellationRequested)
                return fail(SolidFractureStatus.Cancelled, "cancelled");

            int n = cells.Count;
            var inputs = new List<DMesh3>(n + 1) { Solid };
            inputs.AddRange(cells);
            var partition = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                // the cell surfaces cancel, so inside the solid the cell windings add up to 1 and one of them is positive;
                // material n + 1 would be a gap and is checked below
                MaterialOf = w => {
                    if (w[0] <= 0)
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
            if (Array.IndexOf(partition.MaterialIds, n + 1) >= 0)
                return fail(SolidFractureStatus.PartitionFailed, "a part of the solid is in no cell");

            int interior = InteriorGroupID;
            if (interior < 0) {
                interior = 1;
                if (Solid.HasTriangleGroups) {
                    foreach (int tid in Solid.TriangleIndices())
                        interior = Math.Max(interior, Solid.GetTriangleGroup(tid) + 1);
                }
                InteriorGroupID = interior;
            }

            var soups = new List<Soup>();
            foreach (int material in partition.MaterialIds) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                add_parts(partition, material, cellSeed[material - 1], interior, soups);
            }

            merge_small(soups, MinPieceFraction * total_volume(soups) / Seeds.Count);
            output(soups);
            Status = SolidFractureStatus.Success;
            return true;
        }

        bool fail(SolidFractureStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }

        static double total_volume(List<Soup> soups)
        {
            double sum = 0;
            foreach (Soup s in soups)
                sum += s.Volume;
            return sum;
        }

        // ---- the cells ----

        bool build_cells(AxisAlignedBox3d solidBox, AxisAlignedBox3d allBox, out List<DMesh3> cells, out List<int> cellSeed)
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
            for (int i = 0; i < Seeds.Count; ++i) {
                if (Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                Delaunay3.InsertResult r = delaunay.Insert(Seeds[i], hint, 0, out int v);
                if (r != Delaunay3.InsertResult.Inserted)
                    return fail(SolidFractureStatus.InvalidInput,
                        string.Format(CultureInfo.InvariantCulture, "seed {0} repeats an earlier seed", new object[] { i }));
                while (siteSeed.Count <= v)
                    siteSeed.Add(-1);
                siteSeed[v] = i;
            }

            // one vertex per tetrahedron, its circumcentre; equal or nearly equal ones (cospherical sites) are one vertex
            var points = new List<Vector3d>();
            var cellPoint = new Dictionary<int, int>();
            var welder = new Welder(1e-10 * solidBox.DiagonalLength, points);
            var edges = new SortedDictionary<long, int>();
            foreach (int c in delaunay.CellIndices()) {
                Vector3d cc = delaunay.Circumcenter(c);
                if (!cc.IsFinite)
                    return fail(SolidFractureStatus.InvalidInput, "seeds are too close together for a cell vertex");
                cellPoint[c] = welder.Add(cc);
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

            var faces = new List<Index3i>[siteSeed.Count];
            for (int v = 8; v < faces.Length; ++v)
                faces[v] = new List<Index3i>();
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

                int first = 0;
                for (int k = 1; k < ring.Count; ++k) {
                    if (ring[k] < ring[first])
                        first = k;
                }
                for (int k = 1; k + 1 < ring.Count; ++k) {
                    var f = new Index3i(ring[first], ring[(first + k) % ring.Count], ring[(first + k + 1) % ring.Count]);
                    if (f.a == f.b || f.b == f.c || f.a == f.c)
                        continue;
                    if (i >= 8)
                        faces[i].Add(f);
                    faces[j].Add(new Index3i(f.a, f.c, f.b));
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
            readonly List<Vector3d> points;
            readonly Dictionary<Vector3i, List<int>> grid = new Dictionary<Vector3i, List<int>>();

            public Welder(double tol, List<Vector3d> points)
            {
                this.tol = tol;
                this.points = points;
            }

            public int Add(Vector3d p)
            {
                // a point far outside the grid's integer range only welds with an identical one (same cell)
                var key = new Vector3i(cell(p.x), cell(p.y), cell(p.z));
                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dz = -1; dz <= 1; ++dz) {
                            if (grid.TryGetValue(new Vector3i(key.x + dx, key.y + dy, key.z + dz), out List<int> near)) {
                                foreach (int q in near) {
                                    if (points[q].Distance(p) <= tol)
                                        return q;
                                }
                            }
                        }
                    }
                }
                if (!grid.TryGetValue(key, out List<int> list))
                    grid[key] = list = new List<int>();
                list.Add(points.Count);
                points.Add(p);
                return points.Count - 1;
            }

            int cell(double x)
            {
                double c = Math.Floor(x / (4 * tol));
                return (int)Math.Max(-1e9, Math.Min(1e9, c));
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
            var faceTree = new DMeshAABBTree3(faces, true);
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

                int f = faceTree.FindNearestTriangle(mesh.GetTriCentroid(tid));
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
                s.SeedVolume = s.Volume;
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
            var refused = new HashSet<(Soup, Soup)>();
            while (!Cancellation.IsCancellationRequested) {
                var small = new List<int>();
                for (int i = 0; i < soups.Count; ++i) {
                    if (soups[i] != null && soups[i].Volume < minVolume)
                        small.Add(i);
                }
                if (small.Count == 0)
                    break;
                small.Sort((a, b) => soups[a].Volume != soups[b].Volume ? soups[a].Volume.CompareTo(soups[b].Volume) : a.CompareTo(b));
                SortedDictionary<(int, int), double> touching = contacts(soups);

                bool merged = false;
                foreach (int i in small) {
                    int best = -1;
                    double bestArea = 0;
                    foreach (KeyValuePair<(int, int), double> c in touching) {
                        int other = c.Key.Item1 == i ? c.Key.Item2 : c.Key.Item2 == i ? c.Key.Item1 : -1;
                        if (other >= 0 && c.Value > bestArea && !refused.Contains((soups[i], soups[other]))) {
                            best = other;
                            bestArea = c.Value;
                        }
                    }
                    if (best < 0)
                        continue;
                    Soup union = unite(soups[best], soups[i]);
                    if (union == null) {
                        refused.Add((soups[i], soups[best]));
                    } else {
                        soups[best] = union;
                        soups[i] = null;
                    }
                    merged = true;
                    break;
                }
                if (!merged)
                    break;
            }
            soups.RemoveAll(s => s == null);
        }

        // the union of two neighbours: without the common triangles, joined along them only. null if that is not manifold
        static Soup unite(Soup a, Soup b)
        {
            var all = new Soup();
            append_soup(all, a);
            append_soup(all, b);
            Soup main = a.SeedVolume >= b.SeedVolume ? a : b;
            all.Seed = main.Seed;
            all.SeedVolume = main.SeedVolume;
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

            var result = new Soup { Seed = all.Seed, SeedVolume = all.SeedVolume, Volume = all.Volume };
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
            return result;
        }

        void output(List<Soup> soups)
        {
            var order = new int[soups.Count];
            for (int i = 0; i < order.Length; ++i)
                order[i] = i;
            Array.Sort(order, (a, b) => soups[a].Seed != soups[b].Seed ? soups[a].Seed.CompareTo(soups[b].Seed) : a.CompareTo(b));
            var sorted = new List<Soup>(soups.Count);
            foreach (int i in order)
                sorted.Add(soups[i]);

            var pieces = new Piece[sorted.Count];
            for (int i = 0; i < pieces.Length; ++i)
                pieces[i] = new Piece { Mesh = to_mesh(sorted[i]), SeedIndex = sorted[i].Seed, Volume = signed_volume(sorted[i]) };
            var list = new List<Contact>();
            foreach (KeyValuePair<(int, int), double> c in contacts(sorted))
                list.Add(new Contact(c.Key.Item1, c.Key.Item2, c.Value));
            Pieces = pieces;
            Contacts = list;
        }
    }
}
