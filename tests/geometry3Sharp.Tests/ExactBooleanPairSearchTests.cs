using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The candidate pair search of ExactMeshArrangement (docs/internal/design/PAIR_SEARCH.md): the self-join of a mesh's box
    /// tree gives exactly the pairs of the query per triangle (the reference, SelfJoin = false), for any split into
    /// work items, and the same arrangement; the order of its pairs depends only on the input.
    /// </summary>
    public class ExactBooleanPairSearchTests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(lo, hi)) }.Generate().MakeDMesh();
        }

        static DMesh3 Sphere(Vector3d center, double radius, int edgeVertices)
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(s, center);
            return s;
        }

        // input sets: plain, self-intersecting, coplanar (n-ary), open, with degenerate triangles and unwelded vertices,
        // tiny (fewer triangles than a leaf) and single triangles
        public static IEnumerable<object[]> Cases()
        {
            yield return new object[] { "box+sphere" };
            yield return new object[] { "twisted" };
            yield return new object[] { "grid" };
            yield return new object[] { "open" };
            yield return new object[] { "degenerate" };
            yield return new object[] { "tiny" };
            yield return new object[] { "two" };
        }

        static List<DMesh3> Input(string name)
        {
            DMesh3 box = Box(new Vector3d(-1.2, -1.1, -0.9), new Vector3d(0.3, 0.6, 1.1));
            DMesh3 sphere = Sphere(new Vector3d(-0.6, -0.5, 0.2), 0.7, 7);
            switch (name) {
                case "box+sphere": return new List<DMesh3> { box, sphere };
                case "twisted": {
                    DMesh3 t = Sphere(new Vector3d(0, 0, 0), 1, 8);
                    MeshEditor.Append(t, Sphere(new Vector3d(0.6, 0.2, 0.1), 0.8, 7));
                    return new List<DMesh3> { t, box };
                }
                case "grid": {
                    var boxes = new List<DMesh3>();
                    for (int i = 0; i < 2; ++i)
                        for (int j = 0; j < 2; ++j)
                            for (int k = 0; k < 2; ++k)
                                boxes.Add(Box(new Vector3d(0.9 * i, 0.9 * j, 0.9 * k), new Vector3d(0.9 * i + 1, 0.9 * j + 1, 0.9 * k + 1)));
                    return boxes;
                }
                case "open": {
                    DMesh3 o = Sphere(new Vector3d(-0.2, 0.1, 0), 0.9, 7);
                    o.RemoveTriangle(o.TriangleIndices().First());
                    return new List<DMesh3> { o, box };
                }
                case "degenerate": {
                    // a zero-area triangle, and a copy of a triangle on unwelded (coincident) vertices
                    DMesh3 d = Sphere(new Vector3d(0, 0, 0), 0.8, 6);
                    Index3i t0 = d.GetTriangle(0);
                    Vector3d a = d.GetVertex(t0.a), b = d.GetVertex(t0.b);
                    int va = d.AppendVertex(a), vb = d.AppendVertex(b), vm = d.AppendVertex(0.5 * (a + b));
                    d.AppendTriangle(va, vb, vm);
                    int wa = d.AppendVertex(d.GetVertex(t0.a)), wb = d.AppendVertex(d.GetVertex(t0.b)), wc = d.AppendVertex(d.GetVertex(t0.c));
                    d.AppendTriangle(wa, wb, wc);
                    // a degenerate triangle (a segment) piercing the sphere's surface away from its vertices: it is not
                    // touch-only with the triangles it crosses, so only its degeneracy keeps it out of the pairs
                    int s0 = d.AppendVertex(new Vector3d(0.013, 0.021, 0.0)), s1 = d.AppendVertex(new Vector3d(0.013, 0.021, 1.5));
                    int s2 = d.AppendVertex(new Vector3d(0.013, 0.021, 0.75));
                    d.AppendTriangle(s0, s1, s2);
                    d.AppendTriangle(s2, s1, s0);
                    // and a mesh whose first triangle is such a segment (the smaller index of its pairs)
                    var e = new DMesh3();
                    int e0 = e.AppendVertex(new Vector3d(-0.6, -0.48, 0.21)), e1 = e.AppendVertex(new Vector3d(0.9, -0.48, 0.21)), e2 = e.AppendVertex(new Vector3d(0.15, -0.48, 0.21));
                    e.AppendTriangle(e0, e1, e2);
                    MeshEditor.Append(e, Sphere(new Vector3d(-0.6, -0.5, 0.2), 0.7, 6));
                    return new List<DMesh3> { d, box, e };
                }
                case "tiny": {
                    var m = new DMesh3();
                    m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
                    m.AppendVertex(new Vector3d(0.2, 0.2, -0.5)); m.AppendVertex(new Vector3d(0.3, 0.2, 0.5));
                    m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 3, 4); m.AppendTriangle(1, 3, 4);
                    var single = new DMesh3();
                    single.AppendVertex(new Vector3d(0.1, 0.1, -1)); single.AppendVertex(new Vector3d(0.1, 0.1, 1)); single.AppendVertex(new Vector3d(0.4, 0.1, 0));
                    single.AppendTriangle(0, 1, 2);
                    return new List<DMesh3> { m, single };
                }
                case "two": {
                    // a mesh of exactly two triangles that cross (no shared vertex), and an empty mesh
                    var m = new DMesh3();
                    m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
                    m.AppendVertex(new Vector3d(0.2, 0.2, -0.5)); m.AppendVertex(new Vector3d(0.3, 0.2, 0.5)); m.AppendVertex(new Vector3d(0.2, 0.3, 0.5));
                    m.AppendTriangle(0, 1, 2); m.AppendTriangle(3, 4, 5);
                    return new List<DMesh3> { m, new DMesh3(), box };
                }
            }
            throw new ArgumentException(name);
        }

        static ExactMeshArrangement Run(List<DMesh3> meshes, bool selfJoin, int tasks = 256, long batch = 1 << 24, bool selfIntersections = true)
        {
            var arr = new ExactMeshArrangement(meshes) { SelfIntersections = selfIntersections, SelfJoin = selfJoin, SelfJoinTasks = tasks,
                KeepCandidatePairs = true, CandidateBatchSize = batch };
            arr.Compute();
            return arr;
        }

        static string Pieces(ExactMeshArrangement arr)
        {
            return string.Join(";", arr.Output.Select(o => $"{o.Mesh},{o.Source}:" + string.Join(",",
                new[] { o.A, o.B, o.C }.Select(p => arr.Exact(p)).Select(p => $"{p.X}/{p.W},{p.Y}/{p.W},{p.Z}/{p.W}")))
                .OrderBy(x => x, StringComparer.Ordinal));
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void SelfJoin_GivesTheSamePairsAndArrangement(string name)
        {
            List<DMesh3> meshes = Input(name);
            ExactMeshArrangement reference = Run(meshes, false);
            var expected = reference.CandidatePairList.OrderBy(x => x).ToList();
            Assert.Equal(expected.Count, expected.Distinct().Count());
            foreach (var (tasks, batch) in new[] { (1, 1L << 24), (2, 1L << 24), (3, 1L), (7, 1L << 24), (256, 1L), (256, 1L << 24), (100000, 1L << 24) }) {
                ExactMeshArrangement arr = Run(meshes, true, tasks, batch);
                Assert.Equal(expected, arr.CandidatePairList.OrderBy(x => x).ToList());
                Assert.Equal(reference.SelfIntersectingPairs, arr.SelfIntersectingPairs);
                Assert.Equal(reference.IntersectingPairs, arr.IntersectingPairs);
                Assert.Equal(Pieces(reference), Pieces(arr));
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void WithoutSelfIntersections_TheSelfJoinIsNotUsed(string name)
        {
            // only pairs of different meshes: the same with either setting
            List<DMesh3> meshes = Input(name);
            var a = Run(meshes, true, selfIntersections: false).CandidatePairList;
            var b = Run(meshes, false, selfIntersections: false).CandidatePairList;
            Assert.Equal(b, a);
            Assert.Equal(0, Run(meshes, true, selfIntersections: false).SelfIntersectingPairs);
        }

        [Fact]
        public void SelfJoin_SerialEqualsParallel()
        {
            foreach (string name in new[] { "twisted", "grid", "degenerate" }) {
                List<DMesh3> meshes = Input(name);
                List<long> parallel = Run(meshes, true).CandidatePairList, serial;
                gParallel.SerialOnThisThread = true;
                try {
                    serial = Run(meshes, true).CandidatePairList;
                } finally {
                    gParallel.SerialOnThisThread = false;
                }
                Assert.Equal(serial, parallel);
            }
        }

        [Fact]
        public void SelfJoin_PairOrderIsRepeatable()
        {
            List<DMesh3> meshes = Input("twisted");
            List<long> first = Run(meshes, true).CandidatePairList;
            for (int run = 0; run < 10; ++run)
                Assert.Equal(first, Run(meshes, true).CandidatePairList);
        }

        // closed boxes overlap (touching counts, unlike AxisAlignedBox3d.Intersects)
        static bool closed_overlap(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Max.x >= b.Min.x && b.Max.x >= a.Min.x && a.Max.y >= b.Min.y && b.Max.y >= a.Min.y && a.Max.z >= b.Min.z && b.Max.z >= a.Min.z;
        }

        [Fact]
        public void SelfPairs_EveryOverlappingBoxPairOnce()
        {
            // the tree alone, on random boxes of mixed sizes (also touching ones: closed overlap), against all pairs
            var rand = new Random(4);
            foreach (int n in new[] { 0, 1, 2, 8, 9, 17, 300 }) {
                var boxes = new List<AxisAlignedBox3d>();
                for (int i = 0; i < n; ++i) {
                    var lo = new Vector3d(rand.Next(0, 20), rand.Next(0, 20), rand.Next(0, 20));
                    boxes.Add(new AxisAlignedBox3d(lo, lo + new Vector3d(rand.Next(0, 4), rand.Next(0, 4), rand.Next(0, 4))));
                }
                var tree = new TriangleBoxTree(boxes);
                var expected = new List<(int, int)>();
                for (int i = 0; i < n; ++i)
                    for (int j = i + 1; j < n; ++j)
                        if (closed_overlap(boxes[i], boxes[j]))
                            expected.Add((i, j));
                foreach (int minTasks in new[] { 1, 5, 64, 10000 }) {
                    var got = new List<(int, int)>();
                    foreach (Index2i t in tree.SelfPairTasks(minTasks)) {
                        var list = new List<Index2i>();
                        tree.SelfPairs(t, list);
                        got.AddRange(list.Select(p => (Math.Min(p.a, p.b), Math.Max(p.a, p.b))));
                    }
                    Assert.Equal(expected.OrderBy(x => x).ToList(), got.OrderBy(x => x).ToList());
                }
            }
        }

        [Fact]
        public void LinearCoplanarPairs_DefaultsTrue_AndActivatesOnCoplanarBoxes()
        {
            DMesh3 a = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(1.5, 1.5, 1), Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(1.5, 1.5, 1)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            DMesh3 b = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(2.0, 2.0, 1), Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(1.5, 1.5, 1)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            var arr = new ExactMeshArrangement(new List<DMesh3> { a, b }) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = 0 };
            Assert.True(arr.LinearCoplanarPairs);
            arr.Compute();
            Assert.True(arr.UsedLinearCoplanarPairs);
            Assert.True(arr.HasActiveCoplanarPlanes);
        }

        // ---- Tighter bounding volumes for long thin triangles (#2359 Stage 1) ----

        static readonly Quaterniond StripRotation = MakeStripRotation();
        static Quaterniond MakeStripRotation()
        {
            double n = Math.Sqrt(14.0), s = 0.34289780745545134, c = 0.9393727128473789;
            return new Quaterniond(s * 1.0 / n, s * 2.0 / n, s * 3.0 / n, c);
        }

        // Procedural lithophane-like solid: an n x n heightfield top, side walls, and n full-span thin bottom strips,
        // plus optional intersecting spikes across the bottom/top and optional hub fan, then rotated diagonally so the
        // bottom strips' AABBs overlap the entire heightfield (O(T^1.5) without tighter BVs).
        internal static DMesh3 MakeRotatedStripLithophane(int n, bool addIntersections, bool rotate = true)
        {
            var m = new DMesh3();
            int[,] top = new int[n + 1, n + 1];
            double L = 10.0;
            for (int iy = 0; iy <= n; ++iy)
                for (int ix = 0; ix <= n; ++ix) {
                    double x = -0.5 * L + L * ix / n;
                    double y = -0.5 * L + L * iy / n;
                    double z = 0.8 + 0.15 * Math.Sin(3.0 * x / L) * Math.Cos(3.0 * y / L);
                    top[ix, iy] = m.AppendVertex(new Vector3d(x, y, z));
                }
            // top grid triangles (2 * n * n)
            for (int iy = 0; iy < n; ++iy)
                for (int ix = 0; ix < n; ++ix) {
                    m.AppendTriangle(top[ix, iy], top[ix + 1, iy], top[ix + 1, iy + 1]);
                    m.AppendTriangle(top[ix, iy], top[ix + 1, iy + 1], top[ix, iy + 1]);
                }
            // bottom boundary vertices along y = -L/2 and y = +L/2 (full-span thin strips along Y!)
            int[] botS = new int[n + 1], botN = new int[n + 1];
            for (int ix = 0; ix <= n; ++ix) {
                double x = -0.5 * L + L * ix / n;
                botS[ix] = m.AppendVertex(new Vector3d(x, -0.5 * L, 0.0));
                botN[ix] = m.AppendVertex(new Vector3d(x, 0.5 * L, 0.0));
            }
            // full-span thin bottom strip triangles (2 * n long thin strips, aspect ratio ~ n)
            for (int ix = 0; ix < n; ++ix) {
                m.AppendTriangle(botS[ix], botN[ix + 1], botS[ix + 1]);
                m.AppendTriangle(botS[ix], botN[ix], botN[ix + 1]);
            }
            // south & north walls (z = 0 to top)
            for (int ix = 0; ix < n; ++ix) {
                m.AppendTriangle(botS[ix], botS[ix + 1], top[ix + 1, 0]);
                m.AppendTriangle(botS[ix], top[ix + 1, 0], top[ix, 0]);
                m.AppendTriangle(botN[ix + 1], botN[ix], top[ix, n]);
                m.AppendTriangle(botN[ix + 1], top[ix, n], top[ix + 1, n]);
            }
            // west & east walls (fan from bottom corners to side edges)
            for (int iy = 0; iy < n; ++iy) {
                m.AppendTriangle(botS[0], top[0, iy], top[0, iy + 1]);
                m.AppendTriangle(botN[n], top[n, iy + 1], top[n, iy]);
            }
            m.AppendTriangle(botS[0], top[0, n], botN[0]);
            m.AppendTriangle(botS[n], botN[n], top[n, 0]);

            if (addIntersections) {
                // intersecting thin strips + small crossing patches exercising (N,N), (O,N), and (O,O) intersections
                for (int k = 0; k < 4; ++k) {
                    double off = -3.0 + 2.0 * k;
                    int a0 = m.AppendVertex(new Vector3d(off, -0.5 * L, -0.15));
                    int a1 = m.AppendVertex(new Vector3d(off + 0.04, -0.5 * L, -0.15));
                    int a2 = m.AppendVertex(new Vector3d(off + 0.02, 0.5 * L, 0.95));
                    m.AppendTriangle(a0, a1, a2);
                }
                // small crossing triangles near top heightfield ((N,N) intersection)
                int p0 = m.AppendVertex(new Vector3d(-0.5, -0.5, 0.5));
                int p1 = m.AppendVertex(new Vector3d(0.5, -0.5, 0.5));
                int p2 = m.AppendVertex(new Vector3d(0.0, 0.5, 1.3));
                m.AppendTriangle(p0, p1, p2);
            }
            if (rotate)
                MeshTransforms.Rotate(m, Vector3d.Zero, StripRotation);
            return m;
        }

        // Procedural rotated cylinder with nSide tall thin side strips (> 512 outliers to exercise ESC out-out!)
        internal static DMesh3 MakeRotatedThinCylinder(int nSide, bool addCrossStrip)
        {
            var m = new DMesh3();
            double R = 1.0, H = 20.0;
            int[] b = new int[nSide], t = new int[nSide];
            for (int i = 0; i < nSide; ++i) {
                double ang = 2.0 * Math.PI * i / nSide;
                b[i] = m.AppendVertex(new Vector3d(R * Math.Cos(ang), R * Math.Sin(ang), 0));
                t[i] = m.AppendVertex(new Vector3d(R * Math.Cos(ang), R * Math.Sin(ang), H));
            }
            int cb = m.AppendVertex(new Vector3d(0, 0, 0));
            int ct = m.AppendVertex(new Vector3d(0, 0, H));
            for (int i = 0; i < nSide; ++i) {
                int j = (i + 1) % nSide;
                m.AppendTriangle(cb, b[j], b[i]);
                m.AppendTriangle(ct, t[i], t[j]);
                m.AppendTriangle(b[i], b[j], t[j]);
                m.AppendTriangle(b[i], t[j], t[i]);
            }
            // Add a small fine grid patch on one cap so median extent is small and all 2*nSide side strips are outliers!
            int g = 32;
            int[,] grid = new int[g + 1, g + 1];
            for (int iy = 0; iy <= g; ++iy)
                for (int ix = 0; ix <= g; ++ix)
                    grid[ix, iy] = m.AppendVertex(new Vector3d(-0.4 + 0.8 * ix / g, -0.4 + 0.8 * iy / g, H + 0.5));
            for (int iy = 0; iy < g; ++iy)
                for (int ix = 0; ix < g; ++ix) {
                    m.AppendTriangle(grid[ix, iy], grid[ix + 1, iy], grid[ix + 1, iy + 1]);
                    m.AppendTriangle(grid[ix, iy], grid[ix + 1, iy + 1], grid[ix, iy + 1]);
                }
            if (addCrossStrip) {
                // cross-cutting long strips at multiple angles hitting cylinder walls (rich (O,O) intersections)
                for (int k = 0; k < 8; ++k) {
                    double ang = Math.PI * k / 8.0;
                    double c = Math.Cos(ang), s = Math.Sin(ang);
                    int q0 = m.AppendVertex(new Vector3d(-1.5 * c - 0.02 * s, -1.5 * s + 0.02 * c, 0.2));
                    int q1 = m.AppendVertex(new Vector3d(1.5 * c + 0.02 * s, 1.5 * s - 0.02 * c, 0.2));
                    int q2 = m.AppendVertex(new Vector3d(0.0, 0.0, H - 0.2));
                    m.AppendTriangle(q0, q1, q2);
                }
            }
            MeshTransforms.Rotate(m, new Vector3d(0, 0, 0.5 * H), StripRotation);
            return m;
        }

        [Fact]
        public void TighterBV_SplitTriangleBox_CoversTriangleAndShrinksVolume_AndEdgeCases()
        {
            var r = new Random(2359);
            int shrunk = 0;
            for (int i = 0; i < 400; ++i) {
                Vector3d o = i < 200 ? new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble())
                    : new Vector3d(4.5e5 + r.NextDouble(), 5.7e6 + r.NextDouble(), 100 + r.NextDouble());
                Vector3d dir = new Vector3d(0.5 + r.NextDouble(), 0.5 + r.NextDouble(), 0.5 + r.NextDouble()).Normalized;
                Vector3d perp = dir.Cross(new Vector3d(1, -2, 3)).Normalized;
                Vector3d v0 = o, v1 = o + 1e-3 * perp, v2 = o + 10.0 * dir;
                var full = new AxisAlignedBox3d(v0); full.Contain(v1); full.Contain(v2);
                var boxes = new List<AxisAlignedBox3d>();
                var owners = new List<int>();
                OutlierBoxPartition.SplitTriangleBox(v0, v1, v2, full, 16, 42, boxes, owners);
                Assert.True(boxes.Count >= 1 && boxes.Count == owners.Count);
                Assert.All(owners, id => Assert.Equal(42, id));
                double volSum = 0;
                foreach (AxisAlignedBox3d b in boxes) {
                    volSum += b.Volume;
                    Assert.True(b.Min.x >= full.Min.x && b.Max.x <= full.Max.x);
                    Assert.True(b.Min.y >= full.Min.y && b.Max.y <= full.Max.y);
                    Assert.True(b.Min.z >= full.Min.z && b.Max.z <= full.Max.z);
                }
                if (volSum < 0.1 * full.Volume) shrunk++;
                // every sampled barycentric point on T must lie inside at least one emitted slab box
                for (int s = 0; s <= 40; ++s) {
                    double u = s / 40.0;
                    for (int t = 0; t <= 4; ++t) {
                        double w = (1.0 - u) * t / 4.0;
                        double v = 1.0 - u - w;
                        Vector3d p = u * v0 + v * v1 + w * v2;
                        bool covered = false;
                        for (int bi = 0; bi < boxes.Count; ++bi) {
                            AxisAlignedBox3d b = boxes[bi];
                            if (p.x >= b.Min.x && p.x <= b.Max.x && p.y >= b.Min.y && p.y <= b.Max.y && p.z >= b.Min.z && p.z <= b.Max.z) {
                                covered = true; break;
                            }
                        }
                        Assert.True(covered, $"case {i} sample ({u},{v},{w}) not covered by split boxes");
                    }
                }
            }
            Assert.True(shrunk > 350, $"only {shrunk}/400 needles shrank volume >10x");

            // Edge cases: non-finite, zero span, parts <= 1 -> safe fallback to fullBox
            var degBox = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.Zero);
            var outB = new List<AxisAlignedBox3d>(); var outO = new List<int>();
            OutlierBoxPartition.SplitTriangleBox(Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, degBox, 16, 1, outB, outO);
            Assert.Single(outB); Assert.Equal(degBox, outB[0]);

            var nanV = new Vector3d(double.NaN, 0, 0);
            var infBox = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            outB.Clear(); outO.Clear();
            OutlierBoxPartition.SplitTriangleBox(nanV, Vector3d.AxisX, Vector3d.AxisY, infBox, 16, 2, outB, outO);
            Assert.Single(outB); Assert.Equal(infBox, outB[0]);

            // Extreme large coordinates (~1e307 finite span and ~1e308 +inf span): must produce finite covering boxes
            Vector3d big0 = new Vector3d(1e307, 1e307, 1e307), big1 = new Vector3d(1.0001e307, 1e307, 1e307), big2 = new Vector3d(2e307, 2e307, 2e307);
            var bigFull = new AxisAlignedBox3d(big0); bigFull.Contain(big1); bigFull.Contain(big2);
            outB.Clear(); outO.Clear();
            OutlierBoxPartition.SplitTriangleBox(big0, big1, big2, bigFull, 16, 3, outB, outO);
            Assert.True(outB.Count >= 1);
            foreach (AxisAlignedBox3d b in outB) {
                Assert.True(b.Min.x >= bigFull.Min.x && b.Max.x <= bigFull.Max.x && !double.IsInfinity(b.Min.x) && !double.IsInfinity(b.Max.x));
                Assert.True(b.Min.y >= bigFull.Min.y && b.Max.y <= bigFull.Max.y && !double.IsInfinity(b.Min.y) && !double.IsInfinity(b.Max.y));
                Assert.True(b.Min.z >= bigFull.Min.z && b.Max.z <= bigFull.Max.z && !double.IsInfinity(b.Min.z) && !double.IsInfinity(b.Max.z));
            }
            Vector3d infSpan0 = new Vector3d(-1e308, -1e308, 0), infSpan1 = new Vector3d(-1e308, 0, 1e307), infSpan2 = new Vector3d(1e308, 1e308, 1e308);
            var infSpanFull = new AxisAlignedBox3d(infSpan0); infSpanFull.Contain(infSpan1); infSpanFull.Contain(infSpan2);
            outB.Clear(); outO.Clear();
            OutlierBoxPartition.SplitTriangleBox(infSpan0, infSpan1, infSpan2, infSpanFull, 16, 4, outB, outO);
            Assert.Single(outB); Assert.Equal(infSpanFull, outB[0]);

            // Pin SplitPad = 32*u (u = 2^-53) and SplitTiny = 2^-1070, and verify emitted slab boxes apply the full pad
            // (kills M7: scaling SplitPad or pad down by 0.25x below the ~13u*M crossing error bound).
            const double ExpectedU = 1.1102230246251565e-16; // 2^-53
            Assert.Equal(32.0 * ExpectedU, OutlierBoxPartition.SplitPad);
            Assert.Equal(BitConverter.Int64BitsToDouble(16L), OutlierBoxPartition.SplitTiny);
            Vector3d diag0 = new Vector3d(0, 0, 0), diag1 = new Vector3d(1, 1, 1), diag2 = new Vector3d(1, 1, 1);
            var diagFull = new AxisAlignedBox3d(diag0, diag1);
            outB.Clear(); outO.Clear();
            OutlierBoxPartition.SplitTriangleBox(diag0, diag1, diag2, diagFull, 2, 9, outB, outO);
            Assert.Equal(2, outB.Count);
            // At split x = 0.5, exact crossing is (0.5, 0.5, 0.5) so slab 0's Max.y = 0.5 + SplitPad (exact for maxAbs = 1)
            Assert.True(outB[0].Max.y - 0.5 >= 0.99 * OutlierBoxPartition.SplitPad,
                $"expected outward pad >= {OutlierBoxPartition.SplitPad:R}, got {outB[0].Max.y - 0.5:R}");
            Assert.True(0.5 - outB[1].Min.y >= 0.99 * OutlierBoxPartition.SplitPad,
                $"expected outward pad >= {OutlierBoxPartition.SplitPad:R}, got {0.5 - outB[1].Min.y:R}");

            // Exact rational (BigInteger) boundary verification:
            // (a) UTM high-offset needles (kills SplitPad = 0) and (b) subnormal needles ~2^-1060 (kills SplitTiny = 0)
            double sub = BitConverter.Int64BitsToDouble(1L << 14); // 2^-1060 (subnormal)
            var boundaryCases = new (Vector3d a, Vector3d b, Vector3d c)[] {
                (new Vector3d(5e5, 5.7e6, 100.0), new Vector3d(5e5 + 1e-3, 5.7e6 + 2e-3, 100.0 + 3e-3), new Vector3d(5e5 + 13.7, 5.7e6 + 9.3, 107.1)),
                (new Vector3d(-4.2e5, 3.1e6, -2.5e5), new Vector3d(-4.2e5 - 5e-4, 3.1e6 + 7e-4, -2.5e5 + 2e-4), new Vector3d(-4.2e5 + 17.3, 3.1e6 - 11.9, -2.5e5 + 8.7)),
                (new Vector3d(sub, 3 * sub, 5 * sub), new Vector3d(2 * sub, 4 * sub, 5 * sub), new Vector3d(19 * sub, 13 * sub, 11 * sub)),
                (new Vector3d(-17 * sub, 7 * sub, -3 * sub), new Vector3d(-16 * sub, 9 * sub, -3 * sub), new Vector3d(23 * sub, -19 * sub, 15 * sub)),
            };
            foreach (var tc in boundaryCases) {
                var full = new AxisAlignedBox3d(tc.a); full.Contain(tc.b); full.Contain(tc.c);
                outB.Clear(); outO.Clear();
                OutlierBoxPartition.SplitTriangleBox(tc.a, tc.b, tc.c, full, 16, 7, outB, outO);
                double ex = full.Max.x - full.Min.x, ey = full.Max.y - full.Min.y, ez = full.Max.z - full.Min.z;
                int ax = ex >= ey && ex >= ez ? 0 : (ey >= ez ? 1 : 2);
                double lo = full.Min[ax], hi = full.Max[ax], step = (hi - lo) / 16;
                var edges = new (Vector3d p, Vector3d q)[] { (tc.a, tc.b), (tc.b, tc.c), (tc.c, tc.a) };
                for (int p = 1; p < 16; ++p) {
                    double s = lo + step * p;
                    if (s <= lo || s >= hi) continue;
                    foreach (var edge in edges) {
                        double cp = edge.p[ax], cq = edge.q[ax];
                        if (!((cp < s && cq > s) || (cq < s && cp > s))) continue;
                        // Verify in exact rational arithmetic that at least one emitted box covers the exact edge crossing at s
                        bool coveredExact = false;
                        for (int bi = 0; bi < outB.Count; ++bi) {
                            AxisAlignedBox3d bx = outB[bi];
                            if (s < bx.Min[ax] || s > bx.Max[ax]) continue;
                            if (ExactCrossingInInterval(edge.p.x, edge.q.x, cp, cq, s, bx.Min.x, bx.Max.x)
                                && ExactCrossingInInterval(edge.p.y, edge.q.y, cp, cq, s, bx.Min.y, bx.Max.y)
                                && ExactCrossingInInterval(edge.p.z, edge.q.z, cp, cq, s, bx.Min.z, bx.Max.z)) {
                                coveredExact = true;
                                break;
                            }
                        }
                        Assert.True(coveredExact, $"Exact crossing at slab {p} (s={s:R}) not covered by SplitTriangleBox");
                    }
                }
            }
        }

        static void DecomposeDouble(double x, out BigInteger mantissa, out int exp)
        {
            if (x == 0.0) { mantissa = BigInteger.Zero; exp = 0; return; }
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0;
            int rawExp = (int)((bits >> 52) & 0x7FF);
            long frac = bits & 0xFFFFFFFFFFFFFL;
            long m = rawExp == 0 ? frac : (frac | (1L << 52));
            exp = rawExp == 0 ? -1074 : rawExp - 1075;
            mantissa = neg ? -new BigInteger(m) : new BigInteger(m);
        }

        static bool ExactCrossingInInterval(double pj, double qj, double cp, double cq, double s, double bmin, double bmax)
        {
            if (cq < cp) { double t = cp; cp = cq; cq = t; t = pj; pj = qj; qj = t; }
            DecomposeDouble(pj, out BigInteger mp, out int ep);
            DecomposeDouble(qj, out BigInteger mq, out int eq);
            DecomposeDouble(cp, out BigInteger mcp, out int ecp);
            DecomposeDouble(cq, out BigInteger mcq, out int ecq);
            DecomposeDouble(s, out BigInteger ms, out int es);
            DecomposeDouble(bmin, out BigInteger mlo, out int elo);
            DecomposeDouble(bmax, out BigInteger mhi, out int ehi);
            int eCoord = Math.Min(Math.Min(ep, eq), Math.Min(elo, ehi));
            int eSlab = Math.Min(Math.Min(ecp, ecq), es);
            BigInteger P = mp << (ep - eCoord), Q = mq << (eq - eCoord);
            BigInteger Lo = mlo << (elo - eCoord), Hi = mhi << (ehi - eCoord);
            BigInteger Cp = mcp << (ecp - eSlab), Cq = mcq << (ecq - eSlab), S = ms << (es - eSlab);
            BigInteger den = Cq - Cp; // > 0
            BigInteger num = P * den + (S - Cp) * (Q - P);
            return Lo * den <= num && num <= Hi * den;
        }

        [Fact]
        public void TighterBV_GateAndArrangement_BitIdenticalPairLists_AndSignificantWorkReduction()
        {
            DMesh3 m = MakeRotatedStripLithophane(48, addIntersections: true);

            // 1) Place 2: MeshRepairMetrics (both hubList == null via HubDegree = 10000 and hub_join via HubDegree = 8),
            // including n=24 and n=48 work-reduction series, maxPairs=1 / HasSelfIntersections early-stop, and cancellation
            foreach (int sz in new[] { 24, 48 }) {
                DMesh3 ms = sz == 48 ? m : MakeRotatedStripLithophane(sz, addIntersections: true);
                foreach (int hubDeg in new[] { 10000, 8 }) {
                    MeshRepairMetrics.HubDegree = hubDeg;
                    try {
                        // (the reference is the plain join over the world boxes: without the aligned boxes of #2230 step 2 too)
                        OutlierBoxPartition.DisableOnThisThread = ExactMeshAlignedBoxes.DisableOnThisThread = true;
                        List<Index2i> refGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(ms, int.MaxValue);
                        long refWork = MeshRepairMetrics.LastJoinWork;

                        OutlierBoxPartition.DisableOnThisThread = ExactMeshAlignedBoxes.DisableOnThisThread = false;
                        long actBefore = OutlierBoxPartition.LastActivations;
                        List<Index2i> gotGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(ms, int.MaxValue);
                        long gotWork = MeshRepairMetrics.LastJoinWork;
                        Assert.True(OutlierBoxPartition.LastActivations > actBefore, $"sz={sz} hubDeg={hubDeg}: OutlierBoxPartition did not activate");
                        Assert.True(refGate.Count >= 10, $"expected intersections, got {refGate.Count}");
                        Assert.Equal(refGate, gotGate);
                        Assert.True(gotWork < refWork / 2, $"sz={sz} hubDeg={hubDeg}: expected >2x work reduction ({gotWork} vs {refWork})");
                        if (sz == 48) {
                            Assert.True(gotWork < refWork / 3, $"sz=48 hubDeg={hubDeg}: expected >3x work reduction ({gotWork} vs {refWork})");
                            // maxPairs = 1 / HasSelfIntersections early-stop
                            Assert.True(MeshRepairMetrics.HasSelfIntersections(ms));
                            List<Index2i> capped = MeshRepairMetrics.SelfIntersectionPairsAtMost(ms, 1);
                            Assert.True(capped.Count >= 1);
                            var refSet = new HashSet<Index2i>(refGate);
                            foreach (Index2i pr in capped) Assert.Contains(pr, refSet);
                            // pre-cancelled token via HasNewSelfIntersections
                            DMesh3 moved = new DMesh3(ms);
                            int mv = moved.VertexIndices().First();
                            moved.SetVertex(mv, moved.GetVertex(mv) + new Vector3d(1e-6, 0, 0));
                            using (var cts = new CancellationTokenSource()) {
                                cts.Cancel();
                                Assert.False(MeshRepairMetrics.HasNewSelfIntersections(ms, moved, cts.Token));
                            }
                        }
                    } finally {
                        MeshRepairMetrics.HubDegree = 0;
                        OutlierBoxPartition.DisableOnThisThread = ExactMeshAlignedBoxes.DisableOnThisThread = false;
                    }
                }
            }

            // 2) Place 3: ExactMeshArrangement (SelfJoin = true, SelfJoin = false, and cross-mesh boolean)
            List<long> refPairs, gotPairs;
            string refPieces, gotPieces;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                ExactMeshArrangement refArr = Run(new List<DMesh3> { new DMesh3(m) }, selfJoin: true);
                refPairs = refArr.CandidatePairList.OrderBy(x => x).ToList();
                refPieces = Pieces(refArr);
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }
            long actArr = OutlierBoxPartition.LastActivations;
            ExactMeshArrangement gotArr = Run(new List<DMesh3> { new DMesh3(m) }, selfJoin: true);
            Assert.True(OutlierBoxPartition.LastActivations > actArr, "ExactMeshArrangement self_pairs did not activate OutlierBoxPartition");
            gotPairs = gotArr.CandidatePairList.OrderBy(x => x).ToList();
            gotPieces = Pieces(gotArr);
            Assert.Equal(refPairs, gotPairs);
            Assert.Equal(refPieces, gotPieces);

            // SelfJoin = false (exercises candidates() QueryAgainstAxes)
            ExactMeshArrangement gotNoSelfJoin = Run(new List<DMesh3> { new DMesh3(m) }, selfJoin: false);
            Assert.Equal(refPairs, gotNoSelfJoin.CandidatePairList.OrderBy(x => x).ToList());

            // Cross-mesh boolean (rotated lithophane vs box: exercises cross-mesh candidates() QueryAgainstAxes).
            // For ma != mb, separated(T, U) tests only the two triangle planes, whereas BoxApart also tests T's
            // three in-plane edge normals against U's box, so gotCross is a subset of refCross while the exact
            // intersecting pair count and output arrangement pieces are bit-identical.
            DMesh3 cutter = Box(new Vector3d(-2, -2, -1), new Vector3d(2, 2, 2));
            ExactMeshArrangement refCrossArr, gotCrossArr;
            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refCrossArr = Run(new List<DMesh3> { new DMesh3(m), new DMesh3(cutter) }, selfJoin: true);
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }
            gotCrossArr = Run(new List<DMesh3> { new DMesh3(m), new DMesh3(cutter) }, selfJoin: true);
            var refCrossSet = new HashSet<long>(refCrossArr.CandidatePairList);
            foreach (long pr in gotCrossArr.CandidatePairList)
                Assert.Contains(pr, refCrossSet);
            Assert.Equal(refCrossArr.IntersectingPairs, gotCrossArr.IntersectingPairs);
            Assert.Equal(Pieces(refCrossArr), Pieces(gotCrossArr));

            // Culled self_pairs_partitioned path (map != null): ExactMeshBoolean Intersection & Difference activate CullOutsideOf
            DMesh3 closedLitho = MakeRotatedStripLithophane(32, addIntersections: false);
            DMesh3 smallCutter = Box(new Vector3d(-1.2, -1.2, -0.5), new Vector3d(1.2, 1.2, 1.5));
            foreach (var op in new[] { ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference }) {
                DMesh3 refBoolRes, gotBoolRes;
                OutlierBoxPartition.DisableOnThisThread = true;
                try {
                    var ebRef = new ExactMeshBoolean(new DMesh3(closedLitho), new DMesh3(smallCutter), op);
                    Assert.True(ebRef.Compute(), ebRef.Error);
                    refBoolRes = ebRef.Result;
                } finally {
                    OutlierBoxPartition.DisableOnThisThread = false;
                }
                var ebGot = new ExactMeshBoolean(new DMesh3(closedLitho), new DMesh3(smallCutter), op);
                Assert.True(ebGot.Compute(), ebGot.Error);
                gotBoolRes = ebGot.Result;
                Assert.Equal("", MeshRobustRepair.NotCleanReason(gotBoolRes));
                Assert.Equal(refBoolRes.VertexCount, gotBoolRes.VertexCount);
                Assert.Equal(refBoolRes.TriangleCount, gotBoolRes.TriangleCount);
                for (int vid = 0; vid < refBoolRes.MaxVertexID; ++vid) {
                    Assert.Equal(refBoolRes.IsVertex(vid), gotBoolRes.IsVertex(vid));
                    if (refBoolRes.IsVertex(vid))
                        Assert.Equal(refBoolRes.GetVertex(vid), gotBoolRes.GetVertex(vid));
                }
            }
            // Directly verify map != null inside self_pairs_partitioned with explicit CullOutsideOf
            var culledRef = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m), new DMesh3(smallCutter) }) {
                SelfIntersections = true, SelfJoin = true, KeepCandidatePairs = true, LinearCoplanarPairs = false,
                CullOutsideOf = new[] { 1 }, CullTest = (mi, ti) => true
            };
            var culledGot = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m), new DMesh3(smallCutter) }) {
                SelfIntersections = true, SelfJoin = true, KeepCandidatePairs = true, LinearCoplanarPairs = false,
                CullOutsideOf = new[] { 1 }, CullTest = (mi, ti) => true
            };
            OutlierBoxPartition.DisableOnThisThread = true;
            try { culledRef.Compute(); } finally { OutlierBoxPartition.DisableOnThisThread = false; }
            long actCulled = OutlierBoxPartition.LastActivations;
            culledGot.Compute();
            Assert.True(culledGot.CulledCount > 0, "expected CullOutsideOf to cull triangles");
            Assert.True(OutlierBoxPartition.LastActivations > actCulled, "expected OutlierBoxPartition to activate on map != null");
            Assert.Equal(culledRef.IntersectingPairs, culledGot.IntersectingPairs);
            Assert.Equal(Pieces(culledRef), Pieces(culledGot));
        }

        [Fact]
        public void TighterBV_LargeOutlierSet_EscOutlierOutlier_BitIdenticalAndNoDuplicates()
        {
            // 320 side quads = 640 rotated thin side strips (> EscSplitFrom = 512) -> activates ESC out-out path!
            DMesh3 cyl = MakeRotatedThinCylinder(320, addCrossStrip: true);
            List<Index2i> refGate, gotGate;
            List<long> refArr, gotArr;

            OutlierBoxPartition.DisableOnThisThread = true;
            try {
                refGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                refArr = Run(new List<DMesh3> { new DMesh3(cyl) }, selfJoin: true).CandidatePairList.OrderBy(x => x).ToList();
            } finally {
                OutlierBoxPartition.DisableOnThisThread = false;
            }

            long actBefore = OutlierBoxPartition.LastActivations;
            gotGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
            Assert.True(OutlierBoxPartition.LastActivations > actBefore);
            Assert.True(OutlierBoxPartition.LastOutlierCount > OutlierBoxPartition.EscSplitFrom,
                $"expected >{OutlierBoxPartition.EscSplitFrom} outliers to exercise ESC out-out, got {OutlierBoxPartition.LastOutlierCount}");
            Assert.True(refGate.Count >= 20, $"expected cylinder-strip intersections, got {refGate.Count}");
            Assert.Equal(refGate, gotGate);
            Assert.Equal(gotGate.Count, gotGate.Distinct().Count());

            gotArr = Run(new List<DMesh3> { new DMesh3(cyl) }, selfJoin: true).CandidatePairList;
            Assert.Equal(gotArr.Count, gotArr.Distinct().Count());
            Assert.Equal(refArr, gotArr.OrderBy(x => x).ToList());

            // Determinism on outCount = 640 (>= 256 parallel TryBuild & > 512 ESC dedup/Array.Sort):
            // forced parallel handover vs forward serial vs reverse serial must match bit-for-bit
            List<Index2i> parGate, serGate, revGate;
            List<long> parArr, serArr, revArr;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try {
                parGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                parArr = Run(new List<DMesh3> { new DMesh3(cyl) }, selfJoin: true).CandidatePairList;
            } finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
            gParallel.SerialOnThisThread = true;
            try {
                serGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                serArr = Run(new List<DMesh3> { new DMesh3(cyl) }, selfJoin: true).CandidatePairList;
            } finally { gParallel.SerialOnThisThread = false; }
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try {
                revGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cyl, int.MaxValue);
                revArr = Run(new List<DMesh3> { new DMesh3(cyl) }, selfJoin: true).CandidatePairList;
            } finally { gParallel.SerialOrderOnThisThread = 0; gParallel.SerialOnThisThread = false; }
            Assert.Equal(parGate, serGate);
            Assert.Equal(parGate, revGate);
            Assert.Equal(parArr, serArr);
            Assert.Equal(parArr, revArr);

            // Gate hub_join Kind=1 with partN (O > 512 ESC sub-boxes -> exercises QueryOutliers seenStamp dedup, M10):
            // attach a 10-triangle hub fan cutting through multiple ESC sub-boxes of the rotated cylinder walls.
            DMesh3 cylHub = new DMesh3(cyl);
            int hubV = cylHub.AppendVertex(StripRotation * (new Vector3d(-1.5, -1.5, 1.0) - new Vector3d(0, 0, 10.0)) + new Vector3d(0, 0, 10.0));
            for (int k = 0; k < 10; ++k) {
                double z = 2.0 + 1.6 * k;
                Vector3d p1 = StripRotation * (new Vector3d(1.5, 1.5, z) - new Vector3d(0, 0, 10.0)) + new Vector3d(0, 0, 10.0);
                Vector3d p2 = StripRotation * (new Vector3d(1.5, 1.4, z + 0.5) - new Vector3d(0, 0, 10.0)) + new Vector3d(0, 0, 10.0);
                int a = cylHub.AppendVertex(p1), b = cylHub.AppendVertex(p2);
                cylHub.AppendTriangle(hubV, a, b);
            }
            MeshRepairMetrics.HubDegree = 8;
            try {
                List<Index2i> refHubGate, gotHubGate;
                OutlierBoxPartition.DisableOnThisThread = true;
                refHubGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cylHub, int.MaxValue);
                OutlierBoxPartition.DisableOnThisThread = false;
                gotHubGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(cylHub, int.MaxValue);
                Assert.True(MeshRepairMetrics.LastJoinHubs > 0, "expected hub_join to activate");
                Assert.True(OutlierBoxPartition.LastOutlierCount > OutlierBoxPartition.EscSplitFrom,
                    $"expected ESC outliers in hub_join partN, got {OutlierBoxPartition.LastOutlierCount}");
                Assert.Equal(gotHubGate.Count, gotHubGate.Distinct().Count());
                Assert.Equal(refHubGate, gotHubGate);
            } finally {
                MeshRepairMetrics.HubDegree = 0;
                OutlierBoxPartition.DisableOnThisThread = false;
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+ExactBooleanPairSearchTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class ExactBooleanPairSearchTests
            {
                [Fact]
                public void TighterBV_QueryAgainstAxes_PrunesAtNodeLevel()
                {
                    // All 8,192 leaf boxes lie in [0.8, 0.9] x [0.1, 0.2] x [0.1, 0.2], so the root node's AABB overlaps
                    // the diagonal query triangle's AABB [0, 1]^3 while BoxApart(triangle, rootBox) is true.
                    // With node-level BoxApart, QueryAgainstAxes exits at the root in O(1); without it (M6), it descends
                    // every internal node and evaluates BoxApart on all 8,192 leaves (slower than plain Query).
                    const int N = 8192;
                    var boxes = new List<AxisAlignedBox3d>(N);
                    var r = new Random(2359);
                    for (int i = 0; i < N; ++i) {
                        double x = 0.8 + 0.09 * r.NextDouble();
                        double y = 0.1 + 0.09 * r.NextDouble();
                        double z = 0.1 + 0.09 * r.NextDouble();
                        boxes.Add(new AxisAlignedBox3d(new Vector3d(x, y, z), new Vector3d(x + 0.005, y + 0.005, z + 0.005)));
                    }
                    var tree = new TriangleBoxTree(boxes);
                    Vector3d v0 = new Vector3d(0, 0, 0), v1 = new Vector3d(1, 1, 1), v2 = new Vector3d(0.001, 0, 0);
                    var qBox = new AxisAlignedBox3d(v0); qBox.Contain(v1); qBox.Contain(v2);
                    var axes = new double[TriangleSeparatingAxes.Stride];
                    TriangleSeparatingAxes.Compute(v0, v1, v2, axes, 0);

                    var hits = new List<int>();
                    // Warmup JIT
                    tree.Query(qBox, hits);
                    Assert.Equal(N, hits.Count);
                    hits.Clear();
                    tree.QueryAgainstAxes(qBox, axes, 0, hits);
                    Assert.Empty(hits);

                    // the pruned query takes microseconds, so one preemption would decide a single measurement: the fastest of 5 samples of each side counts
                    const int Reps = 200;
                    long plain = long.MaxValue, pruned = long.MaxValue;
                    for (int round = 0; round < 5; ++round) {
                        var swPlain = System.Diagnostics.Stopwatch.StartNew();
                        for (int rep = 0; rep < Reps; ++rep) { hits.Clear(); tree.Query(qBox, hits); }
                        swPlain.Stop();

                        var swAxes = System.Diagnostics.Stopwatch.StartNew();
                        for (int rep = 0; rep < Reps; ++rep) { hits.Clear(); tree.QueryAgainstAxes(qBox, axes, 0, hits); }
                        swAxes.Stop();

                        Assert.Empty(hits);
                        plain = Math.Min(plain, swPlain.ElapsedTicks);
                    pruned = Math.Min(pruned, swAxes.ElapsedTicks);
                    }
                    Assert.True(pruned * 10 < plain,
                        $"expected node-level BoxApart pruning to be >10x faster than full AABB Query (it took {(double)pruned / plain:G3} of the time)");
                }
            }
        }

        [Fact]
        public void TighterBV_Determinism_SerialEqualsParallel_Reuse_AndSimilarityAll()
        {
            DMesh3 m = MakeRotatedStripLithophane(24, addIntersections: true);

            // 1) Determinism: forced parallel handover vs forward serial vs reverse serial
            List<long> parPairs, serPairs, revPairs;
            List<Index2i> parGate, serGate, revGate;
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try {
                parGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue);
                parPairs = Run(new List<DMesh3> { new DMesh3(m) }, selfJoin: true).CandidatePairList;
            } finally {
                gParallel.SmallLoopBudgetTicksOnThisThread = 0;
            }
            gParallel.SerialOnThisThread = true;
            try {
                serGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue);
                serPairs = Run(new List<DMesh3> { new DMesh3(m) }, selfJoin: true).CandidatePairList;
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try {
                revGate = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue);
                revPairs = Run(new List<DMesh3> { new DMesh3(m) }, selfJoin: true).CandidatePairList;
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
            Assert.Equal(parGate, serGate);
            Assert.Equal(parGate, revGate);
            Assert.Equal(parPairs, serPairs);
            Assert.Equal(parPairs, revPairs);

            // 2) Reuse: Compute() twice on the same ExactMeshArrangement gives identical pair lists
            var reuseArr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m) }) { SelfIntersections = true, SelfJoin = true, KeepCandidatePairs = true };
            reuseArr.Compute();
            var first = new List<long>(reuseArr.CandidatePairList);
            reuseArr.Compute();
            Assert.Equal(first, reuseArr.CandidatePairList);

            // 3) Similarity.All(): exact 2^k frames produce bit-identical pair lists; all frames match reference (DisableOnThisThread)
            DMesh3 closedStrip = MakeRotatedStripLithophane(20, addIntersections: false);
            DMesh3 box = Box(new Vector3d(-2, -2, -1), new Vector3d(2, 2, 2));
            ExactMeshBoolean refBool = new ExactMeshBoolean(new DMesh3(closedStrip), new DMesh3(box), ExactMeshBoolean.Operations.Union);
            Assert.True(refBool.Compute(), refBool.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refBool.Result));

            foreach (Similarity s in Similarity.All()) {
                DMesh3 sa = Invariance.Transformed(closedStrip, s);
                DMesh3 sb = Invariance.Transformed(box, s);
                List<Index2i> refG, gotG;
                OutlierBoxPartition.DisableOnThisThread = true;
                try { refG = MeshRepairMetrics.SelfIntersectionPairsAtMost(sa, int.MaxValue); }
                finally { OutlierBoxPartition.DisableOnThisThread = false; }
                long actSim = OutlierBoxPartition.LastActivations;
                gotG = MeshRepairMetrics.SelfIntersectionPairsAtMost(sa, int.MaxValue);
                Assert.Equal(refG, gotG);
                if (s.IsExact)
                    Assert.True(OutlierBoxPartition.LastActivations > actSim, $"{s.Name}: OutlierBoxPartition did not activate");

                var eb = new ExactMeshBoolean(sa, sb, ExactMeshBoolean.Operations.Union);
                Assert.True(eb.Compute(), $"{s.Name}: {eb.Error}");
                Assert.True(eb.Result.TriangleCount > 0 && eb.Result.IsClosed() && Invariance.AllFinite(eb.Result), s.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(eb.Result));
                if (s.IsExact) {
                    Assert.Equal(refBool.Result.TriangleCount, eb.Result.TriangleCount);
                    Assert.Equal(refBool.Result.VertexCount, eb.Result.VertexCount);
                    foreach (int vid in refBool.Result.VertexIndices())
                        Assert.Equal(s.Apply(refBool.Result.GetVertex(vid)), eb.Result.GetVertex(vid));
                }
            }
        }
    }
}
