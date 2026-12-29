using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2230 step 2: boxes in a frame aligned to the mesh (ExactMeshAlignedBoxes) in the self-pair searches of the arrangement, the
    /// metrics and the rounding. The pairs must be those of the world boxes; the box must contain the exact one.
    /// </summary>
    public class AlignedBoxesTests : IDisposable
    {
        public AlignedBoxesTests() { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = true; }
        public void Dispose()
        {
            MeshRoundingRepair.NoLocalFirstSearchOnThisThread = false;
            ExactMeshAlignedBoxes.DisableOnThisThread = ExactMeshAlignedBoxes.ForceOnThisThread = false;
        }

        static T With<T>(bool aligned, Func<T> f)
        {
            ExactMeshAlignedBoxes.DisableOnThisThread = aligned == false;
            ExactMeshAlignedBoxes.ForceOnThisThread = aligned;
            long before = ExactMeshAlignedBoxes.Activations;
            try {
                T result = f();
                Assert.Equal(aligned, ExactMeshAlignedBoxes.Activations > before);
                return result;
            } finally {
                ExactMeshAlignedBoxes.DisableOnThisThread = ExactMeshAlignedBoxes.ForceOnThisThread = false;
            }
        }

        // a tilted cylinder with fan caps, and triangles that cut the caps, the wall and each other; every eighth touches a wall
        // vertex by position only
        static DMesh3 Cut(int slices, double degrees, int cutters)
        {
            DMesh3 m = TiltedFanSelfJoinTests.Cylinder(slices, degrees);
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees);
            var random = new Random(5);
            for (int i = 0; i < cutters; ++i) {
                double a = 2 * Math.PI * random.NextDouble(), r = 12 * random.NextDouble(), z = 60 * random.NextDouble() - 5;
                var c = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                Vector3d p = q * c;
                if (i % 8 == 0) p = m.GetVertex(random.Next(2 * slices));
                m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(q * (c + new Vector3d(3 * random.NextDouble(), 2, 4 * random.NextDouble()))),
                    m.AppendVertex(q * (c + new Vector3d(-1, 3 * random.NextDouble(), 6 * random.NextDouble() - 3))));
            }
            return m;
        }

        // the wall alone: no hub, so the plain join
        static DMesh3 Wall(int slices, double degrees, int cutters)
        {
            DMesh3 m = Cut(slices, degrees, cutters);
            for (int t = 4 * slices - 1; t >= 0; --t)
                if (t % 4 >= 2) m.RemoveTriangle(t, true);
            return new DMesh3(m, true);
        }

        static List<long> ArrangementPairs(DMesh3 m)
        {
            var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m) }) {
                SelfIntersections = true, SelfJoin = true, KeepCandidatePairs = true, LinearCoplanarPairs = false
            };
            arr.Compute();
            List<long> first = arr.CandidatePairList.OrderBy(x => x).ToList();
            arr.Compute();
            Assert.Equal(first, arr.CandidatePairList.OrderBy(x => x).ToList());        // (reuse)
            Assert.Equal(first.Count, first.Distinct().Count());
            return first;
        }

        static string Rounding(DMesh3 m, bool touch)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, MaxPairTests = 20000, PairTestsDefectScale = 0, SharedPositionsTouch = touch };
            r.Apply();
            return r.InitialIntersections + " " + r.RemainingIntersections + " " + r.Collapses + " " + r.Flips + " " + r.Moves + "\n" + RoundingDirtyTreeTests.Print(r.Mesh);
        }

        [Theory]
        [InlineData(true, 37)]
        [InlineData(true, 0)]
        [InlineData(false, 37)]
        [InlineData(false, 90)]
        public void SamePairsAsWorldBoxes(bool hubs, double degrees)
        {
            DMesh3 m = hubs ? Cut(200, degrees, 240) : Wall(200, degrees, 240);
            List<long> pairs = With(false, () => ArrangementPairs(m));
            Assert.True(pairs.Count > 200, $"{pairs.Count} pairs");
            Assert.Equal(pairs, With(true, () => ArrangementPairs(m)));

            List<Index2i> meet = With(false, () => MeshRepairMetrics.SelfIntersectionPairs(m));
            Assert.True(meet.Count > 200, $"{meet.Count} pairs");
            Assert.Equal(meet, With(true, () => MeshRepairMetrics.SelfIntersectionPairs(m)));
            foreach (bool touch in new[] { false, true })
                Assert.Equal(With(false, () => Rounding(m, touch)), With(true, () => Rounding(m, touch)));
        }

        // a closed pipe without hubs, tilted: its wall triangles are long and thin (a thin wall, so that the triangles of the end
        // rings are not: those lie in all directions, and no frame fits them all)
        static DMesh3 Pipe(int slices)
        {
            var m = new DMesh3();
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37);
            for (int i = 0; i < slices; ++i) {
                double a = 2 * Math.PI * i / slices;
                for (int k = 0; k < 4; ++k) {
                    double r = k == 0 || k == 3 ? 10 : 9.9;
                    m.AppendVertex(q * new Vector3d(r * Math.Cos(a), r * Math.Sin(a), k < 2 ? 0 : 50));
                }
            }
            for (int i = 0; i < slices; ++i)
                for (int k = 0; k < 4; ++k) {
                    int j = (i + 1) % slices, l = (k + 1) % 4;
                    m.AppendTriangle(4 * i + k, 4 * i + l, 4 * j + l);
                    m.AppendTriangle(4 * i + k, 4 * j + l, 4 * j + k);
                }
            return m;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Rounding_WorkOfATiltedPipe_IsNotQuadratic(bool exactGiven)
        {
            // the pairs of boxes that meet. With ExactVertexF (no vertex is exact) the search in which every triangle asks counts those apart along
            // an axis; without it the one of MeshRepairMetrics counts them all
            Func<int, long> work = slices => {
                DMesh3 m = Pipe(slices);
                Assert.True(m.IsClosed());
                var r = new MeshRoundingRepair(m) { SharedPositionsTouch = exactGiven };
                if (exactGiven) r.ExactVertexF = v => false;
                Assert.True(r.Apply());
                Assert.Equal(0, r.InitialIntersections);
                Assert.Equal(8 * slices, r.Mesh.TriangleCount);
                Assert.Equal(1, r.FullPairSearches);
                return exactGiven ? r.AxisApartPairs : gs.MeshRepairMetrics.LastJoinWork;
            };
            // (without CloseLayerPairs, which leaves most of these pairs out also with the world boxes)
            CloseLayerPairs.DisableOnThisThread = true;
            try {
                long w1 = work(500), w2 = work(1000);
                Assert.True(w2 < 2.8 * w1 && w2 < 100 * 8000, $"{w1} -> {w2}");
                long world = With(false, () => work(1000));
                Assert.True(world > 5 * w2, $"{world} with the world boxes, {w2} aligned");
            } finally { CloseLayerPairs.DisableOnThisThread = false; }
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void Rounding_WithoutHubs_Similarities_SameResultAsWorldBoxes(string name)
        {
            DMesh3 m = Wall(120, 37, 60);
            Similarity s = Similarity.ByName(name);
            DMesh3 t = Invariance.Transformed(m, s);
            string aligned = With(true, () => Rounding(t, true));
            Assert.Equal(With(false, () => Rounding(t, true)), aligned);
            if (s.IsExact)
                Assert.Equal(With(true, () => Rounding(m, true)).Split('\n')[0], aligned.Split('\n')[0]);
        }

        [Fact]
        public void Rounding_WithoutHubs_SkipsTheExactTriangles_SamePairsAsTheFullSearch()
        {
            // the wall is clean and its vertices are exact, those of the cutters are not: only the cutters ask the tree.
            // The check compares the search with one that tests every pair on the world boxes, and throws if they differ
            DMesh3 m = Wall(300, 37, 240);
            Func<string> run = () => {
                var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, SharedPositionsTouch = true, ExactVertexF = v => v < 600 };
                long before = ExactMeshAlignedBoxes.Activations;
                MeshRoundingRepair.CheckOnThisThread = true;
                try { r.Apply(); } finally { MeshRoundingRepair.CheckOnThisThread = false; }
                Assert.Equal(ExactMeshAlignedBoxes.ForceOnThisThread, ExactMeshAlignedBoxes.Activations > before);
                Assert.Equal(600, r.SkippedExactQueries);
                Assert.Equal(1, r.FullPairSearches);
                Assert.True(r.InitialIntersections > 200, $"{r.InitialIntersections} pairs");
                int first = r.InitialIntersections;
                r.Apply();                                          // (reuse: the exact flags hold for the first Apply only)
                Assert.Equal(first, r.InitialIntersections);
                return first.ToString();
            };
            Assert.Equal(With(false, run), With(true, run));
        }

        [Fact]
        public void Rounding_WithoutHubs_AfterTheMeshMoved_SearchesNewBoxes()
        {
            // the cutters (from vertex 600 on) start far from the wall and each other and move into it: boxes of the first search
            // would miss their pairs
            DMesh3 m = Wall(300, 37, 240), apart = new DMesh3(m);
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a >= 600)
                    for (int j = 0; j < 3; ++j) apart.SetVertex(tv[j], m.GetVertex(tv[j]) + new Vector3d(200 + 50 * t, 0, 0));
            }
            var r = new MeshRoundingRepair(apart) { MaxPasses = 0, SharedPositionsTouch = true };
            With(true, () => r.Apply());
            Assert.Equal(0, r.InitialIntersections);
            foreach (int v in m.VertexIndices()) r.Mesh.SetVertex(v, m.GetVertex(v));
            With(true, () => r.Apply());
            int again = r.InitialIntersections;
            var fresh = new MeshRoundingRepair(new DMesh3(r.Mesh)) { MaxPasses = 0, SharedPositionsTouch = true };
            With(false, () => fresh.Apply());
            Assert.True(again > 200, $"{again} pairs");
            Assert.Equal(fresh.InitialIntersections, again);
        }

        [Fact]
        public void Rounding_WithoutHubs_SerialParallelReversed_SameResult()
        {
            DMesh3 m = Wall(200, 37, 120);
            Func<string> run = () => With(true, () => Rounding(m, true));
            string serial, reversed, parallel;
            gParallel.SerialOnThisThread = true;
            try {
                serial = run();
                gParallel.SerialOrderOnThisThread = -1;
                reversed = run();
            } finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try { parallel = run(); } finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
            Assert.Equal(serial, reversed);
            Assert.Equal(serial, parallel);
            Assert.Equal(serial, run());
        }

        // two crossing cylinders in one mesh: it intersects itself, and with hubs the fans of one cross those of the other
        static DMesh3 Crossing(int slices)
        {
            DMesh3 m = TiltedFanSelfJoinTests.Cylinder(slices, 37), b = new DMesh3(m);
            var q = new Quaterniond(new Vector3d(3, -1, 1).Normalized, 50);
            foreach (int v in b.VertexIndices())
                b.SetVertex(v, q * (b.GetVertex(v) - new Vector3d(1, 2, 3)) + new Vector3d(2, 1, 2));
            MeshEditor.Append(m, b);
            return m;
        }

        [Fact]
        public void CrossingFans_SamePairsAsWorldBoxes()
        {
            DMesh3 m = Crossing(150);
            List<long> pairs = With(false, () => ArrangementPairs(m));
            Assert.True(pairs.Count > 200, $"{pairs.Count} pairs");
            Assert.Equal(pairs, With(true, () => ArrangementPairs(m)));
            Assert.Equal(With(false, () => MeshRepairMetrics.SelfIntersectionPairs(m)), With(true, () => MeshRepairMetrics.SelfIntersectionPairs(m)));
            Assert.Equal(With(false, () => Rounding(m, true)), With(true, () => Rounding(m, true)));
        }

        [Theory]
        [InlineData(50, ExactMeshBoolean.Operations.Difference)]        // (no vertex of degree 64: the plain join)
        [InlineData(50, ExactMeshBoolean.Operations.Intersection)]
        [InlineData(150, ExactMeshBoolean.Operations.Difference)]       // (the join with hubs)
        [InlineData(150, ExactMeshBoolean.Operations.Intersection)]
        public void CulledTriangles_SameResultAsWorldBoxes(int slices, ExactMeshBoolean.Operations operation)
        {
            // the other solid covers one end only: the triangles far from it are culled, so the boxes are of a part of the mesh
            // (a Difference culls the triangles of the second mesh outside the first)
            DMesh3 a = Crossing(slices), b = TiltedFanSelfJoinTests.Cylinder(40, 90, 12);
            if (operation == ExactMeshBoolean.Operations.Difference)
                (a, b) = (b, a);
            Func<string> run = () => {
                var op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), operation);
                op.Compute();
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
                Assert.True(op.Arrangement.CulledCount > 0);
                return RoundingDirtyTreeTests.Print(op.Result);
            };
            Assert.Equal(With(false, run), With(true, run));
        }

        [Fact]
        public void ContactsThatOnlyTouch_AreFound()
        {
            // a fan and, at every rim vertex, a triangle that meets it there only, by position: the boxes touch or miss by rounding
            for (int k = 0; k < 40; ++k) {
                var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 7.3 * k + 1);
                var m = new DMesh3();
                int c = m.AppendVertex(q * new Vector3d(100, 0, 0));
                var rim = new List<int>();
                for (int i = 0; i < 80; ++i)
                    rim.Add(m.AppendVertex(q * new Vector3d(100 + Math.Cos(i * Math.PI / 40), Math.Sin(i * Math.PI / 40), 0)));
                for (int i = 0; i < 80; ++i)
                    m.AppendTriangle(c, rim[i], rim[(i + 1) % 80]);
                for (int i = 0; i < 80; ++i) {
                    double a = i * Math.PI / 40;
                    m.AppendTriangle(m.AppendVertex(m.GetVertex(rim[i])), m.AppendVertex(q * new Vector3d(100 + 2 * Math.Cos(a), 2 * Math.Sin(a), 1)),
                        m.AppendVertex(q * new Vector3d(100 + 2 * Math.Cos(a), 2 * Math.Sin(a), 2)));
                }
                List<Index2i> world = With(false, () => MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.True(world.Count >= 160, $"{world.Count}");
                Assert.Equal(world, With(true, () => MeshRepairMetrics.SelfIntersectionPairs(m)));
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void Similarities_SamePairsAsWorldBoxes(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Cut(120, 37, 60), t = Invariance.Transformed(m, s);
            List<long> pairs = With(true, () => ArrangementPairs(t));
            Assert.Equal(With(false, () => ArrangementPairs(t)), pairs);
            List<Index2i> meet = With(true, () => MeshRepairMetrics.SelfIntersectionPairs(t));
            Assert.Equal(With(false, () => MeshRepairMetrics.SelfIntersectionPairs(t)), meet);
            if (s.IsExact) {
                Assert.Equal(With(true, () => ArrangementPairs(m)), pairs);
                Assert.Equal(With(true, () => MeshRepairMetrics.SelfIntersectionPairs(m)), meet);
            }
        }

        [Fact]
        public void SerialParallelReversed_SamePairs()
        {
            DMesh3 m = Cut(200, 37, 120);
            Func<string> run = () => With(true, () => string.Join(",", ArrangementPairs(m)) + string.Join(",", MeshRepairMetrics.SelfIntersectionPairs(m)) + Rounding(m, true));
            string serial, reversed, parallel;
            gParallel.SerialOnThisThread = true;
            try {
                serial = run();
                gParallel.SerialOrderOnThisThread = -1;
                reversed = run();
            } finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
            gParallel.SmallLoopBudgetTicksOnThisThread = 1;
            try { parallel = run(); } finally { gParallel.SmallLoopBudgetTicksOnThisThread = 0; }
            Assert.Equal(serial, reversed);
            Assert.Equal(serial, parallel);
            Assert.Equal(serial, run());
        }

        [Fact]
        public void Boolean_TiltedCylinder_SameResultAndClean()
        {
            DMesh3 a = TiltedFanSelfJoinTests.Cylinder(600, 37), b = new DMesh3(a);
            MeshTransforms.Translate(b, new Vector3d(4, 3, 2));
            Func<DMesh3> run = () => {
                var op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union);
                op.Compute();
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
                return op.Result;
            };
            DMesh3 world = With(false, run);
            long before = ExactMeshAlignedBoxes.Activations;
            DMesh3 plain = run();       // (2400 triangles: used without the hook too)
            Assert.True(ExactMeshAlignedBoxes.Activations > before);
            Assert.Equal(RoundingDirtyTreeTests.Print(world), RoundingDirtyTreeTests.Print(plain));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(plain));
        }

        [Fact]
        public void Arrangement_WorkOfATiltedCylinder_IsNotQuadratic()
        {
            Func<int, long> work = slices => {
                var arr = new ExactMeshArrangement(new List<DMesh3> { TiltedFanSelfJoinTests.Cylinder(slices, 37) }) { SelfIntersections = true, SelfJoin = true };
                arr.Compute();
                Assert.Equal(2, arr.SelfJoinHubs);
                return arr.SelfJoinBoxPairs;
            };
            long w1 = work(500), w2 = work(1000);
            Assert.True(w2 < 2.8 * w1 && w2 < 100 * 4000, $"{w1} -> {w2}");
            long world = With(false, () => work(1000));
            Assert.True(world > 5 * w2, $"{world} with the world boxes, {w2} aligned");
        }

        // whether the searches would use aligned boxes for this mesh (without the partition, which some of them ask first)
        static bool Used(DMesh3 m)
        {
            List<Triangle3d> tris = m.TriangleIndices().Select(t => new Triangle3d(m.GetTriVertex(t, 0), m.GetTriVertex(t, 1), m.GetTriVertex(t, 2))).ToList();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (Triangle3d t in tris) {
                var b = new AxisAlignedBox3d(t.V0); b.Contain(t.V1); b.Contain(t.V2);
                boxes.Add(b);
            }
            return ExactMeshAlignedBoxes.TryBuild(boxes, (int i, out Vector3d v0, out Vector3d v1, out Vector3d v2) => { v0 = tris[i].V0; v1 = tris[i].V1; v2 = tris[i].V2; }, out _) != null;
        }

        [Fact]
        public void TightBoxes_AreLeftAlone()
        {
            var sphere = new Sphere3Generator_NormalizedCube() { Radius = 10, EdgeVertices = 40 }.Generate().MakeDMesh();
            long before = ExactMeshAlignedBoxes.Activations;
            MeshRepairMetrics.HasSelfIntersections(sphere);
            MeshRepairMetrics.HasSelfIntersections(TiltedFanSelfJoinTests.Cylinder(100, 37));       // (under MinTriangles)
            // a tilted plate of 1 x 3 triangles: a frame makes the boxes smaller, but few of them overlap
            var plate = new DMesh3();
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37);
            for (int i = 0; i <= 40; ++i)
                for (int j = 0; j <= 40; ++j)
                    plate.AppendVertex(q * new Vector3d(i, 3 * j, 0));
            for (int i = 0; i < 40; ++i)
                for (int j = 0; j < 40; ++j) {
                    int v = 41 * i + j;
                    plate.AppendTriangle(v, v + 41, v + 42);
                    plate.AppendTriangle(v, v + 42, v + 1);
                }
            Assert.False(Used(plate));
            // needles in all directions, dense: many overlaps in every frame
            var needles = new DMesh3();
            var random = new Random(1);
            for (int i = 0; i < 1500; ++i) {
                Func<double, Vector3d> next = f => f * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                Vector3d p = next(5), d = next(10);
                needles.AppendTriangle(needles.AppendVertex(p), needles.AppendVertex(p + d), needles.AppendVertex(p + d + next(0.1)));
            }
            Assert.False(Used(needles));
            Assert.Equal(before, ExactMeshAlignedBoxes.Activations);
            MeshRepairMetrics.HasSelfIntersections(TiltedFanSelfJoinTests.Cylinder(400, 37));
            Assert.Equal(before + 1, ExactMeshAlignedBoxes.Activations);
        }

        // a double as an integer multiple of 2^-1074
        static BigInteger Exact(double d)
        {
            long bits = BitConverter.DoubleToInt64Bits(d);
            int e = (int)((bits >> 52) & 0x7FF);
            BigInteger m = bits & 0xFFFFFFFFFFFFFL;
            if (e > 0) m = (m | 0x10000000000000L) << (e - 1);
            return bits < 0 ? -m : m;
        }

        // r . p in units of 2^-2148
        static BigInteger Dot(Vector3d r, Vector3d p) => Exact(r.x) * Exact(p.x) + Exact(r.y) * Exact(p.y) + Exact(r.z) * Exact(p.z);

        static void AssertEncloses(double lo, double hi, Vector3d r, params Vector3d[] corners)
        {
            foreach (Vector3d p in corners) {
                BigInteger x = Dot(r, p);
                Assert.True((Exact(lo) << 1074) <= x && x <= (Exact(hi) << 1074), $"{r} . {p} is not in [{lo:R}, {hi:R}]");
            }
        }

        [Fact]
        public void Sample_SeesEveryKindOfARepeatingPattern()
        {
            // 8192 triangles in the order wall, wall, cap, cap: every 16th alone would be the first kind only
            foreach (int count in new[] { 8192, 8191, 600, 512 }) {
                var kinds = new int[4];
                for (int k = 0, last = -1; k < 512; ++k) {
                    int i = ExactMeshAlignedBoxes.sample_index(k, 512, count);
                    Assert.True(i > last && i < count);
                    kinds[i % 4]++;
                    last = i;
                }
                Assert.True(kinds.Min() > 90, string.Join(" ", kinds));
            }
        }

        [Fact]
        public void Box_EnclosesTheExactProjections()
        {
            var random = new Random(3);
            // (a unit scale, large, small, products that are subnormal, and an offset that cancels against another axis)
            double[] scales = { 1, 1e150, 1e-100, 1e-160, 3e-162, 1e-307 };
            for (int n = 0; n < 6000; ++n) {
                double s = scales[n % scales.Length], rs = n % 12 >= 6 ? 1e-155 : 1;
                Func<double, Vector3d> next = f => new Vector3d(f * (random.NextDouble() - 0.5), f * (random.NextDouble() - 0.5), f * (random.NextDouble() - 0.5));
                var frame = new Matrix3d(next(rs), next(rs), next(rs), true);
                Vector3d a = next(s), b = next(s), c = next(s);
                if (n % 5 == 0) {       // (nearly perpendicular to the first row: the sum cancels)
                    Vector3d r = frame.Row0;
                    a.z = -(r.x * a.x + r.y * a.y) / r.z; b.z = -(r.x * b.x + r.y * b.y) / r.z; c.z = -(r.x * c.x + r.y * c.y) / r.z;
                }
                AxisAlignedBox3d box;
                Assert.True(ExactMeshAlignedBoxes.Box(ref frame, a, b, c, out box));
                AssertEncloses(box.Min.x, box.Max.x, frame.Row0, a, b, c);
                AssertEncloses(box.Min.y, box.Max.y, frame.Row1, a, b, c);
                AssertEncloses(box.Min.z, box.Max.z, frame.Row2, a, b, c);
            }
        }

        [Fact]
        public void Box_NotFinite_GivesNoBoxes()
        {
            var frame = new Matrix3d(new Vector3d(1, 1, 1), new Vector3d(1, -1, 0), new Vector3d(0, 1, -1), true);
            AxisAlignedBox3d box;
            Vector3d big = new Vector3d(1e308, 1e308, 1e308);
            Assert.False(ExactMeshAlignedBoxes.Box(ref frame, Vector3d.Zero, big, Vector3d.AxisX, out box));
            Assert.False(ExactMeshAlignedBoxes.Box(ref frame, Vector3d.Zero, new Vector3d(double.NaN, 0, 0), Vector3d.AxisX, out box));
            Assert.True(ExactMeshAlignedBoxes.Box(ref frame, Vector3d.Zero, Vector3d.AxisY, Vector3d.AxisX, out box));
        }
    }
}
