using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset on a closed input with some triangles wound the other way (#3930): the check for missing surface stepped along those normals to the wrong side and
    /// reported a result that had lost a whole plate as complete and band certified.
    /// </summary>
    public class MeshOffsetMixedWindingTests
    {
        // a block 4 x 0.5 x 4 with a plate 3 long and 0.19 thick on its side
        static DMesh3 BlockWithPlate()
        {
            Vector2d[] p = {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 1.905), new Vector2d(7, 1.905), new Vector2d(7, 2.095), new Vector2d(4, 2.095),
                new Vector2d(4, 4), new Vector2d(0, 4)
            };
            int[,] caps = { { 0, 1, 2 }, { 0, 2, 5 }, { 0, 5, 6 }, { 0, 6, 7 }, { 2, 3, 4 }, { 2, 4, 5 } };
            var m = new DMesh3();
            int n = p.Length;
            var bot = p.Select(q => m.AppendVertex(new Vector3d(q.x, 0, q.y))).ToArray();
            var top = p.Select(q => m.AppendVertex(new Vector3d(q.x, 0.5, q.y))).ToArray();
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], top[j], bot[j]);
                m.AppendTriangle(bot[i], top[i], top[j]);
            }
            for (int i = 0; i < caps.GetLength(0); ++i) {
                m.AppendTriangle(top[caps[i, 0]], top[caps[i, 2]], top[caps[i, 1]]);
                m.AppendTriangle(bot[caps[i, 0]], bot[caps[i, 1]], bot[caps[i, 2]]);
            }
            return m;
        }

        static DMesh3 Turned(DMesh3 m, Func<int, bool> which)
        {
            var copy = new DMesh3(m);
            foreach (int t in m.TriangleIndices().Where(which).ToList())
                copy.ReverseTriOrientation(t);
            return copy;
        }

        static DMesh3 PlateTurned(DMesh3 m) => Turned(m, t => m.GetTriCentroid(t).x > 4.01);

        static MeshOffset Run(DMesh3 m, double scale, bool parallel = true)
        {
            var o = new MeshOffset(m, -0.09 * scale) { CellSize = 0.045 * scale, UseParallel = parallel };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            return o;
        }

        static void AssertPlateKept(MeshOffset o, DMesh3 resultAtOrigin)
        {
            Assert.True(o.SurfaceComplete);
            Assert.True(o.BandCertified);
            Assert.Equal(0, o.MissingPoints);
            Assert.InRange(resultAtOrigin.Vertices().Max(v => v.x), 6.85, 6.93);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result) ?? "");
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void TurnedPlate_IsInTheResult_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 input = Invariance.Transformed(PlateTurned(BlockWithPlate()), s);
            MeshOffset o = Run(input, s.Scale);
            AssertPlateKept(o, Invariance.MappedBack(o.Result, s));
            if (s.IsExact) {
                MeshOffset origin = Run(PlateTurned(BlockWithPlate()), 1);
                Assert.Equal("", Invariance.Difference(origin.Result, Invariance.MappedBack(o.Result, s)));
            }
        }

        // the plate alone, a third of all, one triangle and every other one turned: the result of the consistently wound input, bit for bit
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void AnyTurnedTriangles_GiveTheResultOfTheWoundInput(int kind)
        {
            DMesh3 m = BlockWithPlate();
            Func<int, bool>[] which = { t => m.GetTriCentroid(t).x > 4.01, t => t % 3 == 0, t => t == 4, t => t % 2 == 0 };
            MeshOffset expected = Run(m, 1), o = Run(Turned(m, which[kind]), 1);
            AssertPlateKept(o, o.Result);
            Assert.Equal("", Invariance.Difference(expected.Result, o.Result));
        }

        [Fact]
        public void TurnedPlate_SerialAndSecondRunEqualTheFirst_AndTheInputStays()
        {
            DMesh3 input = PlateTurned(BlockWithPlate()), copy = new DMesh3(input);
            MeshOffset o = Run(input, 1);
            DMesh3 first = o.Result;
            Assert.True(o.Compute());
            Assert.Equal("", Invariance.Difference(first, o.Result));
            Assert.Equal("", Invariance.Difference(first, Run(input, 1, parallel: false).Result));
            Assert.Equal("", Invariance.Difference(copy, input));
        }

        // separate parts, one of them hollow: each piece is turned on its own, the cavity shell into the cavity
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void WoundOutward_RestoresEveryTriangle_AlsoOfACavityAndASecondPart(int seed)
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 cavity = DegenerateFamilies.Box(new Vector3d(0.25, 0.25, 0.25), new Vector3d(0.75, 0.75, 0.75));
            cavity.ReverseOrientation();
            MeshEditor.Append(m, cavity);
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(1.5, 0, 0), new Vector3d(1.75, 0.5, 0.5)));
            var random = new Random(seed);
            DMesh3 mixed = Turned(m, t => random.Next(3) < seed);      // (seed 3: every triangle of every piece, which stays wound alike)
            DMesh3 wound = MeshOffset.wound_outward(mixed, new DMeshAABBTree3(mixed, true));
            if (seed == 3)
                Assert.Same(mixed, wound);      // wound alike: not looked at (MeshOffset refuses it as inside out)
            else
                foreach (int t in m.TriangleIndices())
                    Assert.Equal(m.GetTriNormal(t), wound.GetTriNormal(t));
        }

        // inside out with one triangle wound the right way stays refused
        [Fact]
        public void InsideOutWithOneTriangleTheOtherWay_IsStillRefused()
        {
            DMesh3 box = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(2, 1, 1));
            box.ReverseOrientation();
            box.ReverseTriOrientation(3);
            var o = new MeshOffset(box, 0.2);
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.InsideOut, o.ResultStatus);
        }

        // a box 2 ulp thick, inside out: measured from the origin its volume was exactly 0
        [Fact]
        public void ThinInsideOutBoxAwayFromTheOrigin_IsRefused()
        {
            double ulp = Math.Pow(2, -49);
            DMesh3 box = BooleanFuzzShapes.Box(11 + 2 * ulp, 0, 0, 11 + 3 * ulp, 1e-4, 1e-4);      // (vertices exactly there)
            box.ReverseOrientation();
            var o = new MeshOffset(box, 1);
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.InsideOut, o.ResultStatus);
        }

        // at an extent of 2^-900 the tolerance in the units of the work copy overflowed, and an infinite missing bound was within it
        [Fact]
        public void ToleranceThatOverflowsWhenScaled_KeepsAFiniteMissingBound()
        {
            double size = Math.Pow(2, -900);
            var o = new MeshOffset(DegenerateFamilies.Box(Vector3d.Zero, size * Vector3d.One), 0.25 * size) { BandTolerance = 1e40 };
            Assert.True(o.Compute());
            Assert.True(o.BandCertified);
            Assert.True(o.MissingBound <= o.BandTolerance, o.MissingBound.ToString());
        }

        [Fact]
        public void CertifyBand_InfiniteTolerance_DoesNotCertifyASurfaceWithoutABound()
        {
            var surface = new DMesh3();
            surface.AppendTriangle(surface.AppendVertex(new Vector3d(double.NaN, 0, 0)), surface.AppendVertex(Vector3d.Zero), surface.AppendVertex(Vector3d.AxisY));
            Assert.False(MeshOffset.CertifyBand(DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One), surface, 0.1, double.PositiveInfinity, out double deviation, out _));
            Assert.Equal(double.PositiveInfinity, deviation);
        }

        // refused when wound alike (winding number 2), so also with a turned triangle in the outer box, in the inner one or in a part beside: it came out with the inner
        // solid as a cavity. The outer box stored twice came out as a hollow shell
        [Theory]
        [InlineData(false, 0)]
        [InlineData(false, 13)]
        [InlineData(false, 25)]
        [InlineData(true, 0)]
        [InlineData(true, 13)]
        public void ASolidInASolid_IsStillRefusedWithATurnedTriangle(bool twice, int turned)
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, 3 * Vector3d.One);
            MeshEditor.Append(m, twice ? DegenerateFamilies.Box(Vector3d.Zero, 3 * Vector3d.One) : DegenerateFamilies.Box(Vector3d.One, 2 * Vector3d.One));
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(5, 0, 0), new Vector3d(6, 1, 1)));
            foreach (DMesh3 input in new[] { m, Turned(m, t => t == turned) }) {
                var o = new MeshOffset(input, 0.15) { CellSize = 0.075 };
                Assert.False(o.Compute());
                Assert.Equal(MeshOffset.Status.InvalidInput, o.ResultStatus);
            }
        }

        // most of its area runs outward, but away from the origin the one turned triangle makes the sum of the volume negative
        [Fact]
        public void OneTurnedTriangleThatMakesTheVolumeNegative_IsNotInsideOut()
        {
            DMesh3 box = DegenerateFamilies.Box(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1));
            int far = box.TriangleIndices().First(t => box.GetTriCentroid(t).x == 4);
            DMesh3 mixed = Turned(box, t => t == far);
            Assert.True(MeshMeasurements.VolumeArea(mixed, mixed.TriangleIndices(), mixed.GetVertex).x < 0);
            MeshOffset expected = new MeshOffset(box, 0.2) { CellSize = 0.1 }, o = new MeshOffset(mixed, 0.2) { CellSize = 0.1 };
            Assert.True(expected.Compute());
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.Equal("", Invariance.Difference(expected.Result, o.Result));
        }

        // a plate between two blocks: its largest triangles all lie on theirs, with solid on both sides, and say nothing about its direction
        [Fact]
        public void PlateBetweenTwoBlocks_KeepsItsDirection()
        {
            DMesh3 plate = DegenerateFamilies.Box(new Vector3d(0, 0, 1), new Vector3d(2, 2, 1.25));
            foreach (int e in plate.EdgeIndices().ToList()) {
                Index2i ev = plate.GetEdgeV(e);
                Vector3d a = plate.GetVertex(ev.a), b = plate.GetVertex(ev.b);
                if (a.z == b.z && a.x != b.x && a.y != b.y)
                    Assert.Equal(MeshResult.Ok, plate.SplitEdge(e, out DMesh3.EdgeSplitInfo _));
            }
            foreach (int e in plate.EdgeIndices().ToList()) {
                Index2i ev = plate.GetEdgeV(e);
                Vector3d a = plate.GetVertex(ev.a), b = plate.GetVertex(ev.b);
                if (a.z == b.z && a.x != b.x && a.y != b.y)
                    Assert.Equal(MeshResult.Ok, plate.SplitEdge(e, out DMesh3.EdgeSplitInfo _));
            }
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(2, 2, 1));
            MeshEditor.Append(m, plate);
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(0, 0, 1.25), new Vector3d(2, 2, 2)));
            DMesh3 mixed = Turned(m, t => t == 0);
            DMesh3 wound = MeshOffset.wound_outward(mixed, new DMeshAABBTree3(mixed, true));
            foreach (int t in m.TriangleIndices())
                Assert.Equal(m.GetTriNormal(t), wound.GetTriNormal(t));
        }

        /// <summary> the side of a triangle was asked at a fixed distance: from below a finer plate through it and out of it, and across the gap into the body, so the plate was turned inside out (#3930) </summary>
        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-8)]
        [InlineData(1e-10)]
        public void WoundOutward_AlsoAPlateAndAGap_FinerThanTheStep(double fine)
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(1, 1, 0.5));
            int plate = m.TriangleCount;
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(0, 0, 0.5 + fine), new Vector3d(1, 1, 0.5 + 2 * fine)));
            // (the largest faces of the plate are those towards the body)
            Predicate<int> below = t => m.GetTriCentroid(t).z < 0.5 + 1.5 * fine;
            for (int round = 0; round < 4; ++round)
                foreach (int t in m.TriangleIndices().ToList())
                    if (t >= plate && (round == 0 || below(t) == false))
                        m.PokeTriangle(t, out _);
            DMesh3 mixed = Turned(m, t => t == m.TriangleIndices().First());
            DMesh3 wound = MeshOffset.wound_outward(mixed, new DMeshAABBTree3(mixed, true));
            foreach (int t in m.TriangleIndices())
                Assert.Equal(m.GetTriNormal(t), wound.GetTriNormal(t));
        }

        /// <summary> stacks of plates and blocks that touch, or with gaps and walls down to 1e-14, turned at random: each triangle comes back as it was before some were turned round </summary>
        [Fact]
        public void WoundOutward_StacksWithGapsWallsAndContacts_AsBuilt()
        {
            for (int seed = 0; seed < 400; ++seed) {
                var random = new Random(seed);
                double fine = Math.Pow(10, -3 - random.Next(12)), z = 0;
                var m = new DMesh3(false, false, false, false);
                for (int k = 0; k < 4; ++k) {
                    double thick = random.Next(2) == 0 ? fine * (1 + random.NextDouble()) : 0.05 + 0.15 * random.NextDouble();
                    MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(-0.3 * random.NextDouble(), -0.3 * random.NextDouble(), z), new Vector3d(0.5 + 0.5 * random.NextDouble(), 0.5 + 0.5 * random.NextDouble(), z + thick)));
                    z += thick + (random.Next(2) == 0 ? 0 : fine * (1 + random.NextDouble()));
                }
                foreach (int t in m.TriangleIndices().ToList())
                    if (random.Next(2) == 0)
                        m.PokeTriangle(t, out _);
                if (seed % 2 == 0)
                    MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(random.NextDouble(), random.NextDouble(), 1).Normalized, 360 * random.NextDouble()));
                DMesh3 mixed = Turned(m, t => t == 0 || random.Next(4) == 0);
                DMesh3 wound = MeshOffset.wound_outward(mixed, new DMeshAABBTree3(mixed, true));
                foreach (int t in m.TriangleIndices())
                    Assert.True(m.GetTriNormal(t).Dot(wound.GetTriNormal(t)) > 0, $"seed {seed}, triangle {t}, {fine:E0}");
            }
        }
    }
}
