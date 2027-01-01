using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2211: MeshOffset returned Success with SelfIntersectionFree = true on a result with a degenerate triangle (MeshRobustRepair.NotCleanReason
    /// "degenerate triangles": area below 1e-12 of the squared bounding diagonal), from a quad split of the contouring whose own relative test took a
    /// cell-sized sliver as fine. The inputs are the offset inputs of three procedural pipeline chains of the master nightly (the third failed in the
    /// frame scale 1e3 only); the chains are rebuilt from their text, no mesh is stored.
    /// </summary>
    public class MeshOffsetDegenerateTests : IClassFixture<MeshOffsetDegenerateTests.Fixture>
    {
        // the chains and the seed of the Offset step of each (its distance is drawn from it: OffsetStep)
        static readonly (string chain, int seed)[] Cases = {
            ("profile 6 21 | Remesh 915701 | SolidIoRoundTrip 67287 | Offset 548387", 548387),
            ("patch 2 87 | RobustRepair 893637 | SolidBoolean 151892 | SimilarityTransform 454563 | NearDegenerateExactBoolean 689271 | RemeshQuality 221223 | Offset 615688", 615688),
            ("box 1 58 | Offset 440799 | SolidBoolean 383464 | Offset 356943", 356943),
        };

        const int PINNED_AVOIDED = 13;   // measured: the splits the floor changed on the wavy plane below (a floor of half the size changes another number)

        sealed class Fn : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d p) { return F(p); }
        }

        sealed class CaptureOffsetStep : PipelineStep
        {
            public readonly List<DMesh3> Inputs = new List<DMesh3>();
            readonly PipelineStep inner = new OffsetStep();
            public override string Name => "Offset";
            public override FuzzStepResult Run(DMesh3 m, Random rng) { Inputs.Add(new DMesh3(m)); return inner.Run(m, rng); }
        }

        public sealed class Fixture
        {
            public readonly DMesh3[] Meshes = new DMesh3[Cases.Length];
            /// <summary>the signed fraction of the extent that OffsetStep takes as the distance (its extent is that of the mesh it runs on, in a frame the moved one)</summary>
            public readonly double[] Fractions = new double[Cases.Length];
            public double DistanceOf(int c, DMesh3 mesh) => Fractions[c] * mesh.GetBounds().MaxDim;
            public Fixture()
            {
                for (int i = 0; i < Cases.Length; ++i) {
                    var capture = new CaptureOffsetStep();
                    var steps = PipelineFuzzer.AllSteps.Select(s => s.Name == "Offset" ? capture : s).ToList();
                    PipelineFuzzer.Run(PipelineChain.Parse(Cases[i].chain), new PipelineOptions { InvarianceRate = 0, Steps = steps });
                    Meshes[i] = capture.Inputs[capture.Inputs.Count - 1];   // the last Offset of the chain, the one that failed
                    var rng = new Random(Cases[i].seed);   // as OffsetStep draws them
                    double sign = rng.Next(2) == 0 ? 1 : -1;
                    Fractions[i] = sign * (0.02 + 0.06 * rng.NextDouble());
                }
            }
        }

        readonly Fixture fx;
        public MeshOffsetDegenerateTests(Fixture fx) { this.fx = fx; }

        // the chains as the nightly fuzzer runs them (the second, 4 s, is covered by the direct tests below): no failure (on master: "clean: degenerate triangles", the third one in the frame scale 1e3 as an invariance failure)
        [Theory]
        [InlineData(0, null)] [InlineData(2, "scale 1e3")]
        public void TheNightlyChains_RunClean(int c, string frame)
        {
            var options = new PipelineOptions { InvarianceRate = 0 };
            if (frame != null) { options.ForcedFrame = frame; options.ForcedStep = "Offset"; }
            PipelineFailure f = PipelineFuzzer.Run(PipelineChain.Parse(Cases[c].chain), options);
            Assert.True(f == null, f?.ToString());
        }

        public static IEnumerable<object[]> CasesAndFrames() =>
            Enumerable.Range(0, Cases.Length).SelectMany(c => Similarity.All().Select(s => new object[] { c, s.Name }));

        // invariance over Similarity.All(): in every frame the result is a clean solid and says so (SelfIntersectionFree), and in a frame of powers of two
        // (no rounding) it is the same mesh as at the origin
        [Theory]
        [MemberData(nameof(CasesAndFrames))]
        public void Offset_IsACleanSolidInEveryFrame(int c, string frameName)
        {
            Similarity s = Similarity.ByName(frameName);
            DMesh3 input = fx.Meshes[c];
            DMesh3 moved = Invariance.Transformed(input, s);
            var o = new MeshOffset(moved, fx.DistanceOf(c, moved)) { RelativeCellSize = 0.5 };
            o.Compute();
            // (the second input has edges of 1/25,000 of its size, and turned, the rounding of its coordinates makes some of its triangles cross: refused, and rightly)
            if (c == 1 && (s == Similarity.Rotated || s == Similarity.RotatedUtmMillimetre) && MeshRobustRepair.NotCleanReason(moved) == "self-intersections" && o.ResultStatus == MeshOffset.Status.InvalidInput)
                return;
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.False(MeshRobustRepair.HasDegenerateTriangles(o.Result), "a degenerate triangle is left");
            // (the second input in the frame rotated, scale 1e-3, UTM has an intersection after the way back from that position: the flag is false there, on master too, #1977)
            bool knownIntersection = c == 1 && s == Similarity.RotatedUtmMillimetre;
            if (!knownIntersection) {
                Assert.True(o.SelfIntersectionFree, "SelfIntersectionFree is false");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result));
            } else
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(o.Result));
            if (s.IsExact) {
                var o0 = new MeshOffset(new DMesh3(input), fx.DistanceOf(c, input)) { RelativeCellSize = 0.5 };
                o0.Compute();
                Assert.Equal("", Invariance.GeometricDifference(o0.Result, Invariance.MappedBack(o.Result, s)));
            }
        }

        // reuse: a second Compute() on the same instance gives the same result
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)]
        public void Offset_ComputedTwiceOnOneInstance_GivesTheSameResult(int c)
        {
            var o = new MeshOffset(new DMesh3(fx.Meshes[c]), fx.DistanceOf(c, fx.Meshes[c])) { RelativeCellSize = 0.5 };
            o.Compute();
            DMesh3 first = o.Result; bool free = o.SelfIntersectionFree;
            o.Compute();
            Assert.Equal(free, o.SelfIntersectionFree);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result));
        }

        // master's contour (no area floor) has a degenerate triangle on these inputs: with one attempt the guard says so (the flag is false, the result is the contour of
        // master); with the grid shifts of Compute another grid gives a clean one; with the floor the first contour is clean already
        // (the chains' own distances no longer give the sliver, their inputs changed with #2178, #2139 and #3898; at distances near them or a multiple of them it is there)
        [Theory]
        [InlineData(0, 1.0005)] [InlineData(1, 1.641)]
        public void TheAreaFloorAvoidsTheDegenerateTriangle_TheGuardAndTheRetryCoverWhatItMisses(int c, double factor)
        {
            DMesh3 input = fx.Meshes[c]; double d = factor * fx.DistanceOf(c, input);
            var single = new MeshOffset(new DMesh3(input), d) { FallbackToFinerCell = false, RelativeCellSize = 0.5, UseAreaFloor = false, MaxAttempts = 1 };
            single.Compute();
            Assert.Equal(MeshOffset.Status.Success, single.ResultStatus);
            Assert.Contains("degenerate", MeshRobustRepair.NotCleanReason(single.Result));
            Assert.False(single.SelfIntersectionFree, "the flag promises a clean solid");
            Assert.False(single.BandCertified, "nor is it certified");

            var retried = new MeshOffset(new DMesh3(input), d) { FallbackToFinerCell = false, RelativeCellSize = 0.5, UseAreaFloor = false };
            retried.Compute();
            Assert.True(retried.Attempts > 1, "another grid shift was needed");
            Assert.Equal(retried.SelfIntersectionFree, MeshRobustRepair.NotCleanReason(retried.Result) == "");

            var with = new MeshOffset(new DMesh3(input), d) { RelativeCellSize = 0.5 };
            with.Compute();
            Assert.True(with.SelfIntersectionFree);
            Assert.Equal(1, with.Attempts);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(with.Result));
        }

        // AreaFloor = 0 (the default; the internal option that only MeshOffset sets) leaves the output of DualContouring as it was. An ordinary input (a sphere, a box with
        // creases: quads of every kind) gives the same mesh, bit for bit, with the default and with a floor so small that it can only act on a triangle of exactly zero area
        [Theory]
        [InlineData(0)] [InlineData(1)]
        public void DualContouring_DefaultAreaFloor_LeavesTheOutputUnchanged(int shape)
        {
            DMesh3 Contour(double floor)
            {
                Func<Vector3d, double> sdf = shape == 0
                    ? (Func<Vector3d, double>)(p => p.Length - 1.0)
                    : (p => Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) - 1.0);
                var dc = new DualContouring() {
                    Implicit = new Fn { F = sdf }, InsideIsLess = true, IsoValue = 0, CellSize = 0.11, Simplify = false,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1.4), new Vector3d(1.4))
                };
                if (floor > 0) dc.AreaFloor = floor;
                dc.Generate();
                return dc.Mesh;
            }
            DMesh3 a = Contour(0), b = Contour(double.Epsilon);
            Assert.True(a.TriangleCount > 100);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        // the floor is at least as strict as NotCleanReason on the result (argument in Compute: the grid holds the result): a triangle that NotCleanReason calls degenerate is below
        // the floor of a box of the same or a larger diagonal. Pinned on a tetrahedron with one triangle of area 0.99e-12 (degenerate) and 1.01e-12 (not) of the squared diagonal
        [Fact]
        public void TheAreaFloor_IsAtLeastTheThresholdOfNotCleanReason()
        {
            DMesh3 Tet(double areaOverDiagSq)
            {
                // A, B, C in the plane z = 0, C near the middle of AB; D apart; the diagonal is that of the box of the four points
                Vector3d a = Vector3d.Zero, b = new Vector3d(1, 0, 0), d = new Vector3d(0.3, 0.3, 1);
                double diagSq = (new Vector3d(1, 0.3, 1)).LengthSquared;
                double h = 2 * areaOverDiagSq * diagSq;   // area of ABC = 0.5 * 1 * h
                var m = new DMesh3();
                int va = m.AppendVertex(a), vb = m.AppendVertex(b), vc = m.AppendVertex(new Vector3d(0.5, h, 0)), vd = m.AppendVertex(d);
                m.AppendTriangle(va, vc, vb); m.AppendTriangle(va, vb, vd); m.AppendTriangle(vb, vc, vd); m.AppendTriangle(vc, va, vd);
                return m;
            }
            DMesh3 below = Tet(0.99e-12), above = Tet(1.01e-12);
            Assert.True(MeshRobustRepair.HasDegenerateTriangles(below));
            Assert.False(MeshRobustRepair.HasDegenerateTriangles(above));
            double diagSq0 = MetamorphicGapHelpers.TriBounds(below).DiagonalLength; diagSq0 *= diagSq0;
            double area = below.GetTriArea(0);   // the triangle ABC
            Assert.True(area < 1e-12 * diagSq0);
            Assert.True(MeshOffset.AreaFloorFor(diagSq0) >= area, "the floor of the grid is below an area that NotCleanReason calls degenerate");
            Assert.True(MeshOffset.AreaFloorFor(1.5 * diagSq0) >= area, "a larger box gives a larger floor");
        }

        // the compare of the floor itself: the area is half the cross product (a mutant that drops the 0.5 halves the floor)
        [Fact]
        public void DualContouring_BelowFloor_ComparesTheAreaNotTwiceTheArea()
        {
            Vector3d a = Vector3d.Zero, b = new Vector3d(1, 0, 0);
            Vector3d Apex(double area) => new Vector3d(0.3, 2 * area, 0);   // the triangle a, b, apex has this area
            Assert.True(DualContouring.BelowFloor(1.0, a, b, Apex(0.75)), "area 0.75 of the floor 1");
            Assert.True(DualContouring.BelowFloor(1.0, a, b, Apex(0.99)));
            Assert.False(DualContouring.BelowFloor(1.0, a, b, Apex(1.01)));
            Assert.False(DualContouring.BelowFloor(1.0, a, b, Apex(1.5)));
            Assert.False(DualContouring.BelowFloor(0.0, a, b, Apex(0.0)), "floor 0 is off");
        }

        // through Generate: on a wavy plane (quads of unequal triangles) the floor changes the diagonals, counted in DegenerateSplitsAvoided; the count depends on the floor
        // itself (a floor of half the size, as a mutant that drops the 0.5 of the area gives, counts another number), and with floor 0 it is 0
        [Fact]
        public void DualContouring_AreaFloor_ChangesTheSplitsOfAWavyPlane_AndTheCountPinsTheFloor()
        {
            int Avoided(double floor, out int below)
            {
                var dc = new DualContouring() {
                    Implicit = new Fn { F = p => p.z - 0.12 * PortableMath.Sin(7.1 * p.x + 1.3) * PortableMath.Cos(5.3 * p.y + 0.4) - 0.0137 }, InsideIsLess = true, IsoValue = 0,
                    CellSize = 0.1, Simplify = false, ParallelCompute = false,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1.0, -1.0, -0.6), new Vector3d(1.0, 1.0, 0.6))
                };
                dc.AreaFloor = floor;
                dc.Generate();
                below = dc.Mesh.TriangleIndices().Count(t => dc.Mesh.GetTriArea(t) < floor);
                return dc.DegenerateSplitsAvoided;
            }
            int none = Avoided(0, out _);
            double F = 0.004;   // cell 0.1: a triangle of a regular quad has an area of about 0.005
            int full = Avoided(F, out int belowFull), half = Avoided(F / 2, out int belowHalf);
            Assert.Equal(0, none);
            Assert.True(full > 0, "the floor changed no diagonal");
            Assert.NotEqual(full, half);
            Assert.Equal(PINNED_AVOIDED, full);
        }

        public static IEnumerable<object[]> CasesAndThreeFrames() =>
            Enumerable.Range(0, Cases.Length).SelectMany(c => new[] { "identity", "utm", "scale 1e3" }.Select(f => new object[] { c, f }));

        // determinism: the parallel contouring equals the serial one (mesh bit for bit, flag, number of attempts) on the three inputs
        [Theory]
        [MemberData(nameof(CasesAndThreeFrames))]
        public void Offset_ParallelEqualsSerial(int c, string frameName)
        {
            DMesh3 moved = Invariance.Transformed(fx.Meshes[c], Similarity.ByName(frameName));
            double d = fx.DistanceOf(c, moved);
            var parallel = new MeshOffset(new DMesh3(moved), d) { RelativeCellSize = 0.5, UseParallel = true };
            var serial = new MeshOffset(new DMesh3(moved), d) { RelativeCellSize = 0.5, UseParallel = false };
            parallel.Compute(); serial.Compute();
            Assert.Equal(parallel.ResultStatus, serial.ResultStatus);
            Assert.Equal(parallel.SelfIntersectionFree, serial.SelfIntersectionFree);
            Assert.Equal(parallel.Attempts, serial.Attempts);
            Assert.Equal("", Invariance.Difference(parallel.Result, serial.Result));
        }
    }
}
