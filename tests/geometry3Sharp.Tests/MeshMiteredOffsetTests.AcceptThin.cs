using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2642: the last run of Compute lets the offset's booleans accept removed slivers of at most 1e-5 d (ExactMeshBoolean.AcceptThinRemovedThickness).
    /// It runs only where the runs before refused with RoundingNotClean (the default run, then the small-offset run of #2145 below 1e-4 of the diagonal),
    /// so every result they give is unchanged. The refusal itself is forced here (ForceRefusedRunsForTests: the first runs count as refused);
    /// the boolean's acceptance is tested in ExactMeshBooleanAcceptThinRemovedTests.
    /// </summary>
    public class MeshMiteredOffsetTests_AcceptThin
    {
        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.5, 0.25)) }.Generate().MakeDMesh();

        // a non-convex solid (two boxes united): the convex fast path of the offset does not run, every mode goes through its booleans
        static DMesh3 LShape()
        {
            DMesh3 a = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(1, 0.5, 0.25)) }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.75, 0.75, 0), new Vector3d(0.25, 0.5, 0.25)) }.Generate().MakeDMesh();
            var u = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return u.Result;
        }

        static MeshMiteredOffset Op(DMesh3 mesh, double d, int forced, Similarity sim = null)
        {
            DMesh3 m = sim == null ? mesh : Invariance.Transformed(mesh, sim);
            return new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = sim == null ? d : d * sim.Scale,
                ForceRefusedRunsForTests = forced, AcceptThinSeenForTests = new List<double>()
            };
        }

        static void AssertCleanSolid(DMesh3 res) => Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));

        [Fact]
        public void DefaultRun_GivesTheBooleansNoAcceptance()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 0);
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.NotEmpty(op.AcceptThinSeenForTests);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }

        [Fact]
        public void LastRun_GetsOneE5OfD_AtEveryBoolean_AndOnlyTheLastRun()
        {
            // d = 0.05 of a box of diagonal about 1.1: no small-offset run, so the second run is the last one
            MeshMiteredOffset op = Op(Box(), 0.05, 1);
            Assert.True(op.Compute());
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.Equal(0, op.SmallOffsetFallbackRuns);
            double[] seen = op.AcceptThinSeenForTests.ToArray();
            Assert.True(seen.Length >= 2);
            int zeros = seen.Count(b => b == 0);
            Assert.True(zeros > 0 && zeros < seen.Length);
            Assert.All(seen.Take(zeros), b => Assert.Equal(0.0, b));       // (the order: the runs before get none, the last run gets the bound)
            Assert.All(seen.Skip(zeros), b => Assert.True(b > 0));
            // the zeros are those of the first run, then the same count of bounds for the last run, each 1e-5 of the offset in the work frame (below 1e-4 d)
            Assert.Equal(seen.Length, 2 * zeros);      // (every boolean of the last run is given the bound, as every boolean of the first run is given none)
            double bound = seen.Last();
            Assert.True(bound > 0);
            Assert.All(seen.Skip(zeros), b => Assert.Equal(bound, b));
            double ratio = Math.Log(bound / (1e-5 * 0.05), 2.0);
            Assert.True(Math.Abs(ratio - Math.Round(ratio)) < 1e-9, "bound = " + bound);
            Assert.True(bound < 1e-4 * 0.05 * Math.Pow(2, Math.Round(ratio)));
            AssertCleanSolid(op.Result);
            // (nothing was removed: the result is the one of the plain run)
            MeshMiteredOffset plain = Op(Box(), 0.05, 0);
            Assert.True(plain.Compute());
            Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
        }

        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(MeshMiteredOffset.OffsetModes.Inward)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void EveryMode_EveryBooleanOfTheLastRun_GetsTheBound(MeshMiteredOffset.OffsetModes mode)
        {
            MeshMiteredOffset op = Op(LShape(), 0.02, 1);
            op.Mode = mode;
            Assert.True(op.Compute(), op.Error);
            int zeros = op.AcceptThinSeenForTests.Count(b => b == 0);
            Assert.True(zeros > 0);
            Assert.Equal(op.AcceptThinSeenForTests.Count, 2 * zeros);
            Assert.All(op.AcceptThinSeenForTests.Skip(zeros), b => Assert.True(b > 0));
        }

        [Fact]
        public void ARefusalThatIsNotRoundingNotClean_EndsTheRuns()
        {
            // d = 5e-5: the first run is forced to refuse as RoundingNotClean (the small-offset run follows), the second as something else: no last run
            MeshMiteredOffset op = Op(Box(), 5e-5, 2);
            op.ForceNonRoundingRefusalFromRunForTests = 1;
            Assert.False(op.Compute());
            Assert.Equal(1, op.SmallOffsetFallbackRuns);
            Assert.Equal(0, op.AcceptThinRuns);
        }

        [Fact]
        public void ARefusalThatRemovedSolidsDidNotCause_CostsNoLastRun()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 1);
            op.ForceNotSliversForTests = true;
            Assert.False(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }

        [Fact]
        public void AnEmptyInwardResultOfTheLastRun_IsNotAccepted()
        {
            // the inset of 0.3 consumes the box (half height 0.125): the plain run says Empty; as the last run (after a forced refusal) the empty result is unverified
            MeshMiteredOffset plain = Op(Box(), 0.3, 0);
            plain.Mode = MeshMiteredOffset.OffsetModes.Inward;
            Assert.True(plain.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Empty, plain.Status);
            MeshMiteredOffset op = Op(Box(), 0.3, 1);
            op.Mode = MeshMiteredOffset.OffsetModes.Inward;
            Assert.False(op.Compute());
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
            Assert.Null(op.Result);
        }

        [Fact]
        public void BelowTheSmallOffsetLimit_TheAcceptanceIsTheThirdRun()
        {
            // d = 5e-5 of a diagonal of about 1.1: below 1e-4, so the small-offset run comes before the acceptance
            MeshMiteredOffset op = Op(Box(), 5e-5, 2);
            Assert.True(op.Compute());
            Assert.Equal(1, op.SmallOffsetFallbackRuns);
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.True(op.AcceptThinSeenForTests.Count(b => b > 0) >= 1);
            Assert.True(op.AcceptThinSeenForTests.Take(op.AcceptThinSeenForTests.Count(b => b == 0)).All(b => b == 0));
            AssertCleanSolid(op.Result);
        }

        [Fact]
        public void EveryFrame_SameResult_AndTheBoundScalesWithD()
        {
            MeshMiteredOffset op0 = Op(Box(), 0.05, 1);
            Assert.True(op0.Compute());
            foreach (Similarity sim in Similarity.All()) {
                MeshMiteredOffset op = Op(Box(), 0.05, 1, sim);
                Assert.True(op.Compute(), sim.Name + ": " + op.Error);
                Assert.Equal(1, op.AcceptThinRuns);
                if (sim.IsExact) {
                    double r = Math.Log(op.AcceptThinSeenForTests.Last() / (1e-5 * 0.05 * sim.Scale), 2.0);     // (the work frame is the input scaled by a power of two)
                    Assert.True(Math.Abs(r - Math.Round(r)) < 1e-9, sim.Name);
                    Assert.Equal("", Invariance.Difference(op0.Result, Invariance.MappedBack(op.Result, sim)));
                }
                AssertCleanSolid(op.Result);
            }
        }

        [Fact]
        public void ReusedInstance_ResetsTheRuns()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 1);
            Assert.True(op.Compute());
            Assert.Equal(1, op.AcceptThinRuns);
            op.ForceRefusedRunsForTests = 0;
            op.AcceptThinSeenForTests.Clear();
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }

        [Fact]
        public void WithoutSafeRounding_NoLastRun_NoAcceptance()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 0);
            op.SafeRounding = false;
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }

        [Fact]
        public void TheLastRun_KeepsTheSmallOffsetDegenerateArea_OfTheRunBefore()
        {
            // d = 5e-5: default run (1e-12), small-offset run (smaller), the last run keeps the small-offset area
            MeshMiteredOffset op = Op(LShape(), 5e-5, 2);
            var areas = new List<double>();
            op.ArrangementProvenanceHook = snap => areas.Add(snap.Boolean.RoundingDegenerateArea);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.SmallOffsetFallbackRuns);
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.Equal(3, areas.Count);
            Assert.True(areas[1] < areas[0]);
            Assert.Equal(areas[1], areas[2]);
        }

        // the two-mesh Outward fallback of a polyhedron that is not positive (the folded top cap of Cancel2ChainInternals test 3): its boolean is one of the five sites
        static DMesh3 FoldedTopCap()
        {
            double ulp = 5.5511151231257827e-17;
            Vector3d sa = new Vector3d(0.30, 0.35, 0.35);
            Vector3d sb = new Vector3d(0.30 + 1e-6, 0.35 + 3 * ulp, 0.35 - 3 * ulp);
            Vector3d sc = new Vector3d(0.30 + 5e-7, 0.35 + 2 * ulp, 0.35 - 2 * ulp);
            var mesh = new DMesh3();
            int p0 = mesh.AppendVertex(new Vector3d(0.25, 0.25, 0.25));
            int p1 = mesh.AppendVertex(new Vector3d(0.25, 0.45, 0.25));
            int p2 = mesh.AppendVertex(new Vector3d(0.25, 0.25, 0.45));
            int q0 = mesh.AppendVertex(new Vector3d(0.45, 0.25, 0.25));
            int q1 = mesh.AppendVertex(new Vector3d(0.45, 0.45, 0.25));
            int q2 = mesh.AppendVertex(new Vector3d(0.45, 0.25, 0.45));
            int isa = mesh.AppendVertex(sa), isb = mesh.AppendVertex(sb), isc = mesh.AppendVertex(sc);
            mesh.AppendTriangle(p0, p2, p1);
            mesh.AppendTriangle(q0, q1, q2);
            mesh.AppendTriangle(p0, p1, q1); mesh.AppendTriangle(p0, q1, q0);
            mesh.AppendTriangle(p0, q0, q2); mesh.AppendTriangle(p0, q2, p2);
            mesh.AppendTriangle(isa, isb, isc);
            mesh.AppendTriangle(p2, q2, isb); mesh.AppendTriangle(p2, isb, isa);
            mesh.AppendTriangle(q2, q1, isb); mesh.AppendTriangle(q1, isc, isb);
            mesh.AppendTriangle(q1, p1, isc); mesh.AppendTriangle(p1, isa, isc);
            mesh.AppendTriangle(p1, p2, isa);
            MeshEditor.Append(mesh, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(-0.45, -0.45, -0.45), 1));
            MeshEditor.Append(mesh, QuadBooleanScenarioShapes.Box(new Vector3d(0.45, -0.5, 0.45), new Vector3d(0.5, -0.45, 0.5), 1));
            MeshEditor.Append(mesh, QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, 0.45, -0.5), new Vector3d(-0.45, 0.5, -0.45), 1));
            return mesh;
        }

        [Fact]
        public void NonPositivePolyhedronFallback_GetsTheBound_InTheLastRun()
        {
            MeshMiteredOffset op = new MeshMiteredOffset {
                Mesh = FoldedTopCap(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.25, MiterLimit = 1.5,
                ForceRefusedRunsForTests = 1, AcceptThinSeenForTests = new List<double>()
            };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.NonPositivePolyhedronFallback);
            Assert.Equal(1, op.AcceptThinRuns);
            int zeros = op.AcceptThinSeenForTests.Count(b => b == 0);
            Assert.True(zeros > 0);
            Assert.Equal(op.AcceptThinSeenForTests.Count, 2 * zeros);
            Assert.All(op.AcceptThinSeenForTests.Skip(zeros), b => Assert.True(b > 0));
        }

        [Fact]
        public void TheSelfUnionOfOverlappingShells_GetsNoBound_InAnyRun()
        {
            // two overlapping same-orientation boxes: Outward resolves them by an exact self-union (it rewrites the input: nothing may be accepted from it)
            DMesh3 overlap = new DMesh3(QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2));
            MeshEditor.Append(overlap, QuadBooleanScenarioShapes.Box(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1), 2));
            MeshMiteredOffset op = new MeshMiteredOffset {
                Mesh = overlap, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MiterLimit = 4.0,
                ForceRefusedRunsForTests = 1, AcceptThinSeenForTests = new List<double>()
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.AcceptThinRuns);
            int zeros = op.AcceptThinSeenForTests.Count(b => b == 0);
            Assert.Equal(op.AcceptThinSeenForTests.Count, 2 * zeros);
            Assert.Equal(PinnedSelfUnionBooleans * 2, op.AcceptThinSeenForTests.Count);
        }
        const int PinnedSelfUnionBooleans = 1;

        [Fact]
        public void AcceptedRemovedVolume_IsZero_WhenNothingWasAccepted()
        {
            MeshMiteredOffset op = Op(LShape(), 0.02, 1);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.Equal(0, op.AcceptedRemovedVolume);
            Assert.Equal(0, op.AcceptedRemovedComponents);
        }

        // a thin solid in the offset's polyhedra that the rounding removes: the real refusal and acceptance, with no forced run (the thickness is 1/3 of its edge in the work frame)
        static DMesh3 ThinCubeInWorkFrame(int k)
        {
            double e = Math.Pow(2, -k);
            return new TrivialBox3Generator { Box = new Box3d(new Vector3d(5, 0, 0), new Vector3d(e / 2, e / 2, e / 2)) }.Generate().MakeDMesh();
        }

        [Theory]
        [InlineData(20)]
        [InlineData(22)]
        [InlineData(24)]
        public void ARemovedThinSolid_RefusesTheDefaultRuns_AndTheLastRunAcceptsIt(int k)
        {
            DMesh3 input = LShape();
            var plain = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.25 };
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal(0, plain.AcceptThinRuns);
            Assert.Equal(0, plain.AcceptedRemovedVolume);
            var op = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.25, ExtraComponentForTests = ThinCubeInWorkFrame(k) };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal(1, op.AcceptThinRuns);       // (the runs before refused: the real predicate let the last run happen)
            Assert.Equal(1, op.AcceptedRemovedComponents);
            double e3 = Math.Pow(2, -3 * k);
            double ratio = Math.Log(op.AcceptedRemovedVolume / e3, 2.0);      // (the cube's volume in the units of the input: a power of two times e^3)
            Assert.True(Math.Abs(ratio - Math.Round(ratio)) < 1e-9 && ratio >= 0 && ratio < 12, "volume " + op.AcceptedRemovedVolume);
            AssertCleanSolid(op.Result);
            Assert.Equal("", Invariance.Difference(plain.Result, op.Result));      // (what was accepted is gone: the result is the plain one)
        }

        [Fact]
        public void ARemovedSolidThickerThanTheBound_StaysRefused_WithoutALastRunThatHelps()
        {
            // edge 2^-18: its thickness is above 1e-5 d (the rounding refuses it as defective), so nothing is accepted
            var op = new MeshMiteredOffset { Mesh = LShape(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.25, ExtraComponentForTests = ThinCubeInWorkFrame(18) };
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
            Assert.Equal(0, op.AcceptThinRuns);       // (removed solids alone are not what refused it: no last run is spent)
            Assert.Equal(0, op.AcceptedRemovedComponents);
            Assert.Null(op.Result);
        }

        static MeshMiteredOffset ThinOp(DMesh3 input, int k, Similarity sim = null)
        {
            DMesh3 m = sim == null ? new DMesh3(input) : Invariance.Transformed(input, sim);
            return new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = sim == null ? 0.25 : 0.25 * sim.Scale, ExtraComponentForTests = ThinCubeInWorkFrame(k) };
        }

        [Fact]
        public void AcceptedRemovedVolume_IsTheCubeVolume_InTheUnitsOfTheInput_UnderEveryFrame()
        {
            const int k = 22;
            MeshMiteredOffset op0 = ThinOp(LShape(), k);
            Assert.True(op0.Compute(), op0.Error);
            double v0 = op0.AcceptedRemovedVolume;
            Assert.True(v0 > 0);
            // the cube has the volume e^3 in the work frame; the volume in the units of the input is e^3 * 2^(3 scaleExp): a power of two scale of the input multiplies it by its cube
            double e3 = Math.Pow(2, -3 * k);
            double ratio = Math.Log(v0 / e3, 2.0);
            Assert.Equal(0.0, ratio % 3);
            foreach (Similarity sim in Similarity.All()) {
                MeshMiteredOffset op = ThinOp(LShape(), k, sim);
                Assert.True(op.Compute(), sim.Name + ": " + op.Error);
                Assert.Equal(1, op.AcceptedRemovedComponents);
                if (sim.IsExact)
                    Assert.Equal(v0 * sim.Scale * sim.Scale * sim.Scale, op.AcceptedRemovedVolume);       // (the unit of the input: exactly the cube of the scale)
                else
                    Assert.True(op.AcceptedRemovedVolume > 0, sim.Name);      // (a rotation or a shift changes the frame and the rounding of the cube)
            }
        }

        [Fact]
        public void ReusedInstance_ReportsOnlyItsLastCompute()
        {
            MeshMiteredOffset op = ThinOp(LShape(), 22);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.AcceptedRemovedVolume > 0);
            Assert.Equal(1, op.AcceptedRemovedComponents);
            op.ExtraComponentForTests = null;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.AcceptedRemovedVolume);
            Assert.Equal(0, op.AcceptedRemovedComponents);
        }

        [Fact]
        public void AFailureAfterAnAcceptance_LeavesNoReport()
        {
            MeshMiteredOffset op = ThinOp(LShape(), 22);
            // (the result is moved far from the input just before its distances are verified: the verification refuses it)
            MiteredOffsetHooks.SetVerifyHook(op, (res, input, d) => res.SetVertex(res.VertexIndices().First(), new Vector3d(1e3, 1e3, 1e3)));
            Assert.False(op.Compute());
            Assert.NotEqual(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.Equal(0, op.AcceptedRemovedVolume);
            Assert.Equal(0, op.AcceptedRemovedComponents);
        }
    }
}
