using System;
using System.Linq;
using g3;
using Xunit;
using Reasons = g3.MeshRoundingRepair.RemovalReasons;

namespace geometry3Sharp.Tests
{
    /// <summary> what lay inside of a part that the rounding repair removes (#3609, MeshRoundingRepair.EnclosedParts.cs, docs/internal/design/SAFE_ROUNDING.md section 9.7) </summary>
    public class RoundingEnclosedPartTests
    {
        static ExactMeshBoolean Run(DMesh3[] m, ExactMeshBoolean.Operations op, bool without = false, bool swap = false)
        {
            MeshRoundingRepair.KeepEnclosedPartsOnThisThread = without;
            try {
                var b = new ExactMeshBoolean(new DMesh3(m[swap ? 1 : 0]), new DMesh3(m[swap ? 0 : 1]), op);
                Assert.True(b.Compute(), b.Status + " " + b.Error);
                return b;
            } finally {
                MeshRoundingRepair.KeepEnclosedPartsOnThisThread = false;
            }
        }

        static int Enclosed(ExactMeshBoolean b) => b.Rounding.RemovedComponentInfos.Count(i => i.Reason == Reasons.EnclosingPartRemoved);

        /// <summary> the wall of the hollow space goes with the outer wall and is listed; the box stays as it is </summary>
        [Theory]
        [InlineData(4, 34)] [InlineData(10, 30)]
        public void TheHollowSpace_GoesWithItsWall(int side, int thickness)
        {
            DMesh3[] m = HollowPlates.Scene(side, thickness);
            ExactMeshBoolean before = Run(m, ExactMeshBoolean.Operations.Union, without: true), after = Run(m, ExactMeshBoolean.Operations.Union);
            Assert.True(before.RoundingClean && after.RoundingClean);
            Assert.NotEqual("", ExactPlaces.Wrong(before.Result));
            Assert.Equal(16, before.Result.TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(after.Result));
            Assert.Equal(12, after.Result.TriangleCount);
            Assert.Equal(before.Rounding.RemovedComponents + 1, after.Rounding.RemovedComponents);
            MeshRoundingRepair.RemovedComponentInfo info = after.Rounding.RemovedComponentInfos.Single(i => i.Reason == Reasons.EnclosingPartRemoved);
            Assert.Equal(4, info.Triangles);
            Assert.True(info.Volume < 0 && info.Resolvable == false);
        }

        /// <summary> the other direction: the wall of the hollow space is removed, and the solid in it, now inside the solid, goes too </summary>
        [Fact]
        public void TheSolidInAHollowSpace_GoesWithIt()
        {
            DMesh3[] m = HollowPlates.RemovedHollow();
            ExactMeshBoolean before = Run(m, ExactMeshBoolean.Operations.Union, without: true), after = Run(m, ExactMeshBoolean.Operations.Union);
            Assert.True(before.RoundingClean && after.RoundingClean);
            Assert.Equal(40, before.Result.TriangleCount);
            Assert.NotEqual("", ExactPlaces.Wrong(before.Result));
            Assert.Equal(28, after.Result.TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(after.Result));
            MeshRoundingRepair.RemovedComponentInfo info = after.Rounding.RemovedComponentInfos.Single(i => i.Reason == Reasons.EnclosingPartRemoved);
            Assert.True(info.Triangles == 12 && info.Volume > 0);
        }

        /// <summary> a solid in the hollow space is right without it and stays, also with a hollow space of its own: the parts are judged from the outside to the inside, in whatever order they are stored </summary>
        [Theory]
        [InlineData(3, false, 16)] [InlineData(3, true, 16)] [InlineData(4, false, 20)] [InlineData(4, true, 20)]
        public void WhatIsRightWithoutTheWall_Stays(int levels, bool innerFirst, int triangles)
        {
            ExactMeshBoolean b = Run(HollowPlates.Scene(4, 34, levels, innerFirst), ExactMeshBoolean.Operations.Union);
            Assert.True(b.RoundingClean);
            Assert.Equal(1, Enclosed(b));
            Assert.Equal(triangles, b.Result.TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(b.Result));
        }

        /// <summary> the plate is all of the result: it is not emptied (KeepWhenEmptied), but kept whole and not called clean; before, the wall of the hollow space alone was the result, and clean </summary>
        [Fact]
        public void AResultThatIsOnlyThePlate_IsKeptWholeAndNotClean()
        {
            // (the plate minus a box apart from it; its hollow space is an octahedron)
            DMesh3[] m = HollowPlates.Random(311);
            ExactMeshBoolean before = Run(m, ExactMeshBoolean.Operations.Difference, without: true, swap: true), after = Run(m, ExactMeshBoolean.Operations.Difference, swap: true);
            Assert.True(before.RoundingClean);
            Assert.Equal(8, before.Result.TriangleCount);
            Assert.NotEqual("", ExactPlaces.Wrong(before.Result));
            Assert.False(after.RoundingClean);
            Assert.True(after.Rounding.KeptWhenEmptied == 2 && after.Rounding.ScaleDisparity == 2 && after.Rounding.RemovedComponents == 0);
            Assert.Equal(14, after.Result.TriangleCount);
            Assert.Equal("", before.Rounding.NotCleanReason);
            Assert.Contains("2 parts kept although too thin for the rounding", after.Rounding.NotCleanReason);
            Assert.Equal("", ExactPlaces.Wrong(after.Result));
        }

        /// <summary> of random hollow plates only the wrong results change; again, and at scales 2^k, the same bit for bit </summary>
        [Fact]
        public void RandomPlates_OnlyWrongResultsChange()
        {
            int repaired = 0, kept = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3[] m = HollowPlates.Random(seed);
                foreach (var (op, swap) in new[] { (ExactMeshBoolean.Operations.Union, false), (ExactMeshBoolean.Operations.Intersection, false), (ExactMeshBoolean.Operations.Difference, true) }) {
                    ExactMeshBoolean before = Run(m, op, true, swap), after = Run(m, op, false, swap);
                    if (BooleanFuzzCheck.SameBits(before.Result, after.Result, 1) == "") {
                        Assert.Equal(before.RoundingClean, after.RoundingClean);
                        continue;
                    }
                    Assert.True(ExactPlaces.Wrong(before.Result) != "", $"seed {seed} {op}");
                    Assert.True(after.RoundingClean == false || ExactPlaces.Wrong(after.Result) == "", $"seed {seed} {op}");
                    Assert.True(after.RoundingClean || after.Rounding.KeptWhenEmptied > 0, $"seed {seed} {op}");
                    if (Enclosed(after) > 0) ++repaired; else ++kept;
                    Assert.Equal("", BooleanFuzzCheck.SameBits(after.Result, Run(m, op, false, swap).Result, 1));
                    foreach (double f in new[] { Math.Pow(2, -40), Math.Pow(2, 37) }) {
                        ExactMeshBoolean scaled = Run(m.Select(x => BooleanFuzzShapes.Map(x, p => p * f)).ToArray(), op, false, swap);
                        Assert.Equal("", BooleanFuzzCheck.SameBits(after.Result, scaled.Result, f));
                        Assert.Equal(after.RoundingClean, scaled.RoundingClean);
                    }
                }
            }
            Assert.True(repaired >= 5 && kept >= 2, repaired + " " + kept);
        }

        /// <summary> an open mesh has no inside: nothing goes beyond what went before </summary>
        [Fact]
        public void OfAnOpenMesh_NothingMoreGoes()
        {
            DMesh3 plate = HollowPlates.Scene(4, 34)[1];
            foreach (bool open in new[] { false, true }) {
                var mesh = new DMesh3(HollowPlates.Scene(4, 34)[0]);
                MeshEditor.Append(mesh, plate);
                if (open)
                    mesh.RemoveTriangle(0);
                var r = new MeshRoundingRepair(mesh) { SharedPositionsTouch = true };
                r.Apply();
                Assert.Equal(open ? 0 : 1, r.RemovedComponentInfos.Count(i => i.Reason == Reasons.EnclosingPartRemoved));
                Assert.Equal(1, r.RemovedComponentInfos.Count(i => i.Reason != Reasons.EnclosingPartRemoved));
            }
        }

        static MeshRoundingRepair Repair(DMesh3 mesh, int passes = -1)
        {
            var r = new MeshRoundingRepair(mesh) { SharedPositionsTouch = true };
            if (passes >= 0)
                r.MaxPasses = passes;
            r.Apply();
            return r;
        }

        /// <summary> the parts from the inside to the outside, and a second plate: each hollow space goes, each solid in one stays with its own hollow space </summary>
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void TwoPlates_InAnyOrderOfTheirParts(bool innerFirst)
        {
            DMesh3[] m = HollowPlates.Scene(4, 34, 4, innerFirst);
            var mesh = new DMesh3(m[0]);
            MeshEditor.Append(mesh, m[1]);
            MeshEditor.Append(mesh, BooleanFuzzShapes.Map(m[1], p => p + new Vector3d(0, 0, 0.5)));
            MeshRoundingRepair r = Repair(mesh);
            Assert.Equal(2, r.RemovedComponentInfos.Count(i => i.Reason == Reasons.EnclosingPartRemoved));
            Assert.Equal(4, r.RemovedComponents);
            Assert.Equal(12 + 2 * 8, mesh.TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(mesh));
        }

        /// <summary> an inside-out body beside a turned plate, in its box: it was wrong before the plate goes, so it is not for this step to remove </summary>
        [Fact]
        public void WhatWasWrongBefore_Stays()
        {
            DMesh3[] m = HollowPlates.Scene(4, 34);
            var turn = new Quaterniond(Vector3d.AxisZ, 45);
            var corner = new Vector3d(-2, 1, -1);
            var mesh = new DMesh3(m[0]);
            MeshEditor.Append(mesh, BooleanFuzzShapes.Map(m[1], p => corner + turn * (p - corner)));
            DMesh3 body = HollowPlates.InsideOut(corner + new Vector3d(-0.04, 0.1, 0.1), 0.02);
            int size = body.TriangleCount;
            MeshEditor.Append(mesh, body);
            MeshRoundingRepair r = Repair(mesh);
            Assert.Equal(1, r.RemovedComponentInfos.Count(i => i.Reason == Reasons.EnclosingPartRemoved));
            Assert.Equal(12 + size, mesh.TriangleCount);
        }

        /// <summary> without any edit before it the step works too </summary>
        [Fact]
        public void WithoutAnyPass_TheHollowSpaceGoes()
        {
            DMesh3[] m = HollowPlates.Random(311);
            var mesh = new DMesh3(m[0]);
            MeshEditor.Append(mesh, m[1]);
            MeshRoundingRepair r = Repair(mesh, passes: 0);
            Assert.True(r.InitialDegenerate > 0);
            Assert.Equal(1, r.RemovedComponentInfos.Count(i => i.Reason == Reasons.EnclosingPartRemoved));
            Assert.Equal(12, mesh.TriangleCount);
        }

        /// <summary> the volume of a kept plate can be far off: VolumeChange gives the difference, and without the repair the volume is right </summary>
        [Fact]
        public void TheVolumeOfAKeptPlate_IsKnownFromVolumeChange()
        {
            int kept = 0, far = 0, meshLooksClean = 0;
            for (int seed = 0; seed < 100; ++seed) {
                DMesh3[] m = HollowPlates.Random(seed);
                ExactMeshBoolean b = Run(m, ExactMeshBoolean.Operations.Intersection);
                Assert.Equal(b.Rounding.IsClean, b.Rounding.NotCleanReason == "");
                if (b.Rounding.KeptWhenEmptied == 0)
                    continue;
                ++kept;
                var unrepaired = new ExactMeshBoolean(m[0], m[1], ExactMeshBoolean.Operations.Intersection) { SafeRounding = false, ComputeExactVertices = true };
                Assert.True(unrepaired.Compute());
                double exact = SurfaceFingerprint.Of(unrepaired.Result, unrepaired.ResultExactVertices).Volume();
                double raw = BooleanOracle.Volume(unrepaired.Result), result = BooleanOracle.Volume(b.Result);
                Assert.True(Math.Abs(raw - exact) <= 0.02 * exact, $"seed {seed}: {raw} {exact}");
                Assert.True(Math.Abs(result - b.Rounding.VolumeChange - exact) <= 0.02 * exact, $"seed {seed}");
                far += Math.Abs(result - exact) > exact ? 1 : 0;
                meshLooksClean += gs.MeshRobustRepair.NotCleanReason(b.Result) == "" ? 1 : 0;
                Assert.Contains("parts kept although too thin", b.Rounding.NotCleanReason);
            }
            Assert.True(kept >= 3 && far >= 1, $"{kept} {far} {meshLooksClean}");
        }

        /// <summary> a hollow space whose corners all lie on parts that stay: the middles of its triangles decide, without the removed wall </summary>
        [Fact]
        public void CornersOnPartsThatStay_TheMiddlesDecideWithoutTheWall()
        {
            DMesh3 mesh = HollowPlates.HollowBetweenFourSolids();
            MeshRoundingRepair r = Repair(mesh, passes: 0);
            Assert.Equal(1, r.RemovedComponentInfos.Count(i => i.Reason == Reasons.EnclosingPartRemoved));
            Assert.Equal(16, mesh.TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(mesh));
        }
    }
}
