using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Lids that vanish in the repair, where the end of the lid says nothing about the space behind it (PR 4129)
    public class SolidBooleanPipelineShutOffTests
    {
        static DMesh3 Box(double x, double y, double z, double X, double Y, double Z)
        {
            return new DMesh3(DegenerateFamilies.Box(new Vector3d(x, y, z), new Vector3d(X, Y, Z)), false, MeshComponents.None);
        }

        static DMesh3 Minus(DMesh3 a, DMesh3 b)
        {
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference);
            Assert.True(op.Compute());
            return new DMesh3(op.Result, true);
        }

        // a rectangle of n x n cells across the axis z, or across x
        static void Lid(DMesh3 m, double u0, double v0, double u1, double v1, double at, int n, bool acrossX, bool turned, bool other = false, double peak = 0)
        {
            int first = m.MaxVertexID;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double u = u0 + (u1 - u0) * i / n, v = v0 + (v1 - v0) * j / n;
                    m.AppendVertex(acrossX ? new Vector3d(at, u, v) : new Vector3d(u, v, at + peak * (1 - Math.Max(Math.Abs(2.0 * i / n - 1), Math.Abs(2.0 * j / n - 1)))));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = first + j * (n + 1) + i, b = a + 1, c = b + n + 1, d = a + n + 1;
                    foreach (Index3i t in other ? new[] { new Index3i(a, b, d), new Index3i(b, c, d) } : new[] { new Index3i(a, b, c), new Index3i(a, c, d) })
                        m.AppendTriangle(t.a, turned ? t.c : t.b, turned ? t.b : t.c);
                }
        }

        static int AssertNotLostUnsaid(DMesh3 m, double share, ExactMeshBoolean.OrientationModes mode = ExactMeshBoolean.OrientationModes.Refuse, bool canBeRefused = false)
        {
            int answered = 0;
            foreach (bool turned in new[] { false, true }) {
                DMesh3 a = new DMesh3(m), b = Box(10, 0, 0, 11, 1, 1);
                if (turned)
                    foreach (DMesh3 x in new[] { a, b })
                        MeshTransforms.Rotate(x, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
                var p = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union) { RepairOnRefusalRefuseNotConfirmed = false, Orientation = mode };
                if (p.Compute() == false)
                    continue;
                ++answered;
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.InRange(p.Report.LeftOutVolumeShare, 0.4 * share, 2.5 * share);
            }
            Assert.True(answered > 0 || canBeRefused);
            return answered;
        }

        [Theory]
        [InlineData(1)] [InlineData(5)]
        public void ALidThatReachesIntoTheWallsOfItsPit_IsNotLostUnsaid(int n)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, .5, 3, 3, 3));
            Lid(m, .6, .6, 3.4, 3.4, 1.98, n, false, false);
            AssertNotLostUnsaid(m, 6.0 / 27);
        }

        [Theory]
        [InlineData(1, false)] [InlineData(4, false)] [InlineData(2, true)] [InlineData(80, false)]
        public void ATunnelWithALidAtEachEnd_IsNotLostUnsaid(int n, bool bothSides)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 3), Box(-1, 1, 1, 5, 3, 2));
            foreach (double x in new[] { -.001, 4.001 })
                foreach (bool turned in bothSides ? new[] { false, true } : new[] { false })
                    Lid(m, .8, .8, 3.2, 2.2, x, n, true, turned);
            AssertNotLostUnsaid(m, 8.0 / 41);
        }

        // the winding number of the file is near one half in such a tunnel (near one with lids stored twice), so the file does not say that it is solid
        public static System.Collections.Generic.IEnumerable<object[]> Tunnels()
        {
            foreach (var mode in new[] { ExactMeshBoolean.OrientationModes.Refuse, ExactMeshBoolean.OrientationModes.AreaMajority, ExactMeshBoolean.OrientationModes.ByNesting })
                foreach (double height in new[] { .3, 1, 1.5, 3 })
                    for (int stored = 1; stored <= 3; ++stored)      // (once, twice, twice with other triangles)
                        yield return new object[] { mode, height, stored };      // (the lids of a flat block are so large a part of it that it can be refused as open wide)
        }

        [Theory]
        [MemberData(nameof(Tunnels))]
        public void ATunnelWithLidsStoredOnceOrTwice_IsNotLostUnsaid(ExactMeshBoolean.OrientationModes mode, double height, int stored)
        {
            int answered = 0;
            // (above the block or in its walls, facing the same way or both outward)
            foreach (double above in new[] { .001, -.02 })
                foreach (bool turned in new[] { false, true })
                    foreach (bool outward in new[] { false, true }) {
                        DMesh3 m = Minus(Box(0, 0, 0, 8, 8, height), Box(1, 1, -1, 3, 3, height + 1));
                        foreach (bool top in new[] { false, true })
                            for (int k = 0; k < Math.Min(stored, 2); ++k)
                                Lid(m, .9, .9, 3.1, 3.1, top ? height + above : -above, 1, false, turned != (outward && !top), k == 1 && stored == 3);
                        answered += AssertNotLostUnsaid(m, 4 * height / (60 * height + 1), mode, true);
                    }
            Assert.True(answered > 0 || height < 1.5);
        }

        // AreaMajority lets lids stored twice cancel without a repair. No check by points looks at such a result, so it does not matter that the file says solid (1.1) in the middle of the tunnel
        [Fact]
        public void ATunnelThatNoRepairClosed_CountsInFull()
        {
            DMesh3 m = Minus(Box(0, 0, 0, 8, 8, 1.5), Box(1, 1, -1, 3, 3, 3));
            for (int k = 0; k < 2; ++k) {
                Lid(m, .9, .9, 3.1, 3.1, 1.501, 1, false, false);
                Lid(m, .9, .9, 3.1, 3.1, -.001, 1, false, true);
            }
            var p = new SolidBooleanPipeline(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
            Assert.True(p.Compute(), p.Error);
            Assert.Empty(p.Report.RepairedInputs);
            Assert.InRange(p.Report.LeftOutVolumeShare, 1.8 * 6 / 91, 2.1 * 6 / 91);      // (each lid counts the tunnel: an upper bound)
        }

        // ByNesting keeps one of the two boxes, so nothing is lost
        [Fact]
        public void ASolidStoredTwice_IsNotMarked()
        {
            foreach (var mode in new[] { ExactMeshBoolean.OrientationModes.Refuse, ExactMeshBoolean.OrientationModes.AreaMajority, ExactMeshBoolean.OrientationModes.ByNesting }) {
                DMesh3 m = Box(0, 0, 0, 4, 4, 4);
                for (int k = 0; k < 2; ++k)
                    MeshEditor.Append(m, Box(6, 0, 0, 8, 2, 2));
                var p = new SolidBooleanPipeline(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union) { Orientation = mode };
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(73, MeshMeasurements.VolumeArea(p.Result, p.Result.TriangleIndices(), p.Result.GetVertex).x, 9);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
                Assert.Empty(p.Report.LeftOutParts);
            }
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ACuttingSurface_IsNoLostPart(bool turned)
        {
            var sheet = new DMesh3();
            Lid(sheet, -1, -1, 5, 5, 2, 3, false, turned, false, .5);
            var p = new SolidBooleanPipeline(Box(0, 0, 0, 4, 4, 4), sheet, ExactMeshBoolean.Operations.Difference);
            Assert.True(p.Compute(), p.Error);
            Assert.Empty(p.Report.LeftOutParts);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // the roof stops all steep ways up from the lid
        [Fact]
        public void ALidOverAPitUnderARoof_IsNotLostUnsaid()
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, .5, 3, 3, 3));
            MeshEditor.Append(m, Box(-1, -1, 3, 5, 5, 4));
            Lid(m, 0, 0, 4, 4, 2, 1, false, false);
            Lid(m, 0, 0, 4, 4, 2, 1, false, true);
            AssertNotLostUnsaid(m, 6.0 / 63);
        }

        // so near the top of the block that a point of a triangle can have the solid right below it
        [Theory]
        [InlineData(ExactMeshBoolean.OrientationModes.Refuse)] [InlineData(ExactMeshBoolean.OrientationModes.AreaMajority)]
        public void ALidOfTwoLayersThatLiesOnItsBlock_IsNotLostUnsaid(ExactMeshBoolean.OrientationModes mode)
        {
            // (the pit lies beside the points that are asked first)
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(.5, 2.4, .5, 3.5, 3.5, 3));
            Lid(m, 0, 0, 4, 4, 2 + 1e-6, 1, false, false);
            Lid(m, 0, 0, 4, 4, 2 + 1e-6, 1, false, true, true);
            AssertNotLostUnsaid(m, 4.95 / 28.05, mode);
        }

        // two layers with other triangles over a low pyramid enclose thin bodies that are inside out: the boolean drops them, and the lid with them
        [Theory]
        [InlineData(1e-3)] [InlineData(1e-4)]
        public void AThinInsideOutLid_IsNotLostUnsaid(double peak)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, .5, 3, 3, 3));
            Lid(m, .5, .5, 3.5, 3.5, 2 + peak, 2, false, false, false, peak);
            Lid(m, .5, .5, 3.5, 3.5, 2 + peak, 2, false, true, true, peak);
            AssertNotLostUnsaid(m, 6.0 / 27);
        }

        // the repair marks that it lost the lid. Alone it would then exchange its result (ResolveLostParts); the boolean only hands the mark on, on both ways to a repair
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void AThinInsideOutLid_TheMarkOfTheRepairChangesNothing(bool onRefusal)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, .5, 3, 3, 3));
            Lid(m, .5, .5, 3.5, 3.5, 2.001, 2, false, false, false, 1e-3);
            Lid(m, .5, .5, 3.5, 3.5, 2.001, 2, false, true, true, 1e-3);
            if (!onRefusal)
                m.RemoveTriangle(0);        // (InputRepair repairs open inputs only)
            SolidBooleanPipeline first = null;
            foreach (bool mark in new[] { false, true }) {
                var p = new SolidBooleanPipeline(new DMesh3(m), Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union) { RepairOnRefusal = onRefusal, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => r.MarkLostSurface = mark };
                if (!onRefusal) {
                    p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                    p.SkipAutoRepairForTests = true;
                }
                Assert.True(p.Compute(), p.Error);
                SolidBooleanInputRepair x = Assert.Single(p.Report.RepairedInputs);
                Assert.Equal(mark, x.RepairLosses.HasFlag(MeshRobustRepair.Losses.OuterSurface));
                first = first ?? p;
                Assert.Equal((first.Report.RepairedInputs[0].TrianglesAfter, first.Report.RepairedInputs[0].VolumeAfter, first.Report.RepairVolumeNotConfirmed), (x.TrianglesAfter, x.VolumeAfter, p.Report.RepairVolumeNotConfirmed));
                Assert.Equal("", Invariance.Difference(first.Result, p.Result));
            }
        }

        // the same sheet beside the block, or on it where there is no pit, or some way above it, shuts nothing off: no mark
        [Theory]
        [InlineData(6, 2.5)] [InlineData(.5, 2.001)] [InlineData(.5, 2.5)] [InlineData(1, 2.3)]
        public void ASheetThatShutsNothingOff_IsNotMarked(double x, double z)
        {
            DMesh3 m = Box(0, 0, 0, 4, 4, 2);
            Lid(m, x, .5, x + 2, 2.5, z, 3, false, false);
            Lid(m, x, .5, x + 2, 2.5, z, 3, false, true);
            foreach (Similarity frame in Similarity.All()) {
                var p = new SolidBooleanPipeline(Invariance.Transformed(m, frame), Invariance.Transformed(Box(10, 0, 0, 11, 1, 1), frame), ExactMeshBoolean.Operations.Union);
                Assert.True(p.Compute(), p.Error);
                Assert.Single(p.Report.LeftOutParts);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
            }
        }

        // the same over a wide plate: flat ways end at it as well, but far beside the sheet
        [Fact]
        public void ASheetAboveAWidePlate_IsNotMarked()
        {
            DMesh3 m = Box(-5, -5, 0, 7, 7, .3);
            Lid(m, 0, 0, 2, 2, .8, 2, false, false);
            Lid(m, 0, 0, 2, 2, .8, 2, false, true);
            var p = new SolidBooleanPipeline(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.Single(p.Report.LeftOutParts);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // a room that is wider than its two openings: the ways end where the ceiling is above them, not the lid
        [Fact]
        public void TheLidsOfAWideRoom_AreNotLostUnsaid()
        {
            DMesh3 m = Minus(Minus(Box(0, 0, 0, 4, 4, 2), Box(.2, .2, .2, 3.8, 3.8, 1.8)), Box(1.5, 1.5, -1, 2.5, 2.5, 3));
            foreach (bool turned in new[] { false, true }) {
                Lid(m, 1.4, 1.4, 2.6, 2.6, 2.001, 2, false, turned);
                Lid(m, 1.4, 1.4, 2.6, 2.6, -.001, 2, false, turned);
            }
            AssertNotLostUnsaid(m, 0.4);
        }

        // lids as wide as their tunnel that stand off it by 4 % of the width: the flattest ways leave through the slit
        // (or a tenth of the width of a slot, where most of the flat ways still end)
        [Theory]
        [InlineData(1.5, .05, .2)] [InlineData(1.7, .07, .12)]
        public void LidsThatStandOffTheirTunnel_AreNotLostUnsaid(double from, double off, double share)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(from, .5, -1, 4 - from, 3.5, 3));
            Lid(m, from, .5, 4 - from, 3.5, 2 + off, 2, false, false);
            Lid(m, from, .5, 4 - from, 3.5, -off, 2, false, false);
            AssertNotLostUnsaid(m, share);
        }

        // a lid that lies aslant a little above its pit: flat ways leave below its high side, but the space is much deeper than the rim is high
        [Theory]
        [InlineData(.4, .28, false)] [InlineData(.8, .2, true)] [InlineData(1.2, .139, false)] [InlineData(1.2, .139, true)]
        public void AnAslantLidAboveItsPit_IsNotLostUnsaid(double floor, double share, bool bothSides)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, floor, 3, 3, 3));
            foreach (bool turned in bothSides ? new[] { false, true } : new[] { false }) {
                int a = m.AppendVertex(new Vector3d(1, 1, 2.1)), b = m.AppendVertex(new Vector3d(3, 1, 2.3)), c = m.AppendVertex(new Vector3d(3, 3, 2.3)), d = m.AppendVertex(new Vector3d(1, 3, 2.1));
                m.AppendTriangle(a, turned ? c : b, turned ? b : c);
                m.AppendTriangle(a, turned ? d : c, turned ? c : d);
            }
            AssertNotLostUnsaid(m, share);
        }

        // a tub of two layers without the narrow side at its rim: the file says that the wall between them is solid, but the wall is thinner than the check by points sees.
        // The space in the tub is open, so only the size of the lost layers tells
        [Theory]
        [InlineData(.001)] [InlineData(.003)]
        public void ALostTubWithAThinWall_IsNotLostUnsaid(double wall)
        {
            DMesh3 m = Box(0, 0, 0, 4, 4, 2);
            for (int k = 0; k < 2; ++k) {
                DMesh3 tub = Box(6 + k * wall, k * wall, k * wall, 8 - k * wall, 2 - k * wall, 2 - k * wall);
                double top = tub.CachedBounds.Max.z;
                foreach (int t in new System.Collections.Generic.List<int>(tub.TriangleIndices()))
                    if (tub.GetTriCentroid(t).z > top - 1e-9)
                        tub.RemoveTriangle(t);
                if (k == 1)
                    tub.ReverseOrientation();
                MeshEditor.Append(m, tub);
            }
            var p = new SolidBooleanPipeline(m, Box(1, 1, 1, 9, 3, 3), ExactMeshBoolean.Operations.Union);
            Assert.False(p.Compute());
            Assert.True(p.Report.RepairResultRefused);
            p.RepairOnRefusalRefuseNotConfirmed = false;
            Assert.True(p.Compute(), p.Error);
            Assert.NotEmpty(p.Report.LeftOutParts);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a lost triangle can be too small to have a normal: the thin box is inside out, so the boolean drops it
        [Theory]
        [InlineData(1e-13)] [InlineData(1e-16)] [InlineData(1e-17)]
        public void ALostPieceTooThinForANormal_IsNoError(double thickness)
        {
            DMesh3 m = Box(-1, 0, 0, 3, 4, 2), thin = Box(0, 5, 0, thickness, 5.4, .4);
            thin.ReverseOrientation();
            MeshEditor.Append(m, thin);
            Lid(m, 0, .5, 2, 2.5, 3, 1, false, false);
            Lid(m, 0, .5, 2, 2.5, 3, 1, false, true);
            var p = new SolidBooleanPipeline(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.InRange(MeshMeasurements.VolumeArea(p.Result, p.Result.TriangleIndices(), p.Result.GetVertex).x, 32.999, 33.001);
        }

        // a lid with a vertex on one of its edges, closed by a triangle without area
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ALidWithATriangleWithoutArea_IsNotLostUnsaid(bool bothSides)
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, .5, 3, 3, 3));
            foreach (bool turned in bothSides ? new[] { false, true } : new[] { false }) {
                int a = m.MaxVertexID;
                foreach (Vector3d p in new[] { new Vector3d(1, 1, 2), new Vector3d(3, 1, 2), new Vector3d(3, 3, 2), new Vector3d(1, 3, 2), new Vector3d(2, 2, 2) })
                    m.AppendVertex(p);
                foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 4), new Index3i(0, 4, 3), new Index3i(4, 2, 3) })
                    m.AppendTriangle(a + t.a, a + (turned ? t.c : t.b), a + (turned ? t.b : t.c));
            }
            AssertNotLostUnsaid(m, 6.0 / 27);
        }

        // a slot in each wall of the tunnel lets one way out from many points of the lids, and rarely two: the space counts nearly as without the slots
        [Fact]
        public void AWayThroughASlot_DoesNotOpenTheTunnel()
        {
            double lost(bool slots) {
                DMesh3 m = Minus(Box(.9, .9, 0, 3.1, 3.1, 1.5), Box(1, 1, -1, 3, 3, 3));
                if (slots)
                    foreach (DMesh3 slot in new[] { Box(.5, 1.6, .5, 3.5, 1.9, 1), Box(1.6, .5, .5, 1.9, 3.5, 1) })
                        m = Minus(m, slot);
                double solid = Invariance.Volume(m) + 1;
                for (int k = 0; k < 2; ++k) {
                    Lid(m, .95, .95, 3.05, 3.05, 1.501, 1, false, false);
                    Lid(m, .95, .95, 3.05, 3.05, -.001, 1, false, true);
                }
                var p = new SolidBooleanPipeline(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
                Assert.True(p.Compute(), p.Error);
                Assert.Empty(p.Report.RepairedInputs);
                return p.Report.LeftOutVolumeShare * solid;
            }
            Assert.InRange(lost(true) / lost(false), 0.95, 1.05);
        }

        // many lost lids are shared among the threads, a few are asked one after the other: each counts the same, in every run and frame
        [Fact]
        public void ManyLids_CountLikeOneEach_InEveryFrame_AndRun()
        {
            DMesh3 blocks(int n) {
                var m = new DMesh3();
                for (int i = 0; i < n; ++i) {
                    DMesh3 tunnel = Minus(Box(0, 0, 0, 8, 8, 1.5), Box(1, 1, -1, 3, 3, 3));
                    for (int k = 0; k < 2; ++k) {
                        Lid(tunnel, .9, .9, 3.1, 3.1, 1.501, 1, false, i % 2 == 1);
                        Lid(tunnel, .9, .9, 3.1, 3.1, -.001, 1, false, i % 2 == 0);
                    }
                    MeshTransforms.Translate(tunnel, new Vector3d(12 * (i % 3), 12 * (i / 3), 0));
                    MeshEditor.Append(m, tunnel);
                }
                return m;
            }
            (double share, int parts) lost(DMesh3 m, Similarity frame = null) {
                DMesh3 far = Box(-20, 0, 0, -19, 1, 1);
                if (frame != null) {
                    m = Invariance.Transformed(m, frame);
                    far = Invariance.Transformed(far, frame);
                }
                var p = new SolidBooleanPipeline(m, far, ExactMeshBoolean.Operations.Union) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
                Assert.True(p.Compute(), p.Error);
                Assert.Empty(p.Report.RepairedInputs);
                return (p.Report.LeftOutVolumeShare, p.Report.LeftOutParts.Count);
            }
            var few = lost(blocks(3));
            var many = lost(blocks(9));
            Assert.Equal(6, few.parts);
            Assert.Equal(18, many.parts);
            Assert.InRange(few.share, 1.8 * 6 / 91, 2.1 * 6 / 91);      // (each lid counts its tunnel)
            Assert.InRange(many.share, 1.8 * 6 / 91, 2.1 * 6 / 91);
            Assert.Equal(many, lost(blocks(9)));
            foreach (Similarity frame in Similarity.All()) {
                var here = lost(blocks(9), frame);
                Assert.Equal(18, here.parts);
                if (frame == Similarity.Pow2Small || frame == Similarity.Pow2Large)
                    Assert.Equal(many, here);
                else
                    Assert.InRange(here.share, 0.8 * many.share, 1.25 * many.share);
            }
        }

        // the size of the space is the same in every frame (bit for bit when scaled by a power of two) and in every run, with the loops one after the other as well
        [Fact]
        public void TheSpaceBehindALid_IsTheSameInEveryFrame_AndRun()
        {
            DMesh3 m = Minus(Box(0, 0, 0, 4, 4, 2), Box(1, 1, .5, 3, 3, 3));
            Lid(m, .6, .6, 3.4, 3.4, 1.98, 3, false, false);
            double share(DMesh3 a, DMesh3 b) {
                var p = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union) { RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalRemember = false };
                Assert.True(p.Compute(), p.Error);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                return p.Report.LeftOutVolumeShare;
            }
            DMesh3 far = Box(10, 0, 0, 11, 1, 1);
            double plain = share(m, far);
            Assert.Equal(plain, share(m, far));
            foreach (Similarity frame in Similarity.All()) {
                double here = share(Invariance.Transformed(m, frame), Invariance.Transformed(far, frame));
                if (frame == Similarity.Pow2Small || frame == Similarity.Pow2Large)
                    Assert.Equal(plain, here);
                else
                    Assert.InRange(here, 0.8 * plain, 1.25 * plain);
            }
        }
    }
}
