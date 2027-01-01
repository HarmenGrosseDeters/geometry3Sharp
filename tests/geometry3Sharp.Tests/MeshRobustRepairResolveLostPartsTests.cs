using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3413: MeshRobustRepair.ResolveLostParts: an exact result that is marked as lacking outside surface of a solid (half of a body whose other half is inside out) is replaced by the resolve
    /// with the nonzero rule; every other result stays as it is, bit for bit
    /// </summary>
    public class MeshRobustRepairResolveLostPartsTests
    {
        const int Sections = 24;
        const double Depth = 3;

        // a closed body whose section is a figure eight: the lobe at x > 0 (scaled by large) has winding number 1, the one at x < 0 has -1
        static DMesh3 ClosedEight(double large, double depth = Depth)
        {
            var m = new DMesh3();
            int front = m.AppendVertex(Vector3d.Zero), back = m.AppendVertex(new Vector3d(0, depth, 0));
            for (int i = 0; i < Sections; ++i) {
                double t = 2 * Math.PI * (i + 0.5) / Sections, x = 2 * Math.Cos(t);
                for (int j = 0; j < 2; ++j)
                    m.AppendVertex(new Vector3d(x > 0 ? large * x : x, j * depth, Math.Sin(2 * t)));
            }
            for (int i = 0; i < Sections; ++i) {
                int a = 2 + 2 * i, b = 2 + 2 * ((i + 1) % Sections);
                m.AppendTriangle(a, a + 1, b + 1);
                m.AppendTriangle(a, b + 1, b);
                m.AppendTriangle(front, a, b);
                m.AppendTriangle(back, b + 1, a + 1);
            }
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            Assert.True(m.IsClosed());
            return m;
        }
        static readonly Vector3d InLarge = new Vector3d(1.5, 1.4, 0.05), InSmall = new Vector3d(-1.2, 1.4, 0.05), Outside = new Vector3d(0.05, 1.4, 0.8);

        // (half of the body is lost without the option: such a result is refused by default)
        static MeshRobustRepair Repair(DMesh3 m, bool on)
        {
            return new MeshRobustRepair(new DMesh3(m)) { ResolveLostParts = on, MaxLostSurfaceShare = 1 };
        }
        static double Winding(DMesh3 m, Vector3d p) { return new DMeshAABBTree3(m, true).WindingNumber(p); }
        static void AssertBothHalves(MeshRobustRepair r)
        {
            Assert.True(r.ResolvedOpenInput, r.ResultPath + " " + r.ResultLosses);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.InRange(r.LostSurfaceShare, -1e-9, 1e-3);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed() && Invariance.AllFinite(r.Mesh));
            Assert.InRange(Winding(r.Mesh, InLarge), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, InSmall), 0.99, 1.01);
            Assert.InRange(Winding(r.Mesh, Outside), -0.01, 0.01);
        }

        [Fact]
        public void TheHalfThatIsInsideOut_IsBack()
        {
            DMesh3 input = ClosedEight(1.5);
            MeshRobustRepair off = Repair(input, false);
            Assert.True(off.Apply());
            Assert.False(off.ResolvedOpenInput);
            Assert.True((off.ResultLosses & MeshRobustRepair.Losses.OuterSurface) != 0, off.ResultPath + " " + off.ResultLosses);
            Assert.InRange(Winding(off.Mesh, InSmall), -0.01, 0.01);
            var refuses = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, ResolveLostParts = false };
            Assert.False(refuses.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, refuses.ResultReason);
            Assert.Equal("", Invariance.Difference(off.Mesh, refuses.Mesh));

            // (twice on one instance)
            MeshRobustRepair on = Repair(input, true);
            on.ResultVolumeSamples = 5000;
            DMesh3 first = null;
            for (int run = 0; run < 2; ++run) {
                on.Mesh = new DMesh3(input);
                Assert.True(on.Apply());
                AssertBothHalves(on);
                // (the figures are those of this result, not of the half that it replaced: the small half is no solid in the file)
                Assert.InRange(on.ResultVolumeExtra, 0.5, 0.8);
                Assert.InRange(on.ResultVolumeMissing, 0, 0.01);
                first = first ?? on.Mesh;
                Assert.Equal("", Invariance.Difference(first, on.Mesh));
            }
            // the flag does not outlive its run
            on.Mesh = Invariance.Transformed(off.Mesh, Similarity.All().First());
            Assert.True(on.Apply());
            Assert.False(on.ResolvedOpenInput);
        }

        [Fact]
        public void InEveryFrame_BothHalvesAreBack()
        {
            DMesh3 input = ClosedEight(1.5), first = null;
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepair r = Repair(Invariance.Transformed(input, sim), true);
                Assert.True(r.Apply(), sim.Name);
                Assert.True(r.ResolvedOpenInput, sim.Name);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.InRange(Winding(back, InSmall), 0.99, 1.01);
                Assert.InRange(Winding(back, InLarge), 0.99, 1.01);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        /// <summary>
        /// triangles that the file stores twice by mistake (#3654) are left out in the second repair as in the first one: the same result as without them, in both halves of the body
        /// </summary>
        [Fact]
        public void CopiesOfTriangles_AreLeftOutInTheSecondRepairToo()
        {
            DMesh3 input = ClosedEight(1.5), copies = new DMesh3(input);
            foreach (int t in new[] { 0, 2 * Sections + 1, 4 * Sections - 6 }) {
                Index3i v = input.GetTriangle(t);
                copies.AppendTriangle(copies.AppendVertex(input.GetVertex(v.a)), copies.AppendVertex(input.GetVertex(v.b)), copies.AppendVertex(input.GetVertex(v.c)));
            }
            MeshRobustRepair plain = Repair(input, true), r = Repair(copies, true), off = Repair(copies, false);
            Assert.True(plain.Apply() && off.Apply());
            Assert.Equal(3, off.RepeatedTrianglesDropped);
            Assert.True(off.ResultLosses.HasFlag(MeshRobustRepair.Losses.OuterSurface), off.ResultPath + " " + off.ResultLosses);
            for (int run = 0; run < 2; ++run) {
                r.Mesh = new DMesh3(copies);
                Assert.True(r.Apply());
                AssertBothHalves(r);
                Assert.Equal(3, r.RepeatedTrianglesDropped);
                Assert.Equal(off.UsedFullReading, r.UsedFullReading);
                Assert.Equal("", Invariance.Difference(new DMesh3(plain.Mesh, true), new DMesh3(r.Mesh, true)));
            }
        }

        /// <summary> the measures of the result are those of the mesh that is returned </summary>
        [Fact]
        public void TheReport_IsThatOfTheNewResult()
        {
            MeshRobustRepair r = Repair(ClosedEight(1.5), true);
            r.MeasureLostArea = r.MeasureResultVolumeIoU = true;
            Assert.True(r.Apply());
            AssertBothHalves(r);
            Assert.InRange(r.LostOutsideShare, 0, 1e-3);
            MeshRobustRepair off = Repair(ClosedEight(1.5), false);
            off.MeasureLostArea = off.MeasureResultVolumeIoU = true;
            Assert.True(off.Apply());
            Assert.True(off.LostOutsideShare > 0.1);
            Assert.True(Math.Abs(off.ResultVolumeIoU - r.ResultVolumeIoU) > 0.1, off.ResultVolumeIoU + " " + r.ResultVolumeIoU);
            // of the resolve that gave the new result, as where the nonzero rule is asked for from the start
            MeshRobustRepair open = new MeshRobustRepair(ClosedEight(1.5)) { ResolveOpenInputs = true };
            Assert.True(open.Apply() && open.ResolvedOpenInput);
            foreach (var (expected, actual) in new (object, object)[] {
                (open.ExactResolveRoundsUsed, r.ExactResolveRoundsUsed), (open.ExactResolveSelfIntersections, r.ExactResolveSelfIntersections), (open.ExactRoundingEdits, r.ExactRoundingEdits),
                (open.TopologyChanged, r.TopologyChanged), (open.GenusBefore, r.GenusBefore), (open.GenusAfter, r.GenusAfter), (open.HollowSpacesPutBack, r.HollowSpacesPutBack) })
                Assert.Equal(expected, actual);
            Assert.NotEqual(off.ExactRoundingEdits, r.ExactRoundingEdits);
        }

        /// <summary> only open surface is lacking: such a file does not say what is solid there, and on real files the second resolve got some of them slightly wrong. The result stays </summary>
        [Fact]
        public void AMarkForOpenSurface_IsLeftAlone()
        {
            // a box, and beside it the eight without its ends, partly in the box, and so short that its winding number is below 1/2 nearly everywhere
            const double Short = 0.4;
            DMesh3 input = ClosedEight(1.5, Short);
            foreach (int t in input.TriangleIndices().ToArray())
                if (input.GetTriCentroid(t).y < 0.01 || input.GetTriCentroid(t).y > Short - 0.01)
                    input.RemoveTriangle(t);
            MeshEditor.Append(input, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(4.9, 0, 0), 3 * Vector3d.One) }.Generate().MakeDMesh());
            MeshRobustRepair off = Repair(input, false), on = Repair(input, true);
            off.PassThroughCleanParts = on.PassThroughCleanParts = false;
            Assert.True(off.Apply() && on.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, off.ResultPath);
            // (and the wall of the box, seen through the open ends of the eight, is inside the solid now. OuterSurface: only the narrow wedge where the walls of the eight cross reads as solid, and LostSolidLength sees that it is gone)
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface | MeshRobustRepair.Losses.NarrowSpace | MeshRobustRepair.Losses.OuterSurface, off.ResultLosses);
            Assert.InRange(off.LostSolidLength * off.SolidifyResolution, 1, 6);
            Assert.False(on.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        [Fact]
        public void ItIsTheDefault_AndNeedsTheMark()
        {
            var r = new MeshRobustRepair(ClosedEight(1.5));
            Assert.True(r.Apply());
            AssertBothHalves(r);
            // (nothing is measured with MarkLostSurface = false, so nothing says that something is lacking)
            MeshRobustRepair off = Repair(ClosedEight(1.5), false), unmarked = Repair(ClosedEight(1.5), true);
            unmarked.MarkLostSurface = false;
            Assert.True(off.Apply() && unmarked.Apply());
            Assert.False(unmarked.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(off.Mesh, unmarked.Mesh));
        }

        /// <summary> cancelled in the second repair: the first result is complete, and stays with its mark </summary>
        [Fact]
        public void ACancelInTheSecondRepair_LeavesTheFirstResult()
        {
            int polls = 0, all = 0;
            MeshRobustRepair off = Repair(ClosedEight(1.5), false), whole = Repair(ClosedEight(1.5), true);
            // (from the end of the first mark until the second result has taken the place of the first)
            off.CancelF = () => { if (off.PhaseMilliseconds.ContainsKey("lost_surface") == false) System.Threading.Interlocked.Increment(ref polls); return false; };
            whole.CancelF = () => { if (whole.ResolvedOpenInput == false) System.Threading.Interlocked.Increment(ref all); return false; };
            Assert.True(off.Apply() && whole.Apply());
            Assert.True(all > polls + 5, polls + " " + all);
            for (int at = polls; at < all; ++at) {
                int n = 0;
                MeshRobustRepair r = Repair(ClosedEight(1.5), true);
                r.CancelF = () => System.Threading.Interlocked.Increment(ref n) > at;
                Assert.True(r.Apply());
                Assert.False(r.ResolvedOpenInput);
                Assert.Equal(off.ResultLosses, r.ResultLosses);
                Assert.Equal("", Invariance.Difference(off.Mesh, r.Mesh));
            }
        }

        /// <summary> nothing is marked: the same result, and no second repair </summary>
        [Fact]
        public void AResultWithoutTheMark_IsTheSame()
        {
            // (two boxes that overlap; and a large box beside a small eight: its lost half is below 1 % of the surface)
            DMesh3 boxes = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            MeshEditor.Append(boxes, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(1.3, 0.1, 0.2), 0.7 * Vector3d.One) }.Generate().MakeDMesh());
            DMesh3 small = ClosedEight(1.5);
            MeshEditor.Append(small, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(40, 0, 0), 20 * Vector3d.One) }.Generate().MakeDMesh());
            foreach (DMesh3 input in new[] { boxes, small }) {
                MeshRobustRepair off = Repair(input, false), on = Repair(input, true);
                Assert.True(off.Apply() && on.Apply());
                Assert.False(on.ResolvedOpenInput);
                Assert.Equal(off.ResultPath, on.ResultPath);
                Assert.Equal(off.ResultLosses, on.ResultLosses);
                Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
            }
        }

        /// <summary>
        /// a hollow in the lobe that runs the other way round, its wall turned along with that lobe: empty in the file, and in the marked result. The nonzero rule would fill it (its wall has the
        /// winding number of a body by itself). A box that crosses the lobe and reaches into the hollow hides that from the other checks; the marked result stays
        /// </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AHollowInTheHalfThatIsInsideOut_IsNotFilled(bool crossed)
        {
            DMesh3 input = EightWithAHollow(crossed);
            Assert.InRange(Winding(input, InHollow), -0.01, 0.01);
            MeshRobustRepair off = Repair(input, false), on = Repair(input, true);
            Assert.True(off.Apply() && on.Apply());
            Assert.InRange(Winding(off.Mesh, InHollow), -0.01, 0.01);
            Assert.InRange(Winding(on.Mesh, InHollow), -0.01, 0.01);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh, true));
        }
        static readonly Vector3d InHollow = new Vector3d(-1.2, 1.1, 0.05);
        static DMesh3 EightWithAHollow(bool crossed)
        {
            DMesh3 m = ClosedEight(1.5);
            MeshEditor.Append(m, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(-1.2, 1.4, 0.05), new Vector3d(0.3, 0.5, 0.25)) }.Generate().MakeDMesh());
            if (crossed)
                MeshEditor.Append(m, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(-1.1, 2.6, 0.7), new Vector3d(1.3, 1.1, 1.3)) }.Generate().MakeDMesh());
            return m;
        }

        /// <summary> the same choice in every frame: the marked result, with its hollow and its mark </summary>
        [Fact]
        public void InEveryFrame_TheHollowIsNotFilled()
        {
            DMesh3 input = EightWithAHollow(true), first = null;
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepair r = Repair(Invariance.Transformed(input, sim), true);
                Assert.True(r.Apply(), sim.Name);
                Assert.False(r.ResolvedOpenInput, sim.Name);
                Assert.True(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.OuterSurface), sim.Name + " " + r.ResultLosses);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.InRange(Winding(back, InHollow), -0.01, 0.01);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        /// <summary>
        /// off means off in the repairs inside the repair too: the wall of a hollow space that is put back can be the whole file again, and its repair had the default. (A small box with a hollow
        /// in it crosses the end of the eight.)
        /// </summary>
        [Fact]
        public void Off_ReachesTheRepairOfAWall()
        {
            DMesh3 input = ClosedEight(1.5);
            var c = new Vector3d(1.5, 3, 0.05);
            MeshEditor.Append(input, new TrivialBox3Generator() { Box = new Box3d(c, 0.25 * Vector3d.One) }.Generate().MakeDMesh());
            DMesh3 hollow = new TrivialBox3Generator() { Box = new Box3d(c, 0.15 * Vector3d.One) }.Generate().MakeDMesh();
            hollow.ReverseOrientation();
            MeshEditor.Append(input, hollow);
            MeshRobustRepair off = Repair(input, false);
            Assert.True(off.Apply());
            Assert.True((off.ResultLosses & MeshRobustRepair.Losses.OuterSurface) != 0, off.ResultPath + " " + off.ResultLosses);
            Assert.InRange(Winding(off.Mesh, InSmall), -0.01, 0.01);
        }
    }
}
