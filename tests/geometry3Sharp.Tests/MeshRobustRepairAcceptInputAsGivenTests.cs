using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2429: MeshRobustRepair.AcceptInputAsGiven: a result that differs from the welded, re-oriented reading of the input is accepted if it
    /// agrees with the input as given, unless it lacks a part that is inside out there
    /// </summary>
    public class MeshRobustRepairAcceptInputAsGivenTests
    {
        static DMesh3 Box(double cx, double halfExtent)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(cx, 0, 0), new Vector3d(halfExtent, halfExtent, halfExtent)) }.Generate().MakeDMesh();
        }

        static DMesh3 Without(DMesh3 m, params int[] triangles)
        {
            var r = new DMesh3(m);
            foreach (int t in triangles)
                r.RemoveTriangle(t);
            return new DMesh3(r, true);
        }

        static void AppendLoose(DMesh3 to, DMesh3 from, int t)
        {
            Index3i tri = from.GetTriangle(t);
            to.AppendTriangle(to.AppendVertex(from.GetVertex(tri.a)), to.AppendVertex(from.GetVertex(tri.b)), to.AppendVertex(from.GetVertex(tri.c)));
        }

        // a box of volume 8 without two of its triangles, and with two others modelled twice: the reading of the input drops the copies, which moves
        // the surface of its winding number solid at the holes (IoU with the box at most 0.982 in every frame, as given at least 0.994)
        static DMesh3 OpenBoxWithDoubledTriangles()
        {
            DMesh3 box = Box(0, 1);
            DMesh3 m = Without(box, 0, 11);
            AppendLoose(m, box, 9);
            AppendLoose(m, box, 10);
            return m;
        }

        // a closed soup box and, touching it, an inside-out box without two triangles, both of volume 1
        static DMesh3 BoxBesideAnInsideOutOpenBox()
        {
            DMesh3 open = Box(1, 0.5);
            open.ReverseOrientation();
            DMesh3 m = Without(open, 1, 4);
            DMesh3 closed = Box(0, 0.5);
            foreach (int t in closed.TriangleIndices())
                AppendLoose(m, closed, t);
            return m;
        }

        // the given volume, clean and closed
        static void AssertSolid(MeshRobustRepair r, double volume)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.Equal(volume, Invariance.Volume(r.Mesh), 9);
        }

        [Fact]
        public void AResultThatAgreesOnlyWithTheInputAsGiven_IsAccepted()
        {
            DMesh3 input = OpenBoxWithDoubledTriangles();
            var on = new MeshRobustRepair(new DMesh3(input));
            Assert.True(on.AcceptInputAsGiven);
            Assert.False(on.RawInputReference);
            Assert.True(on.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, on.ResultPath);
            Assert.Equal("", on.FallbackReason);
            AssertSolid(on, 8);
            Assert.InRange(on.RepairVolumeIoU, 0.99, 1);
            // both references were asked: the reading (two triangles less) refused, the input as given accepted
            Assert.Equal(2, on.VolumeCheckStats.Count);
            Assert.Equal(input.TriangleCount, on.VolumeReferenceTriangles);

            // off, only the reading counts: the exact box is refused, the solidified one is too small
            var off = new MeshRobustRepair(new DMesh3(input)) { AcceptInputAsGiven = false };
            Assert.True(off.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
            Assert.Equal("volume differs from the input", off.FallbackReason);
            Assert.InRange(Invariance.Volume(off.Mesh), 7, 7.97);
        }

        [Fact]
        public void EveryFrame_TheSamePathAndSolid_Pow2ScalesBitForBit()
        {
            DMesh3 input = OpenBoxWithDoubledTriangles();
            DMesh3 first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim));
                Assert.True(r.Apply(), sim.Name);
                Assert.True(r.ResultPath == MeshRobustRepair.ResultPaths.Repair, sim.Name + ": " + r.ResultPath);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.Equal(8, Invariance.Volume(back), 5);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        [Fact]
        public void AResultThatLacksAnInsideOutOpenPart_IsRefusedAsBefore()
        {
            // as given, the inside-out box has no solid, so the closed box alone (the exact result) agrees with the input as given; the reading has both.
            DMesh3 input = BoxBesideAnInsideOutOpenBox();
            foreach (double scale in new[] { 1.0, 1024.0, System.Math.Pow(2, 350) }) {
                DMesh3 m = new DMesh3(input);
                MeshTransforms.Scale(m, scale);
                var on = new MeshRobustRepair(new DMesh3(m)) { SolidifyResolution = 64 };
                var off = new MeshRobustRepair(new DMesh3(m)) { SolidifyResolution = 64, AcceptInputAsGiven = false };
                Assert.True(on.Apply());
                Assert.True(off.Apply());
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, on.ResultPath);
                Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
                MeshTransforms.Scale(on.Mesh, 1 / scale);
                Assert.True(Invariance.Volume(on.Mesh) > 1.7, "both boxes: " + Invariance.Volume(on.Mesh));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            }
        }

        [Fact]
        public void InsideOutParts_ACavityOrAKeptPartIsNotALoss()
        {
            DMesh3 closed = Box(0, 0.5), open = Without(Box(1, 0.5), 1, 4);
            DMesh3 insideOut = new DMesh3(open);
            insideOut.ReverseOrientation();
            DMesh3 given = new DMesh3(closed), reading = new DMesh3(closed);
            MeshEditor.Append(given, insideOut);
            MeshEditor.Append(reading, open);
            DMesh3 both = new DMesh3(closed);
            MeshEditor.Append(both, Box(1, 0.5));
            // (also where the volumes of the parts overflow or underflow)
            foreach (double scale in new[] { 1, System.Math.Pow(2, 600), System.Math.Pow(2, -600) }) {
                MeshRepairMetrics.SolidReference Solid(DMesh3 mesh)
                {
                    var scaled = new DMesh3(mesh);
                    MeshTransforms.Scale(scaled, scale);
                    return MeshRepairMetrics.SolidReference.Unoriented(scaled);
                }
                bool Loses(DMesh3 readingMesh, DMesh3 result) => MeshRepairMetrics.LosesInsideOutParts(Solid(readingMesh), Solid(given), Solid(result), 0.01);
                Assert.True(Loses(reading, closed), "the part is lost");
                Assert.False(Loses(reading, both), "the part is kept");
                Assert.False(Loses(closed, closed), "the reading has no solid there, eg a cavity");
            }
        }

        [Fact]
        public void AResultThatDiffersFromBothReadings_IsStillRefused()
        {
            DMesh3 input = OpenBoxWithDoubledTriangles();
            // (a box that is too small, and one that is too large)
            foreach (double halfExtent in new[] { 0.8, 1.2 }) {
                var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => Box(0, halfExtent), SolidifyResolution = 64 };
                Assert.True(r.Apply());
                Assert.Equal("volume differs from the input", r.FallbackReason);
                Assert.NotEqual(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            }
        }

        [Fact]
        public void AResultThatPassesTheReading_IsNotComparedWithTheInputAsGiven()
        {
            // two overlapping boxes as a soup, one of its triangles twice: accepted by the reading, so one check and the same result with the option off
            DMesh3 input = new DMesh3();
            foreach (DMesh3 b in new[] { Box(0, 1), Box(0.7, 0.8) })
                foreach (int t in b.TriangleIndices())
                    AppendLoose(input, b, t);
            AppendLoose(input, Box(0, 1), 3);
            var on = new MeshRobustRepair(new DMesh3(input));
            var off = new MeshRobustRepair(new DMesh3(input)) { AcceptInputAsGiven = false };
            Assert.True(on.Apply());
            Assert.True(off.Apply());
            Assert.Equal(off.VolumeCheckStats.Count, on.VolumeCheckStats.Count);
            Assert.Equal(off.RepairVolumeIoU, on.RepairVolumeIoU);
            Assert.Equal(off.ResultPath, on.ResultPath);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
        }

        [Fact]
        public void WithoutAWeldedCopy_TheSameReferenceIsNotAskedTwice()
        {
            DMesh3 input = Box(0, 1);
            var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = (m) => Box(0, 0.5), PassThroughCleanParts = false };
            Assert.True(r.Apply());
            Assert.Equal("volume differs from the input", r.FallbackReason);
            Assert.Equal(r.VolumeChecksRun, r.VolumeCheckStats.Count);
        }

        [Fact]
        public void ReuseOfTheInstance_EqualsAFreshInstance()
        {
            DMesh3 a = OpenBoxWithDoubledTriangles(), b = BoxBesideAnInsideOutOpenBox();
            foreach (var pair in new[] { new[] { a, b }, new[] { b, a }, new[] { a, a } }) {
                var reused = new MeshRobustRepair(new DMesh3(pair[0]));
                Assert.True(reused.Apply());
                reused.Mesh = new DMesh3(pair[1]);
                Assert.True(reused.Apply());
                var fresh = new MeshRobustRepair(new DMesh3(pair[1]));
                Assert.True(fresh.Apply());
                Assert.Equal(fresh.ResultPath, reused.ResultPath);
                Assert.Equal(fresh.RepairVolumeIoU, reused.RepairVolumeIoU);
                Assert.Equal("", Invariance.Difference(fresh.Mesh, reused.Mesh));
            }
        }
    }
}
