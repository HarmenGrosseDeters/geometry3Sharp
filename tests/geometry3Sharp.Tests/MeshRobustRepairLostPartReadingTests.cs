using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The final lost-part check of MeshRobustRepair on an input whose triangles disagree in orientation (Thingi10K 901213): its winding number cancels inside the
    /// solid, so a cavity read as a solid part that the exact result had lost
    /// </summary>
    public class MeshRobustRepairLostPartReadingTests
    {
        static DMesh3 Box(double cx, double cz, double half, bool outward)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(cx, 0, cz), new Vector3d(half, half, half)) }.Generate().MakeDMesh();
            if (outward == false) m.ReverseOrientation();
            return m;
        }

        // a box of edge 10 whose sides with a normal along z point inwards, with a triangle far below the degenerate area of the whole (what makes Apply() run the
        // check), a cavity of edge 2 and a box of edge 2 across a side
        static DMesh3 Hollow(double cavityZ, bool reversed)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 5, 5)), EdgeVertices = 6, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            if (reversed)
                foreach (int t in m.TriangleIndices().ToArray())
                    if (Math.Abs(m.GetTriNormal(t).z) > 0.5) m.ReverseTriOrientation(t);
            Index3i tri = m.GetTriangle(0);
            Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), c = m.GetVertex(tri.c);
            int v = m.AppendVertex(0.5 * (a + b) + 1e-13 * (c - a));
            m.RemoveTriangle(0, false, false);
            m.AppendTriangle(tri.a, tri.b, v);
            m.AppendTriangle(tri.b, tri.c, v);
            m.AppendTriangle(tri.c, tri.a, v);
            MeshEditor.Append(m, Box(0, cavityZ, 1, false));
            MeshEditor.Append(m, Box(5, 0, 1, true));
            return m;
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(2.5)]
        public void ACavityOfABodyWithMixedOrientation_IsNoLostPart(double cavityZ)
        {
            Assert.True(MeshRepairMetrics.InconsistentlyOrientedEdges(Hollow(cavityZ, true)) > 0);
            var r = new MeshRobustRepair(Hollow(cavityZ, true));
            for (int run = 0; run < 2; ++run) {
                r.Mesh = Hollow(cavityZ, true);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.Equal(1000 + 4 - 8, Invariance.Volume(r.Mesh), 6);
            }
        }

        // every part is there, but the result has not the volume of the input (3 of the 9 such refusals of Thingi10K, a coarse fallback): refused as before
        [Fact]
        public void AResultWithAnotherVolume_StaysRefused()
        {
            // cells of a tenth of the body: every part is there, 990 of 996 of the volume
            var r = new MeshRobustRepair(Hollow(2.5, true)) { ExactResolve = false, NoClusterRepair = true, AlphaWrapFallback = false, SolidifyResolution = 10, MinVolumeIoU = 0.999 };
            Assert.False(r.Apply(), "V " + Invariance.Volume(r.Mesh));
            Assert.Contains("is lost", r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.InRange(Invariance.Volume(r.Mesh), 980, 992);
        }

        // a hollow whose wall has both orientations: the sides along z turned
        static DMesh3 Mixed(double cx, double cz, double half)
        {
            DMesh3 m = Box(cx, cz, half, false);
            foreach (int t in m.TriangleIndices().ToArray())
                if (Math.Abs(m.GetTriNormal(t).z) > 0.5) m.ReverseTriOrientation(t);
            return m;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AHollowThatFacesOutwardIsFilled_StaysRefusedWithoutTheShell(bool mixed)
        {
            // the nonzero rule fills a hollow whose wall faces outward (#2609): the reading that says no part is lost has turned that wall by the nesting alone
            DMesh3 input = Hollow(2.5, true);
            MeshEditor.Append(input, Box(0, -2.5, 1, true));
            if (mixed)
                MeshEditor.Append(input, Mixed(-2.5, 0, 0.8));
            DMesh3 file = new DMesh3(input);
            var r = new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None, NoClusterRepair = true };
            Assert.False(r.Apply());
            Assert.Contains("is lost", r.ResultReason);
            // (by default the rough shell takes the place of the refusal, and says that hollow space may be filled)
            var shell = new MeshRobustRepair(file) { NoClusterRepair = true, SurfaceWrapAlpha = 0.02, SurfaceWrapOffset = 0.006 };
            Assert.True(shell.Apply(), shell.ResultReason);
            Assert.True((shell.ResultLosses & MeshRobustRepair.Losses.HollowSpaceFilled) != 0, shell.InputWrapWarning);
        }

        [Fact]
        public void AFlatDoubleSheetAcrossTheSide_IsNoLostPart()
        {
            // a sheet without thickness across a side: no reading of the input has it as a solid
            DMesh3 input = Hollow(2.5, true);
            foreach (bool turned in new[] { false, true }) {
                int a = input.AppendVertex(new Vector3d(-6, -1, -1)), b = input.AppendVertex(new Vector3d(-3, -1, -1)), c = input.AppendVertex(new Vector3d(-6, 1.5, 1));
                input.AppendTriangle(a, turned ? c : b, turned ? b : c);
            }
            var r = new MeshRobustRepair(input);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(1000 + 4 - 8, Invariance.Volume(r.Mesh), 6);
        }

        [Fact]
        public void InEveryFrame_TheSameResult()
        {
            DMesh3 first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(Hollow(2.5, true), sim));
                Assert.True(r.Apply(), sim.Name + ": " + r.ResultReason);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.InRange(Invariance.Volume(back), 995.9, 996.1);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void APartThatIsReallyLost_IsStillRefused(bool reversed)
        {
            // the result without the part across the side
            DMesh3 input = Hollow(2.5, reversed);
            MeshEditor.Append(input, Box(20, 0, 1, true));
            var r = new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None,
                NoLostPartCheck = true, NoClusterRepair = true,
                AfterApplyCoreTestHook = (m) => {
                    double x = 0.7 * m.GetBounds().Max.x;       // (the working frame is scaled)
                    foreach (int t in m.TriangleIndices().ToArray())
                        if (m.GetTriCentroid(t).x > x) m.RemoveTriangle(t);
                }
            };
            Assert.False(r.Apply());
            Assert.Contains("is lost", r.ResultReason);
        }

        // a box in the cavity, below MinVolumeIoU of the whole: the volume does not show that it is gone
        [Fact]
        public void ASmallPartThatIsReallyLost_IsStillRefused()
        {
            DMesh3 input = Hollow(2.5, true);
            MeshEditor.Append(input, Box(0, 2.5, 0.5, true));
            var r = new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None,
                NoLostPartCheck = true, NoClusterRepair = true,
                AfterApplyCoreTestHook = (m) => {
                    var parts = new MeshConnectedComponents(m);
                    parts.FindConnectedT();
                    Assert.Equal(3, parts.Count);      // the body, its cavity and the box in the cavity
                    int[] last = parts.Components.OrderBy(c => c.Indices.Sum(t => m.GetTriArea(t))).First().Indices;
                    foreach (int t in last) m.RemoveTriangle(t);
                }
            };
            Assert.False(r.Apply());
            Assert.Contains("is lost", r.ResultReason);
        }
    }
}
