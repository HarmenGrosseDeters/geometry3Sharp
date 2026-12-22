using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Modes = gs.SolidBooleanPipeline.InputRepairModes;

namespace geometry3Sharp.Tests
{
    // InputRepair (#3414): MeshAutoRepair can throw away most of a file with cracks and still give a closed mesh. The pipeline compares each copy with the input, tries wider welds and else refuses
    public class SolidBooleanPipelineAutoRepairLossTests
    {
        static DMesh3 Ball()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 10, EdgeVertices = 8, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        // every triangle with its own corners, each moved by up to size along every axis
        internal static DMesh3 Cracked(DMesh3 m, double size, int seed)
        {
            var r = new Random(seed);
            var c = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                var n = new int[3];
                for (int k = 0; k < 3; ++k)
                    n[k] = c.AppendVertex(m.GetVertex(v[k]) + 2 * size * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                c.AppendTriangle(n[0], n[1], n[2]);
            }
            return c;
        }

        static DMesh3 Far()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new Vector3d(100, 100, 100), new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        [Theory]
        [InlineData(1e-7, 20)]
        [InlineData(3e-7, 20)]
        [InlineData(1e-6, 19)]
        [InlineData(3e-6, 19)]
        [InlineData(1e-5, 0)]
        public void ABallWithCracks_IsRightOrRefused(double size, int leastRight)
        {
            DMesh3 ball = Ball();
            int right = 0;
            for (int seed = 0; seed < 20; ++seed) {
                var p = new SolidBooleanPipeline(Cracked(ball, size, seed), Far(), Ops.Union) { InputRepair = Modes.AutoRepair };
                if (!p.Compute()) {
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                    continue;
                }
                double volume = Invariance.Volume(p.Result) - 1;
                Assert.True(Math.Abs(volume - Invariance.Volume(ball)) < 1e-3 * volume, "seed " + seed + ": volume " + volume);
                if (size > 5e-7)       // (below, the first weld gives what it always gave)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                right++;
            }
            Assert.True(right >= leastRight, right + " of 20 right");
        }

        [Fact]
        public void ABallWithCracks_IsTheSameInEveryFrame_AndTwice()
        {
            DMesh3 file = Cracked(Ball(), 1e-6, 1), first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Invariance.Transformed(file, s), before = new DMesh3(a);
                var p = new SolidBooleanPipeline(a, Invariance.Transformed(Far(), s), Ops.Union) { InputRepair = Modes.AutoRepair };
                int triangles = 0;
                for (int run = 0; run < 2; ++run) {
                    Assert.True(p.Compute(), p.Error);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                    Assert.True(run == 0 || triangles == p.Result.TriangleCount);
                    triangles = p.Result.TriangleCount;
                }
                first = first ?? p.Result;
                Assert.Equal(first.TriangleCount, triangles);
                Assert.True(before.IsSameMesh(a, true));
            }
        }

        // cracks wider than every weld: no copy is the solid. AutoRepair says why, AutoRepairThenRobust goes on
        [Fact]
        public void WhereEveryCopyLostTheSolid_ItIsRefusedWithTheReason()
        {
            bool said = false;
            for (int seed = 0; seed < 20 && !said; ++seed) {
                DMesh3 file = Cracked(Ball(), 6e-5, seed);
                var p = new SolidBooleanPipeline(file, Far(), Ops.Union) { InputRepair = Modes.AutoRepair };
                Assert.False(p.Compute());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                Assert.Empty(p.Report.RepairedInputs);
                said = p.Error.Contains("another solid than the input");
                if (said) {
                    p.InputRepair = Modes.AutoRepairThenRobust;
                    Assert.True(p.Compute(), p.Error);
                    Assert.Equal("MeshRobustRepair", p.Report.RepairedInputs.Single().Method);
                    Assert.True(Math.Abs(Invariance.Volume(p.Result) - 1 - Invariance.Volume(Ball())) < 0.01 * Invariance.Volume(Ball()));
                }
            }
            Assert.True(said);
        }

        // what the check says: a part that is gone, one that was added, one that ran the other way in the file, and nothing where the file is not clear
        [Fact]
        public void TheCheck_CountsWhatIsClearlyWrong()
        {
            DMesh3 two = Ball(), inside = Ball(), far = Far();
            MeshEditor.Append(two, far);
            Func<DMesh3, DMesh3, SolidBooleanPipeline.ResultCheck> run = (file, copy) => SolidBooleanPipeline.ResultCheck.Run(new List<DMesh3> { file }, Ops.Union, copy, 0.01, default);
            Assert.False(run(two, two).ClearlyExceeds(0.01));
            Assert.Equal(0, run(two, two).ClearWrong);
            SolidBooleanPipeline.ResultCheck gone = run(two, far), added = run(far, two);
            Assert.True(gone.ClearlyExceeds(0.01) && added.ClearlyExceeds(0.01));
            Assert.Equal(0, gone.ClearInsideOut);
            Assert.Equal(1, gone.LostParts);
            inside.ReverseOrientation();
            MeshEditor.Append(inside, far);
            SolidBooleanPipeline.ResultCheck turned = run(inside, far);
            Assert.True(turned.ClearlyExceeds(0.01));
            Assert.Equal(turned.ClearWrong, turned.ClearInsideOut);
            // half a ball without its lid, closed by one that bulges: a guess, but not clearly wrong
            DMesh3 cup = Ball();
            foreach (int t in cup.TriangleIndices().Where(t => cup.GetTriCentroid(t).z > 0).ToArray())
                cup.RemoveTriangle(t);
            DMesh3 lid = Ball();
            foreach (int v in lid.VertexIndices()) {
                Vector3d x = lid.GetVertex(v);
                lid.SetVertex(v, new Vector3d(x.x, x.y, x.z > 0 ? 0.2 * x.z : x.z));
            }
            SolidBooleanPipeline.ResultCheck closed = run(new DMesh3(cup, true), lid);
            Assert.True(closed.Exceeds(0.01));
            Assert.False(closed.ClearlyExceeds(0.01));
        }

        // the wall of a hollow space is known by its triangles, which a wider weld moves farther
        [Fact]
        public void AHollowBallWithCracks_StaysHollow()
        {
            DMesh3 hollow = Ball(), wall = Ball();
            MeshTransforms.Scale(wall, 0.5);
            wall.ReverseOrientation();
            MeshEditor.Append(hollow, wall);
            double volume = Invariance.Volume(hollow);
            int right = 0;
            foreach (double size in new[] { 1e-7, 1e-6, 3e-6, 1e-5, 2e-5, 3e-5 })
                for (int seed = 0; seed < 4; ++seed) {
                    var p = new SolidBooleanPipeline(Cracked(hollow, size, seed), Far(), Ops.Union) { InputRepair = Modes.AutoRepair };
                    if (!p.Compute())
                        continue;
                    Assert.True(Math.Abs(Invariance.Volume(p.Result) - 1 - volume) < 1e-3 * volume, "cracks " + size + ", seed " + seed + ": volume " + Invariance.Volume(p.Result));
                    right++;
                }
            Assert.True(right >= 12, right + " of 24 right");
        }
    }
}
