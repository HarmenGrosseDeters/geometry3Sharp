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
    }
}
