using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // A tube of long thin triangles turned against the axes, beside a second part (#2230): the pairs of its triangles must come from boxes
    // in a frame along the tube. Beside a sphere of more triangles the tube's triangles are the outliers of the partition; beside a box the
    // box's faces were taken for the frame's third axis. Either way the join asked nearly every pair.
    public class SelfIntersectionTurnedTubeTests
    {
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void TurnedTubeBesideASecondPart_FewBoxPairs_SamePairs(bool sphere)
        {
            DMesh3 mesh = TubeBeside(sphere);

            ExactMeshAlignedBoxes.DisableOnThisThread = true;
            List<Index2i> expected;
            long plainWork;
            try {
                expected = MeshRepairMetrics.SelfIntersectionPairs(mesh);
                plainWork = MeshRepairMetrics.LastJoinWork;
            } finally {
                ExactMeshAlignedBoxes.DisableOnThisThread = false;
            }
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(mesh);
            long work = MeshRepairMetrics.LastJoinWork;

            Assert.NotEmpty(expected);      // (the triangle through the wall)
            Assert.Equal(expected, pairs);
            Assert.True(work < 20L * mesh.TriangleCount, $"box pairs: {work} (without the frame {plainWork})");
            Assert.True(plainWork > 10 * work, $"the case is not slow without the frame: {plainWork}");

            // the rounding repair asks the same join (#4018)
            try {
                MeshRepairMetrics.LastJoinWork = -1;
                var rounding = new MeshRoundingRepair(new DMesh3(mesh)) { MaxPasses = 0, RemoveTinyComponents = false };
                rounding.Apply();
                Assert.Equal(expected.Count, rounding.InitialIntersections);
                Assert.InRange(MeshRepairMetrics.LastJoinWork, 1, 20L * mesh.TriangleCount);
            } finally {
                MeshRepairMetrics.LastJoinWork = 0;
            }
        }

        // The tube's triangles are the outliers here and stored after the other part, so their place in the list of outliers is not their index; a long
        // triangle crosses walls of the tube, so pairs of two outliers meet. fan: a vertex with many triangles, so the join with hubs runs
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TurnedTubeStoredLast_CrossedByALongTriangle_SamePairs(bool fan)
        {
            const int Sides = 1000;
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 16 }.Generate().MakeDMesh();
            MeshTransforms.Translate(mesh, new Vector3d(40, 0, 0));
            if (fan) {
                int tip = mesh.AppendVertex(new Vector3d(50, 0, 0.5)), last = mesh.AppendVertex(new Vector3d(51, 0, 0));
                for (int i = 1; i <= 80; ++i) {
                    int next = mesh.AppendVertex(new Vector3d(50 + Math.Cos(i * 0.07), Math.Sin(i * 0.07), 0));
                    mesh.AppendTriangle(tip, last, next);
                    last = next;
                }
            }
            int first = mesh.MaxTriangleID;
            Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(1, 1, 0.3).Normalized, 37);
            var ring = new int[2, Sides];
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < Sides; ++i)
                    ring[k, i] = mesh.AppendVertex(turn * new Vector3d(Math.Cos(2 * Math.PI * i / Sides), Math.Sin(2 * Math.PI * i / Sides), 20 * k));
            for (int i = 0; i < Sides; ++i) {
                int j = (i + 1) % Sides;
                mesh.AppendTriangle(ring[0, i], ring[0, j], ring[1, j]);
                mesh.AppendTriangle(ring[0, i], ring[1, j], ring[1, i]);
            }
            mesh.AppendTriangle(mesh.AppendVertex(turn * new Vector3d(0.8, 0, 1)), mesh.AppendVertex(turn * new Vector3d(1.2, 0.05, 19)), mesh.AppendVertex(turn * new Vector3d(0.8, 0.01, 1)));

            ExactMeshAlignedBoxes.DisableOnThisThread = true;
            List<Index2i> expected;
            try { expected = MeshRepairMetrics.SelfIntersectionPairs(mesh); }
            finally { ExactMeshAlignedBoxes.DisableOnThisThread = false; }
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(mesh);
            long work = MeshRepairMetrics.LastJoinWork;

            Assert.True(expected.Count >= 2 && expected.TrueForAll(p => p.a >= first), $"{expected.Count} pairs");
            Assert.Equal(expected, pairs);
            Assert.True(work < 20L * mesh.TriangleCount, $"box pairs: {work}");
        }

        static DMesh3 TubeBeside(bool sphere)
        {
            const int Sides = 1000;
            var mesh = new DMesh3();
            var ring = new int[2, Sides];
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < Sides; ++i) {
                    double a = 2 * Math.PI * i / Sides;
                    ring[k, i] = mesh.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 20 * k));
                }
            for (int i = 0; i < Sides; ++i) {
                int j = (i + 1) % Sides;
                mesh.AppendTriangle(ring[0, i], ring[0, j], ring[1, j]);
                mesh.AppendTriangle(ring[0, i], ring[1, j], ring[1, i]);
            }
            int p = mesh.AppendVertex(new Vector3d(0.5, 0, 10)), q = mesh.AppendVertex(new Vector3d(1.5, 0, 10)), r = mesh.AppendVertex(new Vector3d(1.5, 0.1, 10.2));
            mesh.AppendTriangle(p, q, r);
            MeshTransforms.Rotate(mesh, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 1, 0.3).Normalized, 37));

            DMesh3 second = sphere
                ? new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 16 }.Generate().MakeDMesh()
                : new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            MeshTransforms.Translate(second, new Vector3d(40, 0, 0));
            MeshEditor.Append(mesh, second);
            return mesh;
        }
    }
}
