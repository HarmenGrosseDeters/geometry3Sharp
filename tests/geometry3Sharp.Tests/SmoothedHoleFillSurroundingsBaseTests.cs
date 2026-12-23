using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #2749: the default SmoothedHoleFill leaves the surface around the hole alone (only members of the library before the change) </summary>
    public class SmoothedHoleFillSurroundingsBaseTests
    {
        // a box of 11 x 11 x 11 quads with a hole beside its corner: the ring around the hole holds the corner and three edges
        internal static DMesh3 BoxHoleNextToACorner(out EdgeLoop loop)
        {
            var g = new GridBox3Generator { EdgeVertices = 12, Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            foreach (int t in m.TriangleIndices().ToList()) if (m.GetTriCentroid(t).Distance(new Vector3d(1, 0.5, 0.5)) < 0.4) m.RemoveTriangle(t, true, false);
            loop = new MeshBoundaryLoops(m).Loops.Single();
            return m;
        }

        internal static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        /// <summary> every triangle and vertex of before is there, with its id, corners and position bit for bit </summary>
        internal static void KeepsAll(DMesh3 before, DMesh3 m)
        {
            foreach (int t in before.TriangleIndices()) Assert.True(m.IsTriangle(t) && m.GetTriangle(t) == before.GetTriangle(t), "triangle " + t);
            foreach (int v in before.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
        }

        [Fact]
        public void ACornerNextToTheHole_IsNotCutOff()
        {
            DMesh3 m = BoxHoleNextToACorner(out EdgeLoop loop);
            var before = new DMesh3(m);
            Assert.True(new SmoothedHoleFill(m, loop) { TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(loop) }.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            KeepsAll(before, m);
            Assert.InRange(Volume(m), 8 - 0.01, 8 + 0.01);      // (the hole is in a flat side)
        }

        // boxes with uneven triangles and a hole across edges and corners
        [Fact]
        public void TheSurfaceAroundTheHole_IsTheInput()
        {
            int filled = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 m; EdgeLoop loop;
                try { m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out loop); } catch (Exception) { continue; }     // (the removed triangles left no single hole)
                if (m.TriangleCount < 28) continue;     // (the hole is most of the box: SmoothedHoleFillKeepSurroundingsTests)
                var before = new DMesh3(m);
                Assert.True(new SmoothedHoleFill(m, loop) { TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(loop) }.Apply());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                KeepsAll(before, m);
                ++filled;
            }
            Assert.True(filled >= 30, "filled " + filled);
        }
    }
}
