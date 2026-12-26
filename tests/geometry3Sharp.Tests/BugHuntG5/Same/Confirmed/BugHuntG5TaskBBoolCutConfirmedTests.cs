using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Same
{
    public class BugHuntG5TaskBBoolCutConfirmedTests
    {
        [Fact]
        public void MeshLoopClosure_Close_WithoutTriangleGroups_CapAreaMatchesOpeningOutline()
        {
            var random = new Random(4);
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 8 };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            m.DiscardTriangleGroups();
            foreach (int tid in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(tid).z > 0.6)
                    m.RemoveTriangle(tid, true, false);
            m = new DMesh3(m, true);
            m.DiscardTriangleGroups();
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, m.GetVertex(vid) + 0.02 * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5));

            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.Single();
            double openingArea = Math.Abs(new Polygon2d(loop.Vertices.Select(v => m.GetVertex(v).xy)).SignedArea);

            var close = new MeshLoopClosure(m, loop)
            {
                FlatClosePlane = new Frame3f(new Vector3f(0, 0, 1.25f), Vector3f.AxisZ, 1),
                TargetEdgeLen = 0.15
            };
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            Assert.True(m.IsClosed());

            double capPlaneArea = 0;
            foreach (int tid in m.TriangleIndices())
            {
                Index3i tv = m.GetTriangle(tid);
                if (Math.Abs(m.GetVertex(tv.a).z - 1.25) < 1e-5
                    && Math.Abs(m.GetVertex(tv.b).z - 1.25) < 1e-5
                    && Math.Abs(m.GetVertex(tv.c).z - 1.25) < 1e-5)
                {
                    capPlaneArea += m.GetTriArea(tid);
                }
            }
            Assert.InRange(capPlaneArea / openingArea, 0.999, 1.001);
        }
    }
}
