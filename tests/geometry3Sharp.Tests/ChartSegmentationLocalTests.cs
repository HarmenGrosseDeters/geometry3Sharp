using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // from 50,000 triangles and 16 charts on, a new chart regrows only the charts around the one it splits (#3452)
    public class ChartSegmentationLocalTests
    {
        const int MaxCharts = 90;
        const double Angle = 20;

        // a bumpy sphere of 50,700 triangles
        static DMesh3 Bumpy(Similarity s)
        {
            var gen = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 66 };
            var mesh = new DMesh3(gen.Generate().MakeDMesh(), true);
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v).Normalized;
                double r = 1 + 0.15 * PortableMath.Sin(9 * p.x) * PortableMath.Sin(7 * p.y) * PortableMath.Sin(8 * p.z);
                mesh.SetVertex(v, s.Apply(r * p));
            }
            return mesh;
        }

        static int Run(DMesh3 mesh, int maxCharts, out int[] labels, out double maxAngle)
        {
            return MeshChartSegmentation.Segment(mesh, mesh.TriangleIndices().ToArray(), Angle, maxCharts, 0.1, 4, 1,
                out labels, out maxAngle);
        }

        [Fact]
        public void LargeMesh_ChartsAreConnected_AndCoverIt()
        {
            DMesh3 mesh = Bumpy(Similarity.Identity);
            Assert.True(mesh.TriangleCount >= MeshChartSegmentation.LocalFrom);
            int n = Run(mesh, MaxCharts, out int[] labels, out double maxAngle);
            // far past the chart count at which only the neighbourhood is regrown
            Assert.InRange(n, 3 * MeshChartSegmentation.LocalCharts, MaxCharts);
            Assert.True(maxAngle <= Angle || n == MaxCharts, maxAngle + " with " + n);
            Assert.All(labels, k => Assert.InRange(k, 0, n - 1));
            var seen = new bool[labels.Length];
            var found = new HashSet<int>();
            for (int s = 0; s < labels.Length; ++s) {
                if (seen[s]) continue;
                // one walk per chart: a second start for the same chart means it is in pieces
                Assert.True(found.Add(labels[s]), "chart " + labels[s] + " is not connected");
                var stack = new Stack<int>();
                stack.Push(s); seen[s] = true;
                while (stack.Count > 0) {
                    foreach (int m in mesh.GetTriNeighbourTris(stack.Pop()).array)
                        if (m >= 0 && !seen[m] && labels[m] == labels[s]) { seen[m] = true; stack.Push(m); }
                }
            }
            Assert.Equal(n, found.Count);
        }

        [Fact]
        public void LargeMesh_PowerOfTwoScale_GivesTheSameCharts()
        {
            Run(Bumpy(Similarity.Identity), MaxCharts, out int[] labels, out double angle);
            foreach (Similarity s in new[] { Similarity.Pow2Large }) {
                Run(Bumpy(s), MaxCharts, out int[] scaled, out double scaledAngle);
                Assert.Equal(labels, scaled);
                Assert.Equal(angle, scaledAngle);
            }
        }

        // the state saved on the way is that of a segmentation with that limit, also between local passes
        [Fact]
        public void LargeMesh_ResumedFromHalf_IsTheSegmentationWithThatLimit()
        {
            DMesh3 mesh = Bumpy(Similarity.Identity);
            int[] tris = mesh.TriangleIndices().ToArray();
            const int half = 37;
            MeshChartSegmentation.Segment(mesh, tris, Angle, MaxCharts, 0.1, 4, 1, out _, out _, null, half,
                out MeshChartSegmentation.State saved);
            Assert.NotNull(saved);
            int n = Run(mesh, half, out int[] fresh, out double freshAngle);
            int m = MeshChartSegmentation.Segment(mesh, tris, Angle, half, 0.1, 4, 1, out int[] resumed, out double resumedAngle,
                saved, 0, out _);
            Assert.Equal(n, m);
            Assert.Equal(fresh, resumed);
            Assert.Equal(freshAngle, resumedAngle);
        }
    }
}
