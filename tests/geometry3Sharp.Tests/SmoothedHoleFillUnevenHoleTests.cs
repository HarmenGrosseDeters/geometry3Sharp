using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2749, without the members that the change adds: this test also compiles against the library before it, and fails there (SmoothedHoleFillFlatTriangleTests has the details)
    public class SmoothedHoleFillUnevenHoleTests
    {
        // the order of the Reducer before #4644: on flat faces the collapses pile up on few vertices, which leaves the uneven triangles these cases were found with
        sealed class PilingReducer : Reducer
        {
            public PilingReducer(DMesh3 m) : base(m) { }
            internal override float queue_priority(int eid, double err) => priority(err);
        }

        // a box that is reduced or split at random, with a hole of 20 triangles: larger flat triangles in the input than PunchedBox has
        internal static DMesh3 UnevenBox(int seed, out EdgeLoop loop)
        {
            var q = new Random(seed);
            double sx = Math.Pow(10, q.NextDouble() * 2 - 1), sy = Math.Pow(10, q.NextDouble() * 2 - 1);
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(sx, sy, 0.4)), EdgeVertices = 3 + q.Next(8) }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            if (seed % 3 == 1) new PilingReducer(m).ReduceToTriangleCount(Math.Max(30, m.TriangleCount / (2 + q.Next(6))));
            if (seed % 3 == 2) {
                List<int> edges = m.EdgeIndices().ToList();
                for (int i = 0, n = edges.Count / 2; i < n; ++i) {
                    int e = edges[q.Next(edges.Count)];
                    if (m.IsEdge(e)) m.SplitEdge(e, out _, 0.1 + 0.8 * q.NextDouble());
                }
            }
            Assert.True(m.IsClosed());
            int[] all = m.TriangleIndices().ToArray();
            var hole = new List<int> { all[q.Next(all.Length)] };
            for (int i = 0; i < hole.Count && hole.Count < 20; ++i)
                foreach (int nb in m.TriTrianglesItr(hole[i])) if (hole.Count < 20 && !hole.Contains(nb)) hole.Add(nb);
            foreach (int t in hole) m.RemoveTriangle(t, true, false);
            loop = new MeshBoundaryLoops(m).Loops.Single();
            return m;
        }

        [Theory]
        [InlineData(2600)] [InlineData(3460)] [InlineData(3499)] [InlineData(4132)]
        public void ConstrainedFill_LeavesACleanMesh(int seed)
        {
            DMesh3 m = UnevenBox(seed, out EdgeLoop loop);
            double mean = loop.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            Assert.True(new SmoothedHoleFill(m, loop) { TargetEdgeLength = mean, ConstrainToHoleInterior = true }.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }
    }
}
