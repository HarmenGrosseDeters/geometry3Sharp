using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MaxDeviation on flat faces of many triangles takes no more than a few times the reduction without it (#3738) </summary>
    public class ReducerFlatFaceTimeTests
    {
        static DMesh3 Box(int cells)
        {
            var g = new GridBox3Generator() { EdgeVertices = cells + 1 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
            return new DMesh3(m, true);
        }

        /// <summary>
        /// The box of issue 3738, turned: more than 20 s before. The reduction is cancelled after 4 s and must have finished long before
        /// </summary>
        [Fact]
        public void BoxOfManyCells_ReducesInTime()
        {
            DMesh3 m = Box(35);
            double eps = 0.001 * m.CachedBounds.DiagonalLength;
            var tree = new DMeshAABBTree3(new DMesh3(m), true);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var r = new Reducer(m) { MaxDeviation = eps, Progress = new ProgressCancel(() => sw.Elapsed.TotalSeconds > 4) };
            r.ReduceToTriangleCount(1470);
            Assert.True(m.TriangleCount <= 1470, $"stopped at {m.TriangleCount} triangles");
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly) && m.IsClosed());
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                foreach (Vector3d p in new[] { a, (a + b) / 2, (a + b + c) / 3 }) {
                    double d;
                    Assert.True(tree.FindNearestTriangle(p, out d) >= 0 && Math.Sqrt(d) <= eps);
                }
            }
        }
    }
}
