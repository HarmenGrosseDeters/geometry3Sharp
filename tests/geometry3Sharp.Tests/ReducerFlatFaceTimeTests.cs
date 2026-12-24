using System;
using System.Threading;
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
        /// The box of issue 3738, turned: more than 20 s before. The reduction is cancelled once it has tested 10 million triangles of the input
        /// in its searches for the nearest one, a count of the work that does not depend on the machine (1.5 million
        /// with the flat regions, 490 million without)
        /// </summary>
        [Fact]
        public void BoxOfManyCells_ReducesWithFewDistanceTests()
        {
            DMesh3 m = Box(35);
            double eps = 0.001 * m.CachedBounds.DiagonalLength;
            var tree = new DMeshAABBTree3(new DMesh3(m), true);
            long tested = 0;
            var counted = new DMeshAABBTree3(new DMesh3(m), true) { TriangleFilterF = t => { Interlocked.Increment(ref tested); return true; } };
            var r = new Reducer(m) { MaxDeviation = eps, Progress = new ProgressCancel(() => Interlocked.Read(ref tested) > 10000000) };
            r.SetDeviationReference(counted);
            r.ReduceToTriangleCount(1470);
            Assert.True(tested > 0 && m.TriangleCount <= 1470, $"stopped at {m.TriangleCount} triangles after {tested} distance tests");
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
