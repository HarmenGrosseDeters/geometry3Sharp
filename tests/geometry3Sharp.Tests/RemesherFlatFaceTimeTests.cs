using System;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.MaxDeviation on flat faces of many triangles takes no more than a few times the remeshing without it (#3755) </summary>
    public class RemesherFlatFaceTimeTests
    {
        /// <summary>
        /// A turned box of 14,700 triangles with edges 8 times as long: about 10 s before. The remeshing is cancelled once it has tested 2 million
        /// triangles of the input in its searches for the nearest one, a count of the work that does not depend on the machine
        /// (263,000 with the flat regions, 42 million without)
        /// </summary>
        [Fact]
        public void BoxOfManyCells_RemeshesWithFewDistanceTests()
        {
            var g = new GridBox3Generator() { EdgeVertices = 36 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
            m = new DMesh3(m, true);
            DMesh3 input = new DMesh3(m);
            double min, max, mean, eps = 0.001 * m.CachedBounds.DiagonalLength;
            MeshQueries.EdgeLengthStats(m, out min, out max, out mean);
            var r = new Remesher(m) { MaxDeviation = eps, PreventNormalFlips = true, SmoothSpeedT = 0.5 };
            r.SetTargetEdgeLength(8 * mean);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            var constraints = new MeshConstraints();
            foreach (int e in m.EdgeIndices()) {
                Index2i t = m.GetEdgeT(e);
                if (m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) < 0.5)
                    constraints.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip));
            }
            r.SetExternalConstraints(constraints);
            // count in the tree of the deviation reference (private: made here as the first pass makes it)
            r.SetDeviationReference(input);
            const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
            typeof(Remesher).GetMethod("ensure_deviation_reference", Private).Invoke(r, null);
            var counted = (DMeshAABBTree3)typeof(Remesher).GetField("deviationTree", Private).GetValue(r);
            long tested = 0;
            counted.TriangleFilterF = t => { Interlocked.Increment(ref tested); return true; };
            r.Progress = new ProgressCancel(() => Interlocked.Read(ref tested) > 2000000);
            for (int pass = 0; pass < 7; ++pass)
                r.BasicRemeshPass();
            Assert.True(tested > 0 && tested <= 2000000, $"{tested} distance tests");
            Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly) && m.TriangleCount < 1000, $"{m.TriangleCount}");
            var tree = new DMeshAABBTree3(input, true);
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                foreach (Vector3d p in new[] { a, (a + b) / 2, (b + c) / 2, (a + b + c) / 3 }) {
                    double d;
                    Assert.True(tree.FindNearestTriangle(p, out d) >= 0 && Math.Sqrt(d) <= eps);
                }
            }
        }
    }
}
