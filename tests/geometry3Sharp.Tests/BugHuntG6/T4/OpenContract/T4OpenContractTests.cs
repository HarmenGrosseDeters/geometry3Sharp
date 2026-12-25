using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T4.OpenContract
{
    /// <summary>
    /// Open-contract red test for Bug Hunt Wave T4: genuinely harmful silent certification behavior where
    /// the public documentation is ambiguous about whether MeshOffset checks consistent edge orientation
    /// on single-component closed meshes.
    /// </summary>
    public class T4OpenContractTests
    {
        /// <summary>
        /// T4-OC01 (MeshOffset, found by reading):
        /// A single-component closed 2-manifold mesh with a reversed protruding plate violates the stated
        /// "consistently outward oriented" precondition yet bypasses NotClosed, InsideOut, and InvalidInput
        /// (since the #1832 check runs only for self-intersecting or multi-component meshes). Because
        /// CheckMissingSurface steps along raw triangle normals, the flipped plate blinds it: MeshOffset
        /// returns Status.Success + BandCertified = true + SurfaceComplete = true + MissingPoints = 0
        /// while dropping the entire 2.92-unit protruding plate (130x the promised MissingBound = 0.0225).
        /// </summary>
        [Fact]
        public void T4_OC01_MeshOffset_InconsistentlyOrientedClosedMesh_BlindsCheckMissingSurfaceAndCertifiesMissingPlate()
        {
            Vector2d[] poly = {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 1.905),
                new Vector2d(7, 1.905), new Vector2d(7, 2.095), new Vector2d(4, 2.095),
                new Vector2d(4, 4), new Vector2d(0, 4)
            };
            int[,] caps = {
                { 0, 1, 2 }, { 0, 2, 5 }, { 0, 5, 6 }, { 0, 6, 7 },
                { 2, 3, 4 }, { 2, 4, 5 }
            };
            var m = new DMesh3(false, false, false, false);
            int n = poly.Length;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, 0.0, poly[i].y));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, 3.0, poly[i].y));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], top[j], bot[j]);
                m.AppendTriangle(bot[i], top[i], top[j]);
            }
            for (int i = 0; i < caps.GetLength(0); ++i) {
                m.AppendTriangle(top[caps[i, 0]], top[caps[i, 2]], top[caps[i, 1]]);
                m.AppendTriangle(bot[caps[i, 0]], bot[caps[i, 1]], bot[caps[i, 2]]);
            }
            foreach (int tid in m.TriangleIndices()) {
                if (m.GetTriCentroid(tid).x > 4.01)
                    m.ReverseTriOrientation(tid);
            }

            var op = new MeshOffset(m, -0.09) { CellSize = 0.045 };
            bool ok = op.Compute();

            if (ok && op.ResultStatus == MeshOffset.Status.Success && op.SurfaceComplete && op.BandCertified) {
                double maxX = double.NegativeInfinity;
                foreach (int v in op.Result.VertexIndices()) maxX = Math.Max(maxX, op.Result.GetVertex(v).x);
                Assert.True(maxX > 6.5,
                    $"Certified SurfaceComplete=true (MissingBound={op.MissingBound:G5}, MissingPoints={op.MissingPoints}) " +
                    $"yet entire protruding plate (to x~6.91) vanished (result maxX={maxX:F4}).");
            }
        }
    }
}
