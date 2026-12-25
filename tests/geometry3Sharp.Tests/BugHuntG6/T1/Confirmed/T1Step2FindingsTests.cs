using System;
using System.Collections.Generic;
using System.Globalization;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T1.Confirmed
{
    /// <summary>
    /// Confirmed red test for the NEW cause discovered by the Step 2 seeded random campaign
    /// (issue #3930 comment 8068949601) using the upgraded T1IndependentOracle, audited by a
    /// fresh adversarial doubter, and verified still red on current origin/master (36dedc1c8).
    /// (Two PlanarHoleFiller / MeshInsertUVPolyCurve anomalies hit on branch base a1d64f77 at
    /// seeds 5076 and 5089/5038 are already fixed on current origin/master and left out per rules;
    /// the uniformly-inverted 1-open+1-closed case at seeds 3053/3142 was dropped by the doubter
    /// as a duplicate of known C1.)
    /// </summary>
    public class T1Step2FindingsTests
    {
        static DMesh3 CopyNoNormals(DMesh3 src)
        {
            var m = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int v in src.VertexIndices())
                map[v] = m.AppendVertex(src.GetVertex(v));
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                m.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
            }
            return m;
        }

        /// <summary>
        /// F10 (random campaign seeds=3025, 3143):
        /// On a 0-hole closed unwelded triangle soup (standard STL soup: 3 vertices per triangle, exact
        /// shared corner coordinates, every geometric edge paired with its reverse) consisting of two
        /// disjoint closed boxes with one inverted, MeshWindingNumberSolidify.Compute() with all defaults
        /// returns true with ResultReason == "" while silently deleting 100% of the inverted closed box
        /// (volume 8.0 instead of 11.375, 1 component instead of 2, lostMax=2.5000 vs cell=0.0415).
        /// Distinct from C1: every DMesh3 connected component is a single flat triangle of capped volume 0,
        /// so turning DMesh3 open components individually does not flip a single triangle of the soup.
        /// </summary>
        [Fact]
        public void F10_Solidify_ClosedUnweldedSoup_TwoBoxesOneInverted_SilentlyDropsInvertedBox()
        {
            DMesh3 b1 = CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2));
            DMesh3 b2 = CopyNoNormals(T1TestGeometry.MakeGridBox(new Vector3d(3, 0, 0), new Vector3d(4.5, 1.5, 1.5), 2));
            DMesh3 clean = new DMesh3(b1);
            MeshEditor.Append(clean, b2);

            b2.ReverseOrientation();
            DMesh3 combined = new DMesh3(b1);
            MeshEditor.Append(combined, b2);

            // Convert to 0-hole unwelded triangle soup (exact corner coordinates, no shared vertex IDs)
            DMesh3 soup = new DMesh3(false, false, false, false);
            foreach (int t in combined.TriangleIndices()) {
                Index3i tv = combined.GetTriangle(t);
                int va = soup.AppendVertex(combined.GetVertex(tv.a));
                int vb = soup.AppendVertex(combined.GetVertex(tv.b));
                int vc = soup.AppendVertex(combined.GetVertex(tv.c));
                soup.AppendTriangle(va, vb, vc);
            }
            Assert.Equal(combined.TriangleCount, soup.TriangleCount);

            var solidify = new MeshWindingNumberSolidify(soup);
            bool ok = solidify.Compute();
            Assert.True(ok, $"Expected Compute() == true, reason='{solidify.ResultReason}'");
            Assert.NotNull(solidify.Result);

            double expectedVol = 8.0 + 3.375; // 11.375 exact
            double actualVol = T1IndependentOracle.SignedVolume(solidify.Result);
            var comps = T1IndependentOracle.Components(solidify.Result);
            var sd = T1IndependentOracle.SurfaceDistanceBothWays(clean, solidify.Result);

            Assert.True(comps.Count == 2 && sd.LostMax <= solidify.UsedCellSize && Math.Abs(actualVol - expectedVol) < 0.2,
                string.Format(CultureInfo.InvariantCulture,
                    "Seeds=3025/3143 (0-hole closed unwelded soup, 2 boxes, 1 inverted): Compute()=true, ResultReason='{0}', comps={1}/2, vol={2:F4}/{3:F4}, lostMax={4:F4} (cell={5:F4})",
                    solidify.ResultReason, comps.Count, actualVol, expectedVol, sd.LostMax, solidify.UsedCellSize));
        }
    }
}
