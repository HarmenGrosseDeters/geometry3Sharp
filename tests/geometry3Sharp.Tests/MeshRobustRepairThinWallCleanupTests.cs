using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the cleanup after the exact resolve of MeshRobustRepair: a triangle without area somewhere does not cost thin walls elsewhere </summary>
    public class MeshRobustRepairThinWallCleanupTests
    {
        static double Volume(DMesh3 m) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; }

        // a block with a thin flange, one body: the narrow side at the end of the flange is of needles. In the end of the block is a triangle almost without area
        static DMesh3 TinyTriangleAndAFlange()
        {
            var m = new DMesh3();
            Vector2d[] outline = { new Vector2d(0, 0), new Vector2d(0.3, 0), new Vector2d(0.78, 0), new Vector2d(0.8, 0), new Vector2d(0.8, Flange), new Vector2d(0.78, Flange), new Vector2d(0.3, Flange), new Vector2d(0.3, 0.3), new Vector2d(0, 0.3) };
            int n = outline.Length;
            foreach (double y in new[] { 0, 0.5 })
                foreach (Vector2d p in outline)
                    m.AppendVertex(new Vector3d(p.x, y, p.y));
            for (int i = 0; i < n; ++i) {
                int k = (i + 1) % n;
                m.AppendTriangle(i, k, k + n);
                m.AppendTriangle(i, k + n, i + n);
            }
            int[,] end = { { 0, 1, 6 }, { 0, 6, 8 }, { 6, 7, 8 }, { 1, 2, 5 }, { 1, 5, 6 }, { 2, 3, 4 }, { 2, 4, 5 } };
            for (int i = 0; i < end.GetLength(0); ++i) {
                m.AppendTriangle(end[i, 0], end[i, 2], end[i, 1]);
                m.AppendTriangle(end[i, 0] + n, end[i, 1] + n, end[i, 2] + n);
            }
            m.ReverseOrientation();
            int tid = m.FindTriangle(6, 7, 8);
            Index3i tri = m.GetTriangle(tid);
            Vector3d mid = m.GetTriCentroid(tid);
            m.RemoveTriangle(tid);
            int[] tiny = { 0, 1, 2 };
            for (int j = 0; j < 3; ++j)
                tiny[j] = m.AppendVertex(mid + 2e-6 * (m.GetVertex(tri[j]) - mid));
            m.AppendTriangle(tiny[0], tiny[1], tiny[2]);
            for (int j = 0; j < 3; ++j) {
                int k = (j + 1) % 3;
                m.AppendTriangle(tri[j], tri[k], tiny[k]);
                m.AppendTriangle(tri[j], tiny[k], tiny[j]);
            }
            Assert.True(m.IsClosed());
            return m;
        }
        const double Flange = 0.8e-4;

        // the exact resolve cleans its result where a triangle without area is left. All needles of the mesh were cleaned with it, which moved a corner of the flange's upper side onto its lower one
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ATriangleWithoutArea_LeavesAThinWallElsewhere(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Invariance.Transformed(TinyTriangleAndAFlange(), s);
            double Unit(DMesh3 mesh) { return Volume(mesh) / Math.Pow(s.Scale, 3); }
            Assert.True(Math.Abs(0.5 * (0.09 + 0.5 * Flange) - Unit(m)) < 2e-8);
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(m));
            double diagonal = m.CachedBounds.DiagonalLength;
            var repair = new MeshRobustRepair(m);
            DMesh3 clean = repair.without_degenerate(new DMesh3(m), false, diagonal, double.NaN);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(clean));
            Assert.True(Math.Abs(Unit(m) - Unit(clean)) < 1e-9, "lost " + (Unit(m) - Unit(clean)));
            Assert.True(clean.IsSameMesh(repair.without_degenerate(new DMesh3(m), false, diagonal, double.NaN), true, Epsilon: 0));
            // (what it was before)
            DMesh3 needles = new DMesh3(m);
            new MeshPostRepairCleanup(needles).Apply();
            Assert.True(Unit(needles) < Unit(m) - 1e-7, "lost " + (Unit(m) - Unit(needles)));
        }
    }
}
