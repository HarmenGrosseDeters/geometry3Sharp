using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The passes of MeshPostRepairCleanup visit only what was bad or a fold before and what has changed since then. The mesh, with its ids and the order of the corners, and the counters have to be those of
    /// passes that scan the whole mesh (FullScansForTests), bit for bit
    /// </summary>
    public class MeshPostRepairCleanupPassesTests
    {
        static string State(DMesh3 m, MeshPostRepairCleanup c)
        {
            var s = new List<string> { string.Join(" ", c.RemovedDuplicates, c.DisconnectedBowties, c.FixedDegenerate, c.FixedFolds, c.FlippedComponents, c.RefusedVolumeCollapses, m.MaxVertexID, m.MaxTriangleID, m.MaxEdgeID),
                "changed " + string.Join(",", c.ModifiedTriangles.OrderBy(t => t)), "ratios " + string.Join(",", c.VolumeGuardRatios.Select(BitConverter.DoubleToInt64Bits)) };
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                s.Add(v + ": " + BitConverter.DoubleToInt64Bits(p.x) + " " + BitConverter.DoubleToInt64Bits(p.y) + " " + BitConverter.DoubleToInt64Bits(p.z) + " " + string.Join(",", m.VtxEdgesItr(v)));
            }
            foreach (int t in m.TriangleIndices())
                s.Add(t + ": " + m.GetTriangle(t) + " " + m.GetTriEdges(t));
            foreach (int e in m.EdgeIndices())
                s.Add(e + ": " + m.GetEdge(e));
            return string.Join("\n", s);
        }

        static (string State, MeshPostRepairCleanup Cleanup) Cleaned(DMesh3 input, bool fullScans, Action<MeshPostRepairCleanup> settings = null)
        {
            var m = new DMesh3(input);
            var c = new MeshPostRepairCleanup(m) { FullScansForTests = fullScans, ModifiedTriangles = new HashSet<int>(), VolumeGuardRatios = new List<double>() };
            settings?.Invoke(c);
            c.Apply();
            return (State(m, c), c);
        }

        static MeshPostRepairCleanup AssertTheSame(DMesh3 input, string name, Action<MeshPostRepairCleanup> settings = null)
        {
            var full = Cleaned(input, true, settings);
            var changed = Cleaned(input, false, settings);
            Assert.Equal(name + "\n" + full.State, name + "\n" + changed.State);
            return changed.Cleanup;
        }

        // a bumpy sheet or closed ball whose corners are pushed onto each other, onto edges and through the surface, at random
        static DMesh3 Damaged(int seed)
        {
            var rnd = new Random(seed);
            DMesh3 m;
            int n = 5 + rnd.Next(9);
            if (seed % 3 == 0) {
                m = new DMesh3();
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j)
                        m.AppendVertex(new Vector3d(i, j, 0.3 * Math.Sin(i + 2 * j)));
                for (int i = 0; i + 1 < n; ++i)
                    for (int j = 0; j + 1 < n; ++j) {
                        int a = i * n + j, b = a + n, c = b + 1, d = a + 1;
                        if (rnd.Next(2) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                        else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                    }
            } else {
                m = MeshRobustRepairResolvesTests.Box(Vector3d.Zero, n / 2.0, n - 1);
                if (seed % 3 == 1)
                    MeshEditor.Append(m, MeshRobustRepairResolvesTests.Box(new Vector3d(2 * n, 0, 0), 0.01, 2));
            }
            double[] near = { 0, 1e-9, 1e-7, 1e-5, 1e-4, 1e-3, 1e-2 };
            int[] vertices = m.VertexIndices().ToArray();
            for (int k = 0; k < vertices.Length / (1 + seed % 4); ++k) {
                int v = vertices[rnd.Next(vertices.Length)];
                int[] ring = m.VtxVerticesItr(v).ToArray();
                Vector3d p = m.GetVertex(ring[rnd.Next(ring.Length)]), q = m.GetVertex(ring[rnd.Next(ring.Length)]);
                Vector3d off = near[rnd.Next(near.Length)] * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                double t = rnd.Next(4) == 0 ? 0 : rnd.Next(3) == 0 ? 1.4 : rnd.NextDouble();      // (onto a corner, over the edge, or on it)
                m.SetVertex(v, p + t * (q - p) + off);
            }
            return m;
        }

        [Fact]
        public void DamagedMeshes_AreCleanedAsByFullScans()
        {
            int several = 0, folds = 0, needles = 0, refused = 0;
            for (int seed = 0; seed < 400; ++seed) {
                Action<MeshPostRepairCleanup> settings = c => {
                    c.MaxCollapseDisplacement = new[] { 1e-4, 1e-2, 0.2, 0 }[seed % 4];
                    c.DegenerateAreaFactor = new[] { 1e-12, 1e-8, 1e-5 }[seed / 4 % 3];
                    c.MaxAspectRatio = new[] { 1000, 50, 8 }[seed / 12 % 3];
                    c.FoldAngleDeg = new[] { 175, 150, 120 }[seed / 36 % 3];
                };
                MeshPostRepairCleanup cleanup = AssertTheSame(Damaged(seed), "seed " + seed, settings);
                // (the damage has to reach later passes, else this proves nothing)
                var one = Cleaned(Damaged(seed), false, c => { settings(c); c.MaxPasses = 1; });
                several += cleanup.FixedDegenerate + cleanup.FixedFolds > one.Cleanup.FixedDegenerate + one.Cleanup.FixedFolds ? 1 : 0;
                folds += cleanup.FixedFolds > 0 ? 1 : 0;
                needles += cleanup.FixedDegenerate > 0 ? 1 : 0;
                refused += cleanup.RefusedVolumeCollapses > 0 ? 1 : 0;
            }
            Assert.True(several >= 40 && folds >= 40 && needles >= 100 && refused >= 10, several + " " + folds + " " + needles + " " + refused);
        }

        [Fact]
        public void TheFrame_DoesNotChangeTheVisits()
        {
            for (int seed = 0; seed < 12; ++seed) {
                long? visits = null;
                foreach (Similarity sim in Similarity.All()) {
                    MeshPostRepairCleanup c = AssertTheSame(Invariance.Transformed(Damaged(seed), sim), seed + " " + sim.Name, x => x.MaxAspectRatio = 50);
                    if (sim.IsExact)
                        Assert.Equal(visits = visits ?? c.Visited, c.Visited);
                }
            }
        }

        // a large ball with a few damaged places: the first test of all triangles and edges runs in parallel
        static DMesh3 Large()
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 10, EdgeVertices = 60 };
            DMesh3 m = sphere.Generate().MakeDMesh();
            var rnd = new Random(7);
            for (int k = 0; k < 40; ++k) {
                int v = rnd.Next(m.MaxVertexID);
                int w = m.VtxVerticesItr(v).First();
                m.SetVertex(v, m.GetVertex(w) + 1e-7 * (m.GetVertex(v) - m.GetVertex(w)));
            }
            return m;
        }

        [Fact]
        public void ALargeMesh_IsVisitedAroundItsDamageOnly()
        {
            DMesh3 m = Large();
            MeshPostRepairCleanup c = AssertTheSame(m, "large");
            Assert.True(c.FixedDegenerate >= 40, c.FixedDegenerate + " fixed");
            Assert.True(c.Visited > 0 && c.Visited < m.TriangleCount / 10, c.Visited + " visits of " + m.TriangleCount + " triangles");
        }

        [Fact]
        public void RepeatedAndSerialRuns_GiveTheSame()
        {
            string first = Cleaned(Large(), false).State;
            Assert.Equal(first, Cleaned(Large(), false).State);
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 12345 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    Assert.Equal(first, Cleaned(Large(), false).State);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }

        [Fact]
        public void AnInstance_CanBeUsedAgain()
        {
            var c = new MeshPostRepairCleanup(new DMesh3(Damaged(4))) { ModifiedTriangles = new HashSet<int>(), VolumeGuardRatios = new List<double>() };
            c.Apply();
            foreach (int seed in new[] { 5, 9, 4 }) {
                c.Mesh = new DMesh3(Damaged(seed));
                c.VolumeGuardRatios.Clear();
                c.Apply();
                Assert.Equal(Cleaned(Damaged(seed), true).State, State(c.Mesh, c));
            }
        }
    }
}
