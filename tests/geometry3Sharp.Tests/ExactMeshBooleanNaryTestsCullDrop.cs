using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3507: the cull of Difference and Intersection switches the cell graph off; where the rays then cost more than the cull
    /// saves, Compute() drops the cull. The result is the same, bit for bit, whichever way it goes.
    /// </summary>
    public class ExactMeshBooleanNaryTestsCullDrop
    {
        // k capped cylinders through the origin with seeded axis directions: long side triangles, many patches
        static List<DMesh3> Cylinders(int k, int slices)
        {
            var rnd = new Random(1);
            return Enumerable.Range(0, k).Select(i => {
                DMesh3 m = new CappedCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 6, Slices = slices }.Generate().MakeDMesh();
                MeshTransforms.Translate(m, new Vector3d(0, -3, 0));
                var axis = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.FromTo(Vector3d.AxisY, axis));
                return m;
            }).ToList();
        }

        static DMesh3 Box(Vector3d center, double half) =>
            new TrivialBox3Generator() { Box = new Box3d(center, half * Vector3d.One) }.Generate().MakeDMesh();

        static List<DMesh3> Operands(Ops op, int k, int slices)
        {
            List<DMesh3> m = Cylinders(k, slices);
            if (op == Ops.Difference)
                m.Insert(0, Box(Vector3d.Zero, 1.5));
            return m;
        }

        static ExactMeshBoolean Run(IList<DMesh3> meshes, Ops op, Action<ExactMeshBoolean> set = null)
        {
            var b = new ExactMeshBoolean(meshes.Select(m => new DMesh3(m)), op);
            set?.Invoke(b);
            Assert.True(b.Compute(), b.Error);
            return b;
        }

        [Theory]
        [InlineData(Ops.Intersection)]
        [InlineData(Ops.Difference)]
        public void ManyPatchesOfLongTriangles_DropTheCull_SameResult(Ops op)
        {
            List<DMesh3> meshes = Operands(op, 20, 16);
            ExactMeshBoolean auto = Run(meshes, op);
            Assert.True(auto.UsedCellGraph);
            Assert.True(auto.CullDropped);
            Assert.True(auto.PhaseMilliseconds.ContainsKey("cull_dropped"));
            Assert.Equal(0, auto.Counts["t3a_culled"]);
            ExactMeshBoolean kept = Run(meshes, op, b => b.CullDropSidesPerPiece = long.MaxValue);
            Assert.False(kept.UsedCellGraph);
            Assert.False(kept.CullDropped);
            Assert.True(kept.Counts["t3a_culled"] > 0);
            Assert.Equal("", Invariance.Difference(kept.Result, auto.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(auto.Result));
        }

        [Fact]
        public void MaxPieces_KeepsTheCull()
        {
            // (the arrangement without the cull has more pieces: it must not be able to exceed a budget the culled one meets)
            List<DMesh3> meshes = Operands(Ops.Intersection, 20, 16);
            ExactMeshBoolean b = Run(meshes, Ops.Intersection, x => x.MaxPieces = 100_000_000);
            Assert.False(b.CullDropped);
            Assert.True(b.Counts["t3a_culled"] > 0);
        }

        [Fact]
        public void OpenMeshAmongTheInputs_KeepsTheCull()
        {
            // (with an open mesh the cell graph does not run, and the cull decides what the result is made of: dropping it could
            // change the mesh and gains nothing). The open square lies far from all others
            List<DMesh3> meshes = Operands(Ops.Difference, 20, 16);
            var square = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(20, 0, 0), new Vector3d(21, 0, 0), new Vector3d(21, 1, 0), new Vector3d(20, 1, 0) })
                square.AppendVertex(v);
            square.AppendTriangle(0, 1, 2);
            square.AppendTriangle(0, 2, 3);
            meshes.Add(square);
            ExactMeshBoolean b = Run(meshes, Ops.Difference, x => x.AllowOpenMeshes = true);
            Assert.False(b.CullDropped);
            Assert.True(b.Counts["t3a_culled"] > 0);
        }

        [Fact]
        public void LargeAssemblyBesideTheBody_KeepsTheCull()
        {
            // a box minus 20 cylinders, and 16 more crossing cylinders far beside it: the rays of the culled arrangement are dear,
            // but the run without the cull would have to intersect the far bodies too, which costs far more
            List<DMesh3> meshes = Operands(Ops.Difference, 20, 16);
            foreach (DMesh3 far in Cylinders(16, 32)) {
                MeshTransforms.Translate(far, new Vector3d(20, 0, 0));
                meshes.Add(far);
            }
            ExactMeshBoolean b = Run(meshes, Ops.Difference);
            Assert.False(b.CullDropped);
            Assert.True(b.Counts["t3a_culled"] > 0);
            // (the sampled rays are not counted, the exact ones neither: the same counts as in a run that does not sample)
            ExactMeshBoolean unsampled = Run(meshes, Ops.Difference, x => x.MaxPieces = 100_000_000);
            Assert.Equal(unsampled.Counts["winding_plane_sides"], b.Counts["winding_plane_sides"]);
            Assert.Equal(unsampled.Counts["winding_plane_sides_exact"], b.Counts["winding_plane_sides_exact"]);
        }

        [Fact]
        public void SheetAmongTheInputs_KeepsTheCull()
        {
            // (the cell graph does not run with a sheet) a square through all of them, subtracted as a sheet
            List<DMesh3> meshes = Operands(Ops.Difference, 20, 16);
            var square = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(-10, 0.1, -10), new Vector3d(10, 0.1, -10), new Vector3d(10, 0.1, 10), new Vector3d(-10, 0.1, 10) })
                square.AppendVertex(v);
            square.AppendTriangle(0, 1, 2);
            square.AppendTriangle(0, 2, 3);
            meshes.Add(square);
            var roles = Enumerable.Repeat(ExactMeshBoolean.InputRole.Solid, meshes.Count).ToList();
            roles[roles.Count - 1] = ExactMeshBoolean.InputRole.Sheet;
            ExactMeshBoolean b = Run(meshes, Ops.Difference, x => x.Roles = roles);
            Assert.False(b.CullDropped);
            Assert.True(b.Counts["t3a_culled"] > 0);
        }

        [Fact]
        public void CheapRays_KeepTheCull()
        {
            // a plate minus small balls, most of them beside it: many patches, each ray meets few triangles
            var rnd = new Random(3);
            var meshes = new List<DMesh3> { new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 5, 0.2)) }.Generate().MakeDMesh() };
            for (int i = 0; i < 128; ++i) {
                DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = 0.4, EdgeVertices = 6 }.Generate().MakeDMesh();
                MeshTransforms.Translate(s, new Vector3d(rnd.NextDouble() * 30 - 15, rnd.NextDouble() * 30 - 15, 0));
                meshes.Add(s);
            }
            ExactMeshBoolean b = Run(meshes, Ops.Difference);
            Assert.True(b.Patches >= b.CellGraphMinPatches, $"patches {b.Patches}");
            Assert.False(b.CullDropped);
            Assert.True(b.Counts["t3a_culled"] > 0);
            // (the sampled rays are not counted: the same count as in a run that does not sample, MaxPieces)
            ExactMeshBoolean unsampled = Run(meshes, Ops.Difference, x => x.MaxPieces = 100_000_000);
            Assert.Equal(unsampled.Counts["winding_plane_sides"], b.Counts["winding_plane_sides"]);
        }

        // the threshold at 0 drops the cull on a small case, so that the invariance and determinism runs stay cheap
        static ExactMeshBoolean RunDropped(IList<DMesh3> meshes, Ops op)
        {
            ExactMeshBoolean b = Run(meshes, op, x => x.CullDropSidesPerPiece = 0);
            Assert.True(b.CullDropped);
            Assert.True(b.UsedCellGraph);
            return b;
        }

        [Fact]
        public void Similarities_DroppedEqualsKept()
        {
            List<DMesh3> meshes = Operands(Ops.Difference, 5, 12);
            ExactMeshBoolean r0 = RunDropped(meshes, Ops.Difference);
            foreach (Similarity sim in Similarity.All()) {
                List<DMesh3> t = meshes.Select(m => Invariance.Transformed(m, sim)).ToList();
                ExactMeshBoolean dropped = RunDropped(t, Ops.Difference);
                ExactMeshBoolean kept = Run(t, Ops.Difference, b => b.CullDropSidesPerPiece = long.MaxValue);
                Assert.True(kept.Counts["t3a_culled"] > 0, $"{sim}");
                Assert.Equal("", Invariance.Difference(kept.Result, dropped.Result));
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(dropped.Result, sim)));
            }
        }

        [Fact]
        public void ParallelEqualsSerial_Repeated_AndReuse()
        {
            List<DMesh3> meshes = Operands(Ops.Intersection, 6, 16);
            ExactMeshBoolean serial;
            gParallel.SerialOnThisThread = true;
            try {
                serial = RunDropped(meshes, Ops.Intersection);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            ExactMeshBoolean parallel = RunDropped(meshes, Ops.Intersection);
            Assert.Equal("", Invariance.Difference(serial.Result, parallel.Result));
            DMesh3 first = parallel.Result;
            // the second Compute() of the instance starts with the cull again and decides the same
            Assert.True(parallel.Compute(), parallel.Error);
            Assert.True(parallel.CullDropped);
            Assert.Equal("", Invariance.Difference(first, parallel.Result));
            parallel.CullDropSidesPerPiece = long.MaxValue;
            Assert.True(parallel.Compute(), parallel.Error);
            Assert.False(parallel.CullDropped);
            Assert.True(parallel.Counts["t3a_culled"] > 0);
            Assert.Equal("", Invariance.Difference(first, parallel.Result));
        }
    }
}
