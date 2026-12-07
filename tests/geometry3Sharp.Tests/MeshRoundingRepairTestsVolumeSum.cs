using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRoundingRepair.VolumeBefore / VolumeAfter (B2 lever R5): MeshMeasurements.VolumeArea's terms summed in triangle-id order within
    /// fixed blocks of MeshRoundingRepair.VolumeBlock ids, the blocks in parallel and added in block order. The bits depend on the mesh
    /// only: the same for every schedule and thread count; a mesh within one block keeps VolumeArea's bits.
    /// </summary>
    public class MeshRoundingRepairTestsVolumeSum
    {
        static DMesh3 Blob(int ev, double radius, Vector3d centre)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = ev, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1 + 0.25 * PortableMath.Sin(5 * p.x + 0.3) * PortableMath.Sin(6 * p.y + 0.7) * PortableMath.Sin(7 * p.z + 1.1);
                m.SetVertex(v, centre + p * (radius * s));
            }
            return m;
        }

        // the definition, written out: VolumeArea's term per triangle, in id order per block, the blocks added in order, over 6
        static double BlockVolume(DMesh3 m, Vector3d c)
        {
            int block = MeshRoundingRepair.VolumeBlock;
            double total = 0;
            for (int b = 0; b * block < m.MaxTriangleID; ++b) {
                double sum = 0;
                for (int t = b * block; t < Math.Min(m.MaxTriangleID, (b + 1) * block); ++t) {
                    if (m.IsTriangle(t) == false)
                        continue;
                    Index3i tri = m.GetTriangle(t);
                    Vector3d v0 = m.GetVertex(tri.a) - c, v1 = m.GetVertex(tri.b) - c, v2 = m.GetVertex(tri.c) - c;
                    Vector3d n = (v1 - v0).Cross(v2 - v0);
                    sum += n.x * ((v0.x + v1.x) + v2.x);
                }
                total += sum;
            }
            return total * (1.0 / 6.0);
        }

        static Vector3d Centre(DMesh3 m) => gs.MeshRepairMetrics.TriangleBounds(m).Center;

        static (double before, double after) Volumes(DMesh3 input, int parallelFrom = MeshRoundingRepair.DefaultVolumeParallelFrom)
        {
            var m = new DMesh3(input);
            var r = new MeshRoundingRepair(m) { VolumeParallelFrom = parallelFrom };
            r.Apply();
            return (r.VolumeBefore, r.VolumeAfter);
        }

        // a blob of 41,772 triangles (3 blocks) with ids removed here and there (gaps in the blocks)
        static DMesh3 Large()
        {
            DMesh3 m = Blob(60, 1.0, new Vector3d(3, -2, 1));
            var gone = new List<int>();
            for (int t = 5; t < m.MaxTriangleID; t += 997)
                gone.Add(t);
            // (a few holes: an open mesh still has its sum; the repair's volume is that sum)
            m.RemoveTriangle(gone[0]);
            m.RemoveTriangle(gone[gone.Count / 2]);
            return m;
        }

        [Fact]
        public void ALargeMesh_TheBlockSum()
        {
            DMesh3 m = Large();
            Assert.True(m.MaxTriangleID > 2 * MeshRoundingRepair.VolumeBlock);
            Vector3d c = Centre(m);
            double reference = BlockVolume(m, c);
            // (the input is one whose serial sum rounds differently: the test fails on the serial sum of the base)
            double serial = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), (v) => m.GetVertex(v) - c).x;
            Assert.NotEqual(BitConverter.DoubleToInt64Bits(reference), BitConverter.DoubleToInt64Bits(serial));
            Assert.Equal(serial, reference, 12);
            var (before, after) = Volumes(m);
            Assert.Equal(BitConverter.DoubleToInt64Bits(reference), BitConverter.DoubleToInt64Bits(before));
            // (a clean mesh: the repair changes nothing, the two are equal bit for bit)
            Assert.Equal(BitConverter.DoubleToInt64Bits(before), BitConverter.DoubleToInt64Bits(after));
        }

        // within one block: VolumeArea's bits, as before
        [Fact]
        public void ASmallMesh_KeepsVolumeAreasBits()
        {
            DMesh3 m = Blob(20, 1.0, new Vector3d(3, -2, 1));
            Assert.True(m.MaxTriangleID <= MeshRoundingRepair.VolumeBlock);
            Vector3d c = Centre(m);
            double serial = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), (v) => m.GetVertex(v) - c).x;
            Assert.Equal(BitConverter.DoubleToInt64Bits(serial), BitConverter.DoubleToInt64Bits(Volumes(m).before));
        }

        // tetrahedra with random coordinates: one block each, so VolumeArea's bits, also where the association of the term's three
        // coordinates changes the bits (the test checks that some cases do: a term regrouped as v0 + (v1 + v2) would fail here; on a
        // large mesh the change of one term vanishes in the rounding of the sum)
        [Fact]
        public void SmallMeshes_TheTermIsVolumeAreas_BitForBit()
        {
            var rnd = new Random(31);
            int sensitive = 0;
            for (int it = 0; it < 300; ++it) {
                var m = new DMesh3();
                double scale = Math.Pow(10, rnd.Next(-3, 4));
                Vector3d off = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * scale * 10;
                for (int k = 0; k < 4; ++k)
                    m.AppendVertex(off + new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * scale);
                m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(0, 3, 2);
                Vector3d c = Centre(m);
                double serial = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), (v) => m.GetVertex(v) - c).x;
                double other = 0;
                foreach (int t in m.TriangleIndices()) {
                    Index3i tri = m.GetTriangle(t);
                    Vector3d v0 = m.GetVertex(tri.a) - c, v1 = m.GetVertex(tri.b) - c, v2 = m.GetVertex(tri.c) - c;
                    other += (v1 - v0).Cross(v2 - v0).x * (v0.x + (v1.x + v2.x));
                }
                if (BitConverter.DoubleToInt64Bits(other * (1.0 / 6.0)) != BitConverter.DoubleToInt64Bits(serial))
                    sensitive++;
                Assert.Equal(BitConverter.DoubleToInt64Bits(serial), BitConverter.DoubleToInt64Bits(Volumes(m).before));
            }
            Assert.True(sensitive > 0, "cases where the association matters: " + sensitive);
        }

        // the blocks in parallel (from 1 block) and one after the other (the default below 32 blocks): the same bits
        [Fact]
        public void ParallelBlocks_EqualSerialBlocks()
        {
            DMesh3 m = Large();
            var par = Volumes(m, 1);
            var ser = Volumes(m, int.MaxValue);
            Assert.Equal(BitConverter.DoubleToInt64Bits(ser.before), BitConverter.DoubleToInt64Bits(par.before));
            Assert.Equal(BitConverter.DoubleToInt64Bits(ser.after), BitConverter.DoubleToInt64Bits(par.after));
            Assert.Equal(BitConverter.DoubleToInt64Bits(ser.before), BitConverter.DoubleToInt64Bits(Volumes(m).before));
        }

        [Fact]
        public void SerialOrders_EqualParallel_AndRepeated()
        {
            DMesh3 m = Large();
            var par = Volumes(m, 1);
            Assert.Equal(par, Volumes(m, 1));
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    Assert.Equal(par, Volumes(m, 1));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        // the same instance twice: the same volumes (the counters and the centre are per Apply)
        [Fact]
        public void ApplyTwice_SameVolumes()
        {
            var m = new DMesh3(Large());
            var r = new MeshRoundingRepair(m);
            r.Apply();
            var first = (r.VolumeBefore, r.VolumeAfter);
            r.Apply();
            Assert.Equal(first, (r.VolumeBefore, r.VolumeAfter));
        }

        // the 2^k frames: the volume times 2^(3k), bit for bit; every frame: the block sum of its own mesh
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Invariance.Transformed(Large(), s);
            var (before, after) = Volumes(m);
            Assert.Equal(BitConverter.DoubleToInt64Bits(BlockVolume(m, Centre(m))), BitConverter.DoubleToInt64Bits(before));
            Assert.True(double.IsNaN(before) == false && double.IsInfinity(before) == false);
            Assert.Equal(before, after);
            if (s.IsExact) {
                double id = Volumes(Large()).before;
                Assert.Equal(BitConverter.DoubleToInt64Bits(id * s.Scale * s.Scale * s.Scale), BitConverter.DoubleToInt64Bits(before));
            }
        }
    }
}
