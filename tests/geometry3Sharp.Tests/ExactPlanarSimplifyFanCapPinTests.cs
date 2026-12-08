using System;
using System.Collections.Generic;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The fan-cap union of #2257 pinned to its result hashes (first so that the indexed ear clipping of ExactPlanarSimplify, B2 lever 2, was
    // shown bit-identical to master). Re-pinned for V2 of lever S2 (docs/design/PLANAR_SIMPLIFY_REGIONS.md section 9): the hole of a hub is
    // triangulated by kernel ears instead of ear clipping, which breaks cocircular ties differently; the same removals and triangle counts,
    // and every edge that differs is the diagonal of a cocircular quad (ExactPlanarSimplifyKernelEarsTests and the PR's probe).
    // Uses the API of the base only. The rim comes from PortableMath, not Math.Sin / Math.Cos (whose
    // last bits differ on Windows and .NET Framework): the pins hold on every platform.
    public class ExactPlanarSimplifyFanCapPinTests : IClassFixture<ExactPlanarSimplifyFanCapPinTests.InvarianceFixture>
    {
        // shared identity baseline for FanCapUnion_IsInvariantUnderTheExactSimilarities (#1928)
        public sealed class InvarianceFixture
        {
            public readonly DMesh3 Cyl;
            public readonly DMesh3 Ball;
            public readonly string IdentityHash;
            public InvarianceFixture()
            {
                Cyl = FanCylinder(1600);
                Ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
                MeshTransforms.Translate(Ball, new Vector3d(0, 0, 10));
                var b0 = new ExactMeshBoolean(Cyl, Ball, Ops.Union);
                Assert.True(b0.Compute(), b0.Error);
                ResultChecks.AssertClean(b0.Result);
                IdentityHash = Hash32(b0.Result);
            }
        }

        readonly InvarianceFixture inv;
        public ExactPlanarSimplifyFanCapPinTests(InvarianceFixture inv) { this.inv = inv; }
        static DMesh3 FanCylinder(int n)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                lo[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 0));
                hi[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 10));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
            }
            return m;
        }

        // the union of a fan-capped cylinder (hubs of degree n) and a small sphere on the top hub: the hash of master's result (taken on
        // master 66657e3e4's library: the plain ear_clip and the old edge checks), at n = 1600 (link polygons of up to about 120 points: the old loop, the new edge checks) and
        // n = 4000 (up to about 300: the indexed path with the tree)
        [Theory]
        [InlineData(1600, "93DBE17C1D18EA204ED719A1D887CC15"), InlineData(4000, "BD405CD486CD65EA48A8DC4CE47C0E84")]
        public void FanCapUnion_IsBitIdenticalToMaster(int n, string masterHash)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            var b = new ExactMeshBoolean(FanCylinder(n), ball, Ops.Union);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(n + 4, b.RemovedVertices);
            ResultChecks.AssertClean(b.Result, $"fan cap {n}");
            Assert.Equal(masterHash, Hash32(b.Result));
        }

        // split from FanCapUnion_IsBitIdenticalToMaster so each test row stays well under 5 s (#1928)
        [Theory]
        [InlineData(1600, "93DBE17C1D18EA204ED719A1D887CC15"), InlineData(4000, "BD405CD486CD65EA48A8DC4CE47C0E84")]
        public void FanCapUnion_Reuse_IsBitIdenticalToMaster(int n, string masterHash)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            var b = new ExactMeshBoolean(FanCylinder(n), ball, Ops.Union);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(masterHash, Hash32(b.Result));
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(masterHash, Hash32(b.Result));
        }

        // serial orders against the parallel run (the simplification's components run in parallel above ParallelFrom); split (#1928)
        [Theory]
        [InlineData(1600, "93DBE17C1D18EA204ED719A1D887CC15"), InlineData(4000, "BD405CD486CD65EA48A8DC4CE47C0E84")]
        public void FanCapUnion_SerialReverseOrder_IsBitIdenticalToMaster(int n, string masterHash)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { -1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = new ExactMeshBoolean(FanCylinder(n), ball, Ops.Union);
                    Assert.True(ser.Compute(), ser.Error);
                    Assert.Equal(masterHash, Hash32(ser.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        // every frame of Similarity.All succeeds with a clean result; the exact frames (the scales by 2^k) give the same bits after mapping
        // back (n = 1600: kernel_ears runs on every frame, n = 4000 is pinned above; identity baseline shared in InvarianceFixture, #1928)
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FanCapUnion_IsInvariantUnderTheExactSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            if (s == Similarity.Identity) {
                Assert.False(string.IsNullOrEmpty(inv.IdentityHash));
                return;
            }
            var b = new ExactMeshBoolean(Invariance.Transformed(inv.Cyl, s), Invariance.Transformed(inv.Ball, s), Ops.Union);
            Assert.True(b.Compute(), $"{s.Name}: {b.Error}");
            ResultChecks.AssertClean(b.Result);
            if (s.IsExact)
                Assert.Equal(inv.IdentityHash, Hash32(Invariance.MappedBack(b.Result, s)));
        }

        // vertex ids and bits of the coordinates, triangle ids and corners (the first 32 hex digits of SHA-256)
        static string Hash32(DMesh3 mesh)
        {
            var buf = new List<byte>();
            void Int(int v) { buf.AddRange(BitConverter.GetBytes(v)); }
            void Dbl(double d) { buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(d))); }
            Int(mesh.VertexCount); Int(mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices()) { Vector3d p = mesh.GetVertex(vid); Int(vid); Dbl(p.x); Dbl(p.y); Dbl(p.z); }
            foreach (int tid in mesh.TriangleIndices()) { Index3i t = mesh.GetTriangle(tid); Int(tid); Int(t.a); Int(t.b); Int(t.c); }
            using (var sha = System.Security.Cryptography.SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "").Substring(0, 32);
        }
    }
}
