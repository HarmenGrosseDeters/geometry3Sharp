using System;
using System.Collections.Generic;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The fan-cap union of #2257 pinned to master's result hashes (66a9f14f), so the indexed ear clipping of ExactPlanarSimplify (B2 lever 2)
    // is shown bit-identical. Uses the API of the base only: it passes there too.
    public class ExactPlanarSimplifyFanCapPinTests
    {
        static DMesh3 FanCylinder(int n)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                lo[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 0));
                hi[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 10));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
            }
            return m;
        }

        // the union of a fan-capped cylinder (hubs of degree n) and a small sphere on the top hub: the hash of master's result (66a9f14f, the
        // plain ear_clip and the old edge checks), at n = 1600 (link polygons of up to about 120 points: the old loop, the new edge checks) and
        // n = 4000 (up to about 300: the indexed path with the tree)
        [Theory]
        [InlineData(1600, "8586C074E1318679F0A6F6DC6CCA99EA"), InlineData(4000, "80E93A21AD43DE73533E1E79B95193BE")]
        public void FanCapUnion_IsBitIdenticalToMaster(int n, string masterHash)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            var b = new ExactMeshBoolean(FanCylinder(n), ball, Ops.Union);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(n + 4, b.RemovedVertices);
            ResultChecks.AssertClean(b.Result, $"fan cap {n}");
            Assert.Equal(masterHash, Hash32(b.Result));
            // reuse: a second Compute on the same instance
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(masterHash, Hash32(b.Result));
            // serial orders against the parallel run (the simplification's components run in parallel above ParallelFrom)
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
        // back. n = 3600: link polygons of up to about 280 points, the indexed path with the tree (one case per frame: about 2 s each)
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FanCapUnion_IsInvariantUnderTheExactSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            int n = 3600;
            DMesh3 cyl = FanCylinder(n);
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            var b = new ExactMeshBoolean(Invariance.Transformed(cyl, s), Invariance.Transformed(ball, s), Ops.Union);
            Assert.True(b.Compute(), $"{s.Name}: {b.Error}");
            ResultChecks.AssertClean(b.Result);
            if (s.IsExact && s != Similarity.Identity) {
                var b0 = new ExactMeshBoolean(cyl, ball, Ops.Union);
                Assert.True(b0.Compute(), b0.Error);
                Assert.Equal(Hash32(b0.Result), Hash32(Invariance.MappedBack(b.Result, s)));
            }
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
