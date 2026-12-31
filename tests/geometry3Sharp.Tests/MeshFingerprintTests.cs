using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshFingerprintTests
    {
        static string ToHex(byte[] bytes)
        {
            return BitConverter.ToString(bytes).Replace("-", "").ToLowerInvariant();
        }

        static ulong ReadLe64(byte[] bytes)
        {
            return ((ulong)bytes[0])
                | ((ulong)bytes[1] << 8)
                | ((ulong)bytes[2] << 16)
                | ((ulong)bytes[3] << 24)
                | ((ulong)bytes[4] << 32)
                | ((ulong)bytes[5] << 40)
                | ((ulong)bytes[6] << 48)
                | ((ulong)bytes[7] << 56);
        }

        static DMesh3 SingleTriangle()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            m.AppendTriangle(0, 1, 2);
            return m;
        }

        static DMesh3 TwoTriangles()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            m.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 3);
            return m;
        }

        // Two published NIST FIPS 180-4 SHA-256 test vectors through the exact same HashWriter.
        [Theory]
        [InlineData("", "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855")]
        [InlineData("abc", "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")]
        public void HashWriter_MatchesPublishedSha256Vectors(string input, string expectedHex)
        {
            byte[] data = Encoding.ASCII.GetBytes(input);
            using (var w = new MeshFingerprint.HashWriter()) {
                w.WriteBytes(data, 0, data.Length);
                byte[] digest = w.Finish();
                Assert.Equal(32, digest.Length);
                Assert.Equal(expectedHex, ToHex(digest));
            }
        }

        [Fact]
        public void HashWriter_MultiBufferPayload_MatchesSystemSha256()
        {
            byte[] data = new byte[5000];
            for (int i = 0; i < data.Length; ++i)
                data[i] = (byte)('a' + (i % 26));

            byte[] expected;
            using (var sha = SHA256.Create())
                expected = sha.ComputeHash(data);

            using (var w = new MeshFingerprint.HashWriter()) {
                w.WriteBytes(data, 0, data.Length);
                Assert.Equal(expected, w.Finish());
            }
        }

        // Pinned digest of exact dyadic triangle (0,0,0), (1,0,0), (0,1,0), tri (0,1,2).
        // Must stay equal on net10.0 and net48.
        [Fact]
        public void SingleTriangle_MatchesFixedFingerprint()
        {
            DMesh3 m = SingleTriangle();
            byte[] digest = MeshFingerprint.Sha256(m);
            ulong s64 = MeshFingerprint.Short64(m);

            Assert.Equal("c803c87ed52cbe3c7a34701d69cb898a3099a0ec21e5a9726985cad3d8f91716", ToHex(digest));
            Assert.Equal(0x3CBE2CD57EC803C8UL, s64);
            Assert.Equal(ReadLe64(digest), s64);
        }

        [Fact]
        public void EmptyMesh_MatchesFixedFingerprint()
        {
            var m = new DMesh3();
            byte[] digest = MeshFingerprint.Sha256(m);
            ulong s64 = MeshFingerprint.Short64(m);

            Assert.Equal("af5570f5a1810b7af78caf4bc70a660f0df51e42baf91d4de5b2328de0e83dfc", ToHex(digest));
            Assert.Equal(0x7A0B81A1F57055AFUL, s64);
        }

        [Fact]
        public void NullMesh_ThrowsArgumentNullException()
        {
            Assert.Throws<ArgumentNullException>(() => MeshFingerprint.Sha256(null));
            Assert.Throws<ArgumentNullException>(() => MeshFingerprint.Short64(null));
        }

        [Fact]
        public void OneUlpCoordinateChange_ChangesFingerprint()
        {
            DMesh3 a = SingleTriangle();
            DMesh3 b = SingleTriangle();
            Vector3d v = b.GetVertex(1);
            v.x = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(v.x) + 1L);
            b.SetVertex(1, v);

            Assert.NotEqual(MeshFingerprint.Sha256(a), MeshFingerprint.Sha256(b));
            Assert.NotEqual(MeshFingerprint.Short64(a), MeshFingerprint.Short64(b));
        }

        [Fact]
        public void FlippingOneTriangle_ChangesFingerprint()
        {
            DMesh3 a = SingleTriangle();
            var b = new DMesh3();
            b.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            b.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            b.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            b.AppendTriangle(0, 2, 1);

            Assert.NotEqual(MeshFingerprint.Sha256(a), MeshFingerprint.Sha256(b));
            Assert.NotEqual(MeshFingerprint.Short64(a), MeshFingerprint.Short64(b));
        }

        [Fact]
        public void SwappingTwoTriangles_ChangesFingerprint()
        {
            DMesh3 a = TwoTriangles();
            var b = new DMesh3();
            b.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            b.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            b.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            b.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            b.AppendTriangle(0, 2, 3);
            b.AppendTriangle(0, 1, 2);

            Assert.NotEqual(MeshFingerprint.Sha256(a), MeshFingerprint.Sha256(b));
            Assert.NotEqual(MeshFingerprint.Short64(a), MeshFingerprint.Short64(b));
        }

        [Fact]
        public void SwappingTwoVertexNumbers_SameShape_ChangesFingerprint()
        {
            DMesh3 a = SingleTriangle();
            var b = new DMesh3();
            // Same triangle shape, vertices 0 and 1 swapped in stored order.
            b.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            b.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            b.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            b.AppendTriangle(1, 0, 2);

            Assert.NotEqual(MeshFingerprint.Sha256(a), MeshFingerprint.Sha256(b));
            Assert.NotEqual(MeshFingerprint.Short64(a), MeshFingerprint.Short64(b));
        }

        [Fact]
        public void NegativeZeroAndPositiveZero_Differ()
        {
            DMesh3 pos = SingleTriangle();
            DMesh3 neg = SingleTriangle();
            neg.SetVertex(0, new Vector3d(-0.0, 0.0, 0.0));

            Assert.NotEqual(BitConverter.DoubleToInt64Bits(pos.GetVertex(0).x), BitConverter.DoubleToInt64Bits(neg.GetVertex(0).x));
            Assert.NotEqual(MeshFingerprint.Sha256(pos), MeshFingerprint.Sha256(neg));
            Assert.NotEqual(MeshFingerprint.Short64(pos), MeshFingerprint.Short64(neg));
        }

        [Fact]
        public void NaNBitPatterns_AreHashedWithoutThrowing()
        {
            double nanA = BitConverter.Int64BitsToDouble(0x7FF8000000000001L);
            double nanB = BitConverter.Int64BitsToDouble(0x7FF8000000000002L);

            DMesh3 a = SingleTriangle();
            a.SetVertex(0, new Vector3d(nanA, 0.0, 0.0));
            DMesh3 b = SingleTriangle();
            b.SetVertex(0, new Vector3d(nanB, 0.0, 0.0));

            Assert.NotEqual(MeshFingerprint.Sha256(a), MeshFingerprint.Sha256(b));
            Assert.NotEqual(MeshFingerprint.Short64(a), MeshFingerprint.Short64(b));
        }

        [Fact]
        public void AttributesAndGroups_AreIgnored()
        {
            DMesh3 plain = TwoTriangles();
            var rich = new DMesh3(MeshComponents.All);
            rich.EnableTriangleGroups();
            foreach (int vid in plain.VertexIndices()) {
                rich.AppendVertex(new NewVertexInfo(
                    plain.GetVertex(vid),
                    new Vector3f(0, 0, 1),
                    new Vector3f(0.25f, 0.5f, 0.75f),
                    new Vector2f(vid * 0.1f, vid * 0.2f)));
            }
            foreach (int tid in plain.TriangleIndices())
                rich.AppendTriangle(plain.GetTriangle(tid), tid + 17);

            Assert.Equal(MeshFingerprint.Sha256(plain), MeshFingerprint.Sha256(rich));
            Assert.Equal(MeshFingerprint.Short64(plain), MeshFingerprint.Short64(rich));
        }

        [Fact]
        public void FreeSlots_MatchCompactCopy()
        {
            DMesh3 m = new TrivialBox3Generator().Generate().MakeDMesh();
            // Add extra vertices and triangles, then remove interior IDs to create gaps in both spaces.
            int vExtra1 = m.AppendVertex(new Vector3d(2, 0, 0));
            int vExtra2 = m.AppendVertex(new Vector3d(0, 2, 0));
            int vExtra3 = m.AppendVertex(new Vector3d(2, 2, 0));
            int vExtra4 = m.AppendVertex(new Vector3d(3, 3, 0));
            int tExtra1 = m.AppendTriangle(vExtra1, vExtra2, vExtra3);
            int tExtra2 = m.AppendTriangle(vExtra2, vExtra3, vExtra4);
            m.RemoveTriangle(tExtra1, bRemoveIsolatedVertices: false);
            m.RemoveTriangle(2, bRemoveIsolatedVertices: false);
            m.RemoveVertex(vExtra1, bRemoveAllTriangles: false, bPreserveManifold: false);
            Assert.True(m.IsTriangle(tExtra2));

            Assert.False(m.IsCompactV);
            Assert.False(m.IsCompactT);

            var compact = new DMesh3(m, bCompact: true);
            Assert.True(compact.IsCompact);
            Assert.Equal(MeshFingerprint.Sha256(m), MeshFingerprint.Sha256(compact));
            Assert.Equal(MeshFingerprint.Short64(m), MeshFingerprint.Short64(compact));
        }

        [Fact]
        public void InputMesh_IsUnchangedAfterHashing()
        {
            DMesh3 m = new TrivialBox3Generator().Generate().MakeDMesh();
            int tsBefore = m.Timestamp;
            int shapeTsBefore = m.ShapeTimestamp;
            int vcBefore = m.VertexCount;
            int tcBefore = m.TriangleCount;
            Vector3d[] vertsBefore = m.VertexIndices().Select(m.GetVertex).ToArray();
            Index3i[] trisBefore = m.TriangleIndices().Select(m.GetTriangle).ToArray();

            byte[] h1 = MeshFingerprint.Sha256(m);
            ulong s1 = MeshFingerprint.Short64(m);

            Assert.Equal(tsBefore, m.Timestamp);
            Assert.Equal(shapeTsBefore, m.ShapeTimestamp);
            Assert.Equal(vcBefore, m.VertexCount);
            Assert.Equal(tcBefore, m.TriangleCount);
            Assert.Equal(vertsBefore, m.VertexIndices().Select(m.GetVertex).ToArray());
            Assert.Equal(trisBefore, m.TriangleIndices().Select(m.GetTriangle).ToArray());
            Assert.Equal(h1, MeshFingerprint.Sha256(m));
            Assert.Equal(s1, MeshFingerprint.Short64(m));
        }

        [Fact]
        public void TwentyParallelCalls_ReturnSameFingerprint()
        {
            DMesh3 compact = new Sphere3Generator_NormalizedCube() { Radius = 1.5, EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 gapped = new DMesh3(compact);
            gapped.RemoveTriangle(0, bRemoveIsolatedVertices: false);
            gapped.RemoveTriangle(5, bRemoveIsolatedVertices: false);
            int spare = gapped.AppendVertex(new Vector3d(9, 9, 9));
            gapped.AppendVertex(new Vector3d(10, 10, 10));
            gapped.RemoveVertex(spare, bRemoveAllTriangles: false, bPreserveManifold: false);
            Assert.False(gapped.IsCompactV);
            Assert.False(gapped.IsCompactT);

            foreach (DMesh3 mesh in new[] { compact, gapped }) {
                byte[] expected = MeshFingerprint.Sha256(mesh);
                ulong expectedShort = MeshFingerprint.Short64(mesh);
                byte[][] digests = new byte[20][];
                ulong[] shorts = new ulong[20];
                Parallel.For(0, 20, i => {
                    digests[i] = MeshFingerprint.Sha256(mesh);
                    shorts[i] = MeshFingerprint.Short64(mesh);
                });
                for (int i = 0; i < 20; ++i) {
                    Assert.Equal(expected, digests[i]);
                    Assert.Equal(expectedShort, shorts[i]);
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LargeMesh_MatchesIndependentReference(bool gapped)
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 20 }.Generate().MakeDMesh();
            if (gapped)
                mesh.RemoveTriangle(3, bRemoveIsolatedVertices: false);

            byte[] expected;
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(mesh.VertexCount);
                bw.Write(mesh.TriangleCount);

                int[] mapV = new int[mesh.MaxVertexID];
                int nextIndex = 0;
                foreach (int vid in mesh.VertexIndices()) {
                    mapV[vid] = nextIndex++;
                    Vector3d v = mesh.GetVertex(vid);
                    bw.Write(BitConverter.DoubleToInt64Bits(v.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.z));
                }

                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    bw.Write(mapV[t.a]);
                    bw.Write(mapV[t.b]);
                    bw.Write(mapV[t.c]);
                }

                bw.Flush();
                using (var sha = SHA256.Create())
                    expected = sha.ComputeHash(ms.ToArray());
            }

            Assert.Equal(expected, MeshFingerprint.Sha256(mesh));
            Assert.Equal(ReadLe64(expected), MeshFingerprint.Short64(mesh));
        }
    }
}
