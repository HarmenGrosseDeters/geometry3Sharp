using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Xml;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for experimental per-part <see cref="ThreeMFTransform"/> support in <see cref="ThreeMFWriter"/>.
    /// Verifies translation, non-symmetric 3D rotation (row-vector transpose convention), anisotropic scaling,
    /// mirroring (negative determinant), UTM translations, byte-for-byte identity when omitted/identity,
    /// deterministic package bytes, and explicit rejection of invalid transform inputs.
    /// </summary>
    public class ThreeMFTransformWriteTests
    {
        static DMesh3 AsymmetricPart()
        {
            // Asymmetric 3x5x7 box shifted to [1,4] x [2,7] x [0,7] so rotations & mirroring are unmistakable
            DMesh3 m = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(2.5, 4.5, 3.5), new Vector3d(1.5, 2.5, 3.5))
            }.Generate().MakeDMesh();
            return m;
        }

        static List<DMesh3> ReadThreeMF(byte[] bytes, out IOReadResult res, out List<Dictionary<string, object>> meta)
        {
            var builder = new DMesh3Builder();
            using (var ms = new MemoryStream(bytes)) {
                var reader = new ThreeMFReader { ConvertToMillimeters = false };
                res = reader.Read(ms, ReadOptions.Defaults, builder);
            }
            meta = builder.Metadata;
            return builder.Meshes;
        }

        static double SignedVolume(DMesh3 m) =>
            MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static void AssertVerticesMatchTransform(DMesh3 original, ThreeMFTransform xform, DMesh3 readBack, double tol = 1e-11)
        {
            Assert.Equal(original.VertexCount, readBack.VertexCount);
            Assert.Equal(original.TriangleCount, readBack.TriangleCount);
            Assert.True(readBack.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(readBack, checkSelfIntersections: true));

            int idx = 0;
            foreach (int vid in original.VertexIndices()) {
                Vector3d expected = xform.Apply(original.GetVertex(vid));
                Vector3d actual = readBack.GetVertex(idx++);
                Assert.True(expected.Distance(actual) <= tol,
                    $"Vertex {vid}: expected={expected}, actual={actual}, dist={expected.Distance(actual):E3}");
            }
        }

        [Fact]
        public void WriteWithItemTransforms_TranslationRotationScaleAndMirror_RoundTripExactly()
        {
            DMesh3 part = AsymmetricPart();
            double baseVol = SignedVolume(part);

            // 1. Pure translation (typical plate-packing placement)
            ThreeMFTransform tTranslate = ThreeMFTransform.FromTranslation(new Vector3d(45.25, 110.5, 0.0));

            // 2. Non-symmetric 90-degree rotation around Z + oblique tilt + translation (tests row/col transpose!)
            Matrix3d rot = Matrix3d.AxisAngleD(Vector3d.AxisZ, 90.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, 37.0);
            ThreeMFTransform tRotate = new ThreeMFTransform(rot, new Vector3d(-20.0, 50.0, 12.5));

            // 3. Frame3d placement
            Frame3d frame = new Frame3d(new Vector3d(15.0, -30.0, 5.0), Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53.0));
            ThreeMFTransform tFrame = ThreeMFTransform.FromFrame(frame);

            // 4. Anisotropic scale + translation
            Matrix3d scale = new Matrix3d(2.0, 0, 0, 0, 0.5, 0, 0, 0, 3.0);
            ThreeMFTransform tScale = new ThreeMFTransform(scale, new Vector3d(100.0, 0.0, 10.0));

            // 5. Mirroring (negative determinant: ThreeMFReader must flip triangles to preserve positive volume!)
            Matrix3d mirror = new Matrix3d(-1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0);
            ThreeMFTransform tMirror = new ThreeMFTransform(mirror, new Vector3d(200.0, 0.0, 0.0));

            // 6. Identity item
            ThreeMFTransform tIdent = ThreeMFTransform.Identity;

            var meshes = new List<WriteMesh> {
                new WriteMesh(part, "translated"),
                new WriteMesh(part, "rotated"),
                new WriteMesh(part, "framed"),
                new WriteMesh(part, "scaled"),
                new WriteMesh(part, "mirrored"),
                new WriteMesh(part, "identity")
            };
            var transforms = new List<ThreeMFTransform> { tTranslate, tRotate, tFrame, tScale, tMirror, tIdent };

            byte[] bytes;
            using (var ms = new MemoryStream()) {
                var writer = new ThreeMFWriter();
                IOWriteResult wr = writer.Write(ms, meshes, transforms, WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, wr.code);
                bytes = ms.ToArray();
            }

            // Verify XML structure: identity omits transform attribute, non-identity includes 12-value transform
            using (var ms = new MemoryStream(bytes))
            using (var zip = new ZipArchive(ms, ZipArchiveMode.Read)) {
                var doc = new XmlDocument();
                using (Stream s = zip.GetEntry("3D/3dmodel.model").Open())
                    doc.Load(s);
                XmlNodeList items = doc.GetElementsByTagName("item", ThreeMFReader.CoreNamespace);
                Assert.Equal(6, items.Count);
                for (int i = 0; i < 5; ++i)
                    Assert.False(string.IsNullOrEmpty(((XmlElement)items[i]).GetAttribute("transform")));
                Assert.False(((XmlElement)items[5]).HasAttribute("transform"));
            }

            // Round-trip through ThreeMFReader and verify exact vertices, names, cleanliness, and positive volumes
            List<DMesh3> read = ReadThreeMF(bytes, out IOReadResult rr, out var meta);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Equal(6, read.Count);

            for (int i = 0; i < 6; ++i) {
                Assert.Equal(meshes[i].Name, meta[i]["name"]);
                AssertVerticesMatchTransform(part, transforms[i], read[i]);
            }

            Assert.Equal(baseVol, SignedVolume(read[0]), 9);
            Assert.Equal(baseVol, SignedVolume(read[1]), 9);
            Assert.Equal(baseVol, SignedVolume(read[2]), 9);
            Assert.Equal(baseVol * 3.0, SignedVolume(read[3]), 9); // det(scale) = 2 * 0.5 * 3 = 3
            Assert.Equal(baseVol, SignedVolume(read[4]), 9);       // mirrored triangles flipped -> positive volume
            Assert.Equal(baseVol, SignedVolume(read[5]), 9);
        }

        [Fact]
        public void UtmTranslation_PreservesDoublePrecisionInItemTransform()
        {
            DMesh3 part = AsymmetricPart();
            Vector3d utm = new Vector3d(632117.25, 5712043.5, 142.75);
            ThreeMFTransform tUtm = ThreeMFTransform.FromTranslation(utm);

            byte[] bytes;
            using (var ms = new MemoryStream()) {
                var writer = new ThreeMFWriter { ItemTransforms = new[] { tUtm } };
                Assert.Equal(IOCode.Ok, writer.Write(ms, new List<WriteMesh> { new WriteMesh(part, "utm_part") }, WriteOptions.Defaults).code);
                bytes = ms.ToArray();
            }

            List<DMesh3> read = ReadThreeMF(bytes, out IOReadResult rr, out _);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Single(read);
            AssertVerticesMatchTransform(part, tUtm, read[0], tol: 1e-9);
        }

        [Fact]
        public void IdentityOrNullTransforms_AreByteIdenticalToLegacyWriteAndDeterministic()
        {
            DMesh3 part = AsymmetricPart();
            var meshes = new List<WriteMesh> { new WriteMesh(part, "a"), new WriteMesh(part, "b") };

            byte[] legacy;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, WriteOptions.Defaults).code);
                legacy = ms.ToArray();
            }

            byte[] withIdent;
            using (var ms = new MemoryStream()) {
                var idents = new[] { ThreeMFTransform.Identity, ThreeMFTransform.Identity };
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, idents, WriteOptions.Defaults).code);
                withIdent = ms.ToArray();
            }

            Assert.Equal(legacy, withIdent);

            // Determinism for non-identity transforms
            var xforms = new[] {
                ThreeMFTransform.FromTranslation(new Vector3d(10, 20, 0)),
                ThreeMFTransform.FromRotationTranslation(Quaterniond.AxisAngleD(Vector3d.AxisZ, 45.0), new Vector3d(50, 0, 0))
            };
            byte[] run1, run2;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, xforms, WriteOptions.Defaults).code);
                run1 = ms.ToArray();
            }
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, xforms, WriteOptions.Defaults).code);
                run2 = ms.ToArray();
            }
            Assert.Equal(run1, run2);
        }

        [Fact]
        public void InvalidTransforms_ReturnWriterErrorInsteadOfSilentlyDropping()
        {
            DMesh3 part = AsymmetricPart();
            var meshes = new List<WriteMesh> { new WriteMesh(part, "a"), new WriteMesh(part, "b") };

            // 1. Mismatched transform count
            using (var ms = new MemoryStream()) {
                IOWriteResult r = new ThreeMFWriter().Write(ms, meshes, new[] { ThreeMFTransform.Identity }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.False(string.IsNullOrWhiteSpace(r.message));
            }

            // 2. Non-finite translation
            using (var ms = new MemoryStream()) {
                var bad = new[] { ThreeMFTransform.FromTranslation(new Vector3d(double.NaN, 0, 0)), ThreeMFTransform.Identity };
                IOWriteResult r = new ThreeMFWriter().Write(ms, meshes, bad, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.False(string.IsNullOrWhiteSpace(r.message));
            }

            // 3. Non-finite linear entry
            using (var ms = new MemoryStream()) {
                var badLin = new ThreeMFTransform(new Matrix3d(double.PositiveInfinity, 0, 0, 0, 1, 0, 0, 0, 1), Vector3d.Zero);
                IOWriteResult r = new ThreeMFWriter().Write(ms, meshes, new[] { badLin, ThreeMFTransform.Identity }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.False(string.IsNullOrWhiteSpace(r.message));
            }

            // 4. bCombineMeshes = true with multiple distinct non-identity per-part transforms cannot be represented by one build item
            using (var ms = new MemoryStream()) {
                WriteOptions combined = WriteOptions.Defaults;
                combined.bCombineMeshes = true;
                var xforms = new[] {
                    ThreeMFTransform.FromTranslation(new Vector3d(10, 0, 0)),
                    ThreeMFTransform.FromTranslation(new Vector3d(50, 0, 0))
                };
                IOWriteResult r = new ThreeMFWriter().Write(ms, meshes, xforms, combined);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.False(string.IsNullOrWhiteSpace(r.message));
            }
        }

        [Fact]
        public void SingularAndUnsetTransforms_ReturnWriterErrorNamingUnsetCase()
        {
            DMesh3 part = AsymmetricPart();
            var twoMeshes = new List<WriteMesh> { new WriteMesh(part, "a"), new WriteMesh(part, "b") };

            // 1. Unset element in new ThreeMFTransform[2] (defaults to all zeros, determinant 0)
            var withUnset = new ThreeMFTransform[2];
            withUnset[0] = ThreeMFTransform.FromTranslation(new Vector3d(10, 0, 0));
            using (var ms = new MemoryStream()) {
                IOWriteResult r = new ThreeMFWriter().Write(ms, twoMeshes, withUnset, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.Contains("unset", r.message, StringComparison.OrdinalIgnoreCase);
            }

            // 2. Single unset default(ThreeMFTransform)
            using (var ms = new MemoryStream()) {
                IOWriteResult r = new ThreeMFWriter().Write(
                    ms,
                    new List<WriteMesh> { new WriteMesh(part, "a") },
                    new[] { default(ThreeMFTransform) },
                    WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.Contains("unset", r.message, StringComparison.OrdinalIgnoreCase);
            }

            // 3. Non-zero singular projection onto XY plane (determinant 0)
            var proj = new ThreeMFTransform(new Matrix3d(1, 0, 0, 0, 1, 0, 0, 0, 0), new Vector3d(5, 0, 0));
            using (var ms = new MemoryStream()) {
                IOWriteResult r = new ThreeMFWriter().Write(ms, twoMeshes, new[] { ThreeMFTransform.Identity, proj }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.False(string.IsNullOrWhiteSpace(r.message));
            }

            // 4. Rank-2 singular matrix with linearly dependent rows (determinant 0)
            var rank2 = new ThreeMFTransform(new Matrix3d(1, 2, 3, 4, 5, 6, 7, 8, 9), Vector3d.Zero);
            using (var ms = new MemoryStream()) {
                IOWriteResult r = new ThreeMFWriter().Write(ms, twoMeshes, new[] { rank2, ThreeMFTransform.Identity }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, r.code);
                Assert.False(string.IsNullOrWhiteSpace(r.message));
            }

            // 5. Valid tiny uniform scale (1e-120)^3 underflows naive double determinant to 0, but exact determinant is non-zero
            var tinyScale = new ThreeMFTransform(new Matrix3d(1e-120, 0, 0, 0, 1e-120, 0, 0, 0, 1e-120), Vector3d.Zero);
            using (var ms = new MemoryStream()) {
                IOWriteResult r = new ThreeMFWriter().Write(
                    ms,
                    new List<WriteMesh> { new WriteMesh(part, "tiny") },
                    new[] { tinyScale },
                    WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, r.code);
            }
        }

        [Fact]
        public void ZOnlyScale_IsNotTreatedAsIdentityAndRoundTrips()
        {
            DMesh3 part = AsymmetricPart();
            double baseVol = SignedVolume(part);
            var zScale = new ThreeMFTransform(new Matrix3d(1, 0, 0, 0, 1, 0, 0, 0, 2.5), Vector3d.Zero);
            Assert.False(zScale.IsIdentity);

            byte[] bytes;
            using (var ms = new MemoryStream()) {
                IOWriteResult wr = new ThreeMFWriter().Write(
                    ms,
                    new List<WriteMesh> { new WriteMesh(part, "z_scaled") },
                    new[] { zScale },
                    WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, wr.code);
                bytes = ms.ToArray();
            }

            List<DMesh3> read = ReadThreeMF(bytes, out IOReadResult rr, out _);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Single(read);
            AssertVerticesMatchTransform(part, zScale, read[0]);
            Assert.Equal(baseVol * 2.5, SignedVolume(read[0]), 9);
        }
    }
}
