using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class gSerializationOpenContractTests
    {
        private static Polygon2d MakeSquare(double x0, double y0, double size, bool ccw)
        {
            Polygon2d p = new Polygon2d();
            if (ccw) {
                p.AppendVertex(new Vector2d(x0, y0));
                p.AppendVertex(new Vector2d(x0 + size, y0));
                p.AppendVertex(new Vector2d(x0 + size, y0 + size));
                p.AppendVertex(new Vector2d(x0, y0 + size));
            } else {
                p.AppendVertex(new Vector2d(x0, y0));
                p.AppendVertex(new Vector2d(x0, y0 + size));
                p.AppendVertex(new Vector2d(x0 + size, y0 + size));
                p.AppendVertex(new Vector2d(x0 + size, y0));
            }
            return p;
        }

        private static DMesh3 MakeTetrahedron(MeshComponents components)
        {
            DMesh3 m = new DMesh3(components);
            NewVertexInfo v0 = new NewVertexInfo(new Vector3d(0, 0, 0), new Vector3f(0, 0, -1), new Vector3f(1, 0, 0), new Vector2f(0.0f, 0.0f));
            NewVertexInfo v1 = new NewVertexInfo(new Vector3d(1, 0, 0), new Vector3f(1, 0, 0), new Vector3f(0, 1, 0), new Vector2f(1.0f, 0.0f));
            NewVertexInfo v2 = new NewVertexInfo(new Vector3d(0, 1, 0), new Vector3f(0, 1, 0), new Vector3f(0, 0, 1), new Vector2f(0.0f, 1.0f));
            NewVertexInfo v3 = new NewVertexInfo(new Vector3d(0, 0, 1), new Vector3f(0, 0, 1), new Vector3f(1, 1, 0), new Vector2f(1.0f, 1.0f));
            m.AppendVertex(v0);
            m.AppendVertex(v1);
            m.AppendVertex(v2);
            m.AppendVertex(v3);
            m.AppendTriangle(0, 2, 1, 1);
            m.AppendTriangle(0, 1, 3, 2);
            m.AppendTriangle(1, 2, 3, 3);
            m.AppendTriangle(2, 0, 3, 4);
            return m;
        }

        // S09: Restore(List<int/float/double>) appends onto existing elements on a reused non-empty list
        // instead of replacing (unlike DVector<T>, DMesh3, and string[]).
        [Fact]
        public void S09_RestoreLists_ReusedDestination_ShouldReplacePreviousElements()
        {
            List<int> destInt = new List<int> { 99, 100 };
            List<float> destFloat = new List<float> { 9.5f };
            List<double> destDouble = new List<double> { 99.5, 100.5 };

            List<int> srcInt = new List<int> { 1, 2, 3 };
            List<float> srcFloat = new List<float> { 1.25f, 2.5f };
            List<double> srcDouble = new List<double> { 3.5 };

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(srcInt, w);
                    gSerialization.Store(srcFloat, w);
                    gSerialization.Store(srcDouble, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(destInt, r);
                    gSerialization.Restore(destFloat, r);
                    gSerialization.Restore(destDouble, r);
                }
            }

            Assert.Equal(srcInt, destInt);
            Assert.Equal(srcFloat, destFloat);
            Assert.Equal(srcDouble, destDouble);
        }

        // S10: Restore(PolyLine2d) and Restore(Polygon2d) append onto existing vertices on reused destinations.
        [Fact]
        public void S10_RestorePolyLine2dAndPolygon2d_ReusedDestination_ShouldReplacePreviousVertices()
        {
            PolyLine2d destLine = new PolyLine2d();
            destLine.AppendVertex(new Vector2d(9, 9));
            Polygon2d destPoly = MakeSquare(9.0, 9.0, 1.0, true);

            PolyLine2d srcLine = new PolyLine2d();
            srcLine.AppendVertex(new Vector2d(1, 2));
            srcLine.AppendVertex(new Vector2d(3, 4));
            Polygon2d srcPoly = new Polygon2d();
            srcPoly.AppendVertex(new Vector2d(0, 0));
            srcPoly.AppendVertex(new Vector2d(2, 0));
            srcPoly.AppendVertex(new Vector2d(1, 2));

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(srcLine, w);
                    gSerialization.Store(srcPoly, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(destLine, r);
                    gSerialization.Restore(destPoly, r);
                }
            }

            Assert.Equal(2, destLine.VertexCount);
            Assert.Equal(new Vector2d(1, 2), destLine[0]);
            Assert.Equal(3, destPoly.VertexCount);
            Assert.Equal(new Vector2d(0, 0), destPoly[0]);
        }

        // S12: Restore(List<int/float/double>) silently returns normally on a negative element count
        // instead of throwing like read_count does for DVector<T>, string, and string[].
        [Fact]
        public void S12_RestoreLists_NegativeCount_ShouldThrow()
        {
            byte[] negBytes = BitConverter.GetBytes(-5);
            using (BinaryReader r1 = new BinaryReader(new MemoryStream(negBytes)))
                Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new List<int>(), r1));
            using (BinaryReader r2 = new BinaryReader(new MemoryStream(negBytes)))
                Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new List<float>(), r2));
            using (BinaryReader r3 = new BinaryReader(new MemoryStream(negBytes)))
                Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new List<double>(), r3));
        }

        // S13: Restore(DCurve3/PolyLine2d/Polygon2d/ParametricCurveSequence2/PlanarSolid2d) silently return normally
        // on negative element/curve/hole counts instead of throwing.
        [Fact]
        public void S13_RestoreCurvesAndSolid_NegativeCount_ShouldThrow()
        {
            // DCurve3
            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    w.Write(true);
                    w.Write(-3);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new DCurve3(), r));
                }
            }

            // PolyLine2d
            using (BinaryReader r = new BinaryReader(new MemoryStream(BitConverter.GetBytes(-3)))) {
                Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new PolyLine2d(), r));
            }

            // Polygon2d
            using (BinaryReader r = new BinaryReader(new MemoryStream(BitConverter.GetBytes(-3)))) {
                Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new Polygon2d(), r));
            }

            // ParametricCurveSequence2
            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    w.Write(false);
                    w.Write(-3);
                }
                ms.Position = 0;
                ParametricCurveSequence2 seq = new ParametricCurveSequence2();
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.ThrowsAny<Exception>(() => gSerialization.Restore(ref seq, r));
                }
            }

            // PlanarSolid2d with valid closed outer and negative hole_count
            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store((IParametricCurve2d)new Circle2d(Vector2d.Zero, 5.0), w);
                    w.Write(-3);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new PlanarSolid2d(), r));
                }
            }
        }

        // S14: Restore(DMesh3) overwrites destination buffers before check_buffers runs; a corrupt stream leaves
        // a previously valid reused DMesh3 internally corrupted before throwing.
        [Fact]
        public void S14_RestoreDMesh3_CorruptStream_ShouldNotCorruptExistingDestinationMesh()
        {
            DMesh3 dest = MakeTetrahedron(MeshComponents.VertexNormals);
            Assert.True(dest.CheckValidity(false, FailMode.ReturnOnly));

            DMesh3 badTemplate = new DMesh3(MeshComponents.VertexNormals);
            for (int i = 0; i < 6; ++i)
                badTemplate.AppendVertex(new Vector3d(i, i * 2, i * 3));

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    w.Write(gSerialization.DMesh3Version);
                    w.Write((int)MeshComponents.VertexNormals);
                    gSerialization.Store(badTemplate.VerticesBuffer, w);
                    gSerialization.Store(badTemplate.TrianglesBuffer, w);
                    gSerialization.Store(badTemplate.EdgesBuffer, w);
                    gSerialization.Store(badTemplate.EdgesRefCounts.RawRefCounts, w);
                    DVector<float> wrongNormals = new DVector<float>(new float[] { 0.0f, 1.0f, 0.0f });
                    gSerialization.Store(wrongNormals, w);
                    gSerialization.Store(badTemplate.VerticesRefCounts.RawRefCounts, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.ThrowsAny<Exception>(() => gSerialization.Restore(dest, r));
                }
            }

            bool valid;
            try {
                valid = dest.CheckValidity(false, FailMode.ReturnOnly);
            } catch (Exception) {
                valid = false;
            }
            Assert.True(valid, "Destination DMesh3 was left internally corrupted after failed Restore.");
            Assert.Equal(4, dest.VertexCount);
            Assert.Equal(4, dest.TriangleCount);
            Assert.Equal(12, dest.VerticesBuffer.Length);
        }

        // S15: Restore(DMesh3) on a mesh with HasTriangleGroups == false changes MaxGroupID from 0 to 1
        // because DMesh3.RebuildFromEdgeRefcounts() unconditionally executes max_group_id++.
        [Fact]
        public void S15_RestoreDMesh3_NoGroupsOrEmpty_ShouldPreserveMaxGroupIDZero()
        {
            DMesh3 src = MakeTetrahedron(MeshComponents.None);
            Assert.Equal(0, src.MaxGroupID);

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                DMesh3 dst = new DMesh3();
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(dst, r);
                }
                Assert.False(dst.HasTriangleGroups);
                Assert.Equal(0, dst.MaxGroupID);
            }
        }

        // S17: Restore(ref string[]) overwrites caller's ref array with a partially filled array
        // before throwing EndOfStreamException on a truncated stream.
        [Fact]
        public void S17_RestoreStringArray_TruncatedStream_ShouldNotMutateCallerArray()
        {
            string[] target = new string[] { "keep_me" };

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    // Claim 3 strings; write 1 long string (14 bytes >= 3 * 4 bytes, so read_count passes) then EOF
                    w.Write(3);
                    gSerialization.Store("0123456789", w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.Throws<EndOfStreamException>(() => gSerialization.Restore(ref target, r));
                }
            }

            string kept = Assert.Single(target);
            Assert.Equal("keep_me", kept);
        }
    }
}
