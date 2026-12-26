using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class GSerializationRoundTripTests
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

        private static byte[] Serialize(Action<BinaryWriter> write)
        {
            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    write(w);
                    w.Flush();
                }
                return ms.ToArray();
            }
        }

        [Fact]
        public void Store_UnsupportedCurve_ThrowsNotSupportedNamingTypeAndLeavesStreamUnchanged()
        {
            IParametricCurve2d ellipse = new Ellipse2d(new Vector2d(1.0, 2.0), 30.0, 4.0, 2.0);
            using (MemoryStream ms = new MemoryStream())
            using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                w.Write(0x12345678);
                w.Flush();
                long posBefore = ms.Position;
                NotSupportedException ex = Assert.Throws<NotSupportedException>(() => gSerialization.Store(ellipse, w));
                Assert.Contains("Ellipse2d", ex.Message);
                w.Flush();
                Assert.Equal(posBefore, ms.Position);
                Assert.Equal(posBefore, ms.Length);
            }

            ParametricCurveSequence2 nested = new ParametricCurveSequence2();
            nested.Append(new Circle2d(Vector2d.Zero, 1.0));
            nested.Append(ellipse);
            ParametricCurveSequence2 outerSeq = new ParametricCurveSequence2();
            outerSeq.IsClosed = true;
            outerSeq.Append(new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0)));
            outerSeq.Append(nested);

            using (MemoryStream ms = new MemoryStream())
            using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                w.Write(0x55AA);
                w.Flush();
                long posBefore = ms.Position;
                NotSupportedException ex = Assert.Throws<NotSupportedException>(() => gSerialization.Store(outerSeq, w));
                Assert.Contains("Ellipse2d", ex.Message);
                w.Flush();
                Assert.Equal(posBefore, ms.Position);
                Assert.Equal(posBefore, ms.Length);
            }

            using (MemoryStream ms = new MemoryStream())
            using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                w.Write(0x55AA);
                w.Flush();
                long posBefore = ms.Position;
                NotSupportedException ex = Assert.Throws<NotSupportedException>(() => gSerialization.Store((IParametricCurve2d)outerSeq, w));
                Assert.Contains("Ellipse2d", ex.Message);
                w.Flush();
                Assert.Equal(posBefore, ms.Position);
                Assert.Equal(posBefore, ms.Length);
            }
        }

        [Fact]
        public void Store_PlanarSolid2dWithUnsupportedCurve_ThrowsNotSupportedAndLeavesStreamUnchanged()
        {
            // Case A: unsupported Outer with valid holes
            PlanarSolid2d badOuter = new PlanarSolid2d();
            badOuter.SetOuter(new Ellipse2d(Vector2d.Zero, 0.0, 10.0, 5.0), false);
            badOuter.AddHole(new Circle2d(new Vector2d(-3.0, 0.0), 1.0));
            badOuter.AddHole(new Circle2d(new Vector2d(3.0, 0.0), 1.0));

            using (MemoryStream ms = new MemoryStream())
            using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                w.Write(0x11223344);
                w.Flush();
                long posBefore = ms.Position;
                NotSupportedException ex = Assert.Throws<NotSupportedException>(() => gSerialization.Store(badOuter, w));
                Assert.Contains("Ellipse2d", ex.Message);
                w.Flush();
                Assert.Equal(posBefore, ms.Position);
                Assert.Equal(posBefore, ms.Length);
            }

            // Case B: valid Outer and first hole, unsupported second hole (whole object checked before writing Outer)
            PlanarSolid2d badHole = new PlanarSolid2d();
            badHole.SetOuter(new Circle2d(Vector2d.Zero, 10.0), false);
            badHole.AddHole(new Circle2d(new Vector2d(-3.0, 0.0), 1.0));
            badHole.AddHole(new Ellipse2d(new Vector2d(3.0, 0.0), 0.0, 2.0, 1.0));

            using (MemoryStream ms = new MemoryStream())
            using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                w.Write(0x11223344);
                w.Flush();
                long posBefore = ms.Position;
                NotSupportedException ex = Assert.Throws<NotSupportedException>(() => gSerialization.Store(badHole, w));
                Assert.Contains("Ellipse2d", ex.Message);
                w.Flush();
                Assert.Equal(posBefore, ms.Position);
                Assert.Equal(posBefore, ms.Length);
            }
        }

        [Fact]
        public void GeneralPolygon2d_RoundTrip_AcceptsSameOrientationAndReversedOuterHole()
        {
            GeneralPolygon2d src = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 10.0, true));
            Polygon2d holeSameOrientation = MakeSquare(2.0, 2.0, 4.0, true);
            src.AddHole(holeSameOrientation, false, false);

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            GeneralPolygon2d dst = new GeneralPolygon2d();
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(dst, r);
            }
            Assert.Equal(src.Outer.VertexCount, dst.Outer.VertexCount);
            Polygon2d restoredHole = Assert.Single(dst.Holes);
            Assert.Equal(holeSameOrientation.VertexCount, restoredHole.VertexCount);
            for (int i = 0; i < holeSameOrientation.VertexCount; ++i)
                Assert.Equal(holeSameOrientation[i], restoredHole[i]);

            // Outer reversed after hole was added with normal checks
            GeneralPolygon2d reversedOuter = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 10.0, true));
            reversedOuter.AddHole(MakeSquare(2.0, 2.0, 4.0, false), true, true);
            reversedOuter.Outer.Reverse();
            byte[] revBytes = Serialize(w => gSerialization.Store(reversedOuter, w));
            GeneralPolygon2d revDst = new GeneralPolygon2d();
            using (MemoryStream ms = new MemoryStream(revBytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(revDst, r);
            }
            Assert.Single(revDst.Holes);
        }

        [Fact]
        public void GeneralPolygon2d_RoundTrip_AcceptsZeroAreaDegenerateHoleInCcwOuter()
        {
            GeneralPolygon2d src = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 10.0, true));
            Polygon2d hole = MakeSquare(2.0, 2.0, 4.0, false);
            src.AddHole(hole, true, true);
            hole[2] = new Vector2d(2.0, 6.0);
            hole[3] = new Vector2d(2.0, 2.0);

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            GeneralPolygon2d dst = new GeneralPolygon2d();
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(dst, r);
            }
            Polygon2d restoredHole = Assert.Single(dst.Holes);
            Assert.Equal(4, restoredHole.VertexCount);
        }

        [Fact]
        public void Restore_GeneralPolygon2d_ReusedDestinationReplacesPreviousHoles()
        {
            GeneralPolygon2d dest = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 20.0, true));
            dest.AddHole(MakeSquare(2.0, 2.0, 4.0, false));

            GeneralPolygon2d src = new GeneralPolygon2d(MakeSquare(100.0, 100.0, 5.0, true));

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(dest, r);
            }

            Assert.Equal(new Vector2d(100.0, 100.0), dest.Outer[0]);
            Assert.Empty(dest.Holes);
        }

        [Fact]
        public void Restore_PlanarSolid2d_ReusedDestinationReplacesPreviousHoles()
        {
            PlanarSolid2d dest = new PlanarSolid2d();
            dest.SetOuter(new Circle2d(Vector2d.Zero, 10.0), false);
            dest.AddHole(new Circle2d(Vector2d.Zero, 2.0));

            PlanarSolid2d src = new PlanarSolid2d();
            src.SetOuter(new Circle2d(new Vector2d(50.0, 50.0), 3.0), false);

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(dest, r);
            }

            Circle2d outer = Assert.IsType<Circle2d>(dest.Outer);
            Assert.Equal(new Vector2d(50.0, 50.0), outer.Center);
            Assert.Empty(dest.Holes);
        }

        [Fact]
        public void Restore_DCurve3_ReusedDestinationReplacesPreviousVertices()
        {
            DCurve3 dest = new DCurve3();
            dest.Closed = false;
            dest.AppendVertex(new Vector3d(9, 9, 9));
            dest.AppendVertex(new Vector3d(8, 8, 8));
            dest.AppendVertex(new Vector3d(7, 7, 7));

            DCurve3 src = new DCurve3();
            src.Closed = true;
            src.AppendVertex(new Vector3d(1, 2, 3));
            src.AppendVertex(new Vector3d(4, 5, 6));

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(dest, r);
            }

            Assert.True(dest.Closed);
            Assert.Equal(2, dest.VertexCount);
            Assert.Equal(new Vector3d(1, 2, 3), dest[0]);
            Assert.Equal(new Vector3d(4, 5, 6), dest[1]);
        }

        [Fact]
        public void Restore_ParametricCurveSequence2_ReusedDestinationReplacesPreviousCurves()
        {
            ParametricCurveSequence2 dest = new ParametricCurveSequence2();
            dest.IsClosed = false;
            dest.Append(new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0)));
            dest.Append(new Segment2d(new Vector2d(1, 0), new Vector2d(1, 1)));

            ParametricCurveSequence2 src = new ParametricCurveSequence2();
            src.IsClosed = true;
            src.Append(new Circle2d(new Vector2d(5, 5), 2.0));

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(ref dest, r);
            }

            Assert.True(dest.IsClosed);
            IParametricCurve2d only = Assert.Single(dest.Curves);
            Assert.IsType<Circle2d>(only);
        }

        [Fact]
        public void Restore_Lists_ReusedDestinationReplacesPreviousElements()
        {
            List<int> destInt = new List<int> { 99, 100 };
            List<float> destFloat = new List<float> { 9.5f };
            List<double> destDouble = new List<double> { 99.5, 100.5 };

            List<int> srcInt = new List<int> { 1, 2, 3 };
            List<float> srcFloat = new List<float> { 1.25f, 2.5f };
            List<double> srcDouble = new List<double> { 3.5 };

            byte[] bytes = Serialize(w => {
                gSerialization.Store(srcInt, w);
                gSerialization.Store(srcFloat, w);
                gSerialization.Store(srcDouble, w);
            });
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(destInt, r);
                gSerialization.Restore(destFloat, r);
                gSerialization.Restore(destDouble, r);
            }

            Assert.Equal(srcInt, destInt);
            Assert.Equal(srcFloat, destFloat);
            Assert.Equal(srcDouble, destDouble);
        }

        [Fact]
        public void Restore_PolyLine2dAndPolygon2d_ReusedDestinationReplacesPreviousVertices()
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

            byte[] bytes = Serialize(w => {
                gSerialization.Store(srcLine, w);
                gSerialization.Store(srcPoly, w);
            });
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(destLine, r);
                gSerialization.Restore(destPoly, r);
            }

            Assert.Equal(2, destLine.VertexCount);
            Assert.Equal(new Vector2d(1, 2), destLine[0]);
            Assert.Equal(3, destPoly.VertexCount);
            Assert.Equal(new Vector2d(0, 0), destPoly[0]);
        }

        [Fact]
        public void Restore_GeneralPolygon2d_NegativeCountThrows()
        {
            byte[] badOuter = Serialize(w => { w.Write(-1); w.Write(0); });
            using (BinaryReader r = new BinaryReader(new MemoryStream(badOuter))) {
                Exception ex = Assert.Throws<Exception>(() => gSerialization.Restore(new GeneralPolygon2d(), r));
                Assert.Contains("negative element count", ex.Message);
            }

            byte[] badHoles = Serialize(w => {
                gSerialization.Store(MakeSquare(0.0, 0.0, 10.0, true), w);
                w.Write(-2);
            });
            using (BinaryReader r = new BinaryReader(new MemoryStream(badHoles))) {
                Exception ex = Assert.Throws<Exception>(() => gSerialization.Restore(new GeneralPolygon2d(), r));
                Assert.Contains("negative element count", ex.Message);
            }
        }

        [Fact]
        public void Restore_Lists_NegativeCountThrows()
        {
            byte[] negBytes = BitConverter.GetBytes(-5);
            using (BinaryReader r1 = new BinaryReader(new MemoryStream(negBytes)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new List<int>(), r1)).Message);
            using (BinaryReader r2 = new BinaryReader(new MemoryStream(negBytes)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new List<float>(), r2)).Message);
            using (BinaryReader r3 = new BinaryReader(new MemoryStream(negBytes)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new List<double>(), r3)).Message);
        }

        [Fact]
        public void Restore_CurvesAndSolid_NegativeCountThrows()
        {
            byte[] badCurve3 = Serialize(w => { w.Write(true); w.Write(-3); });
            using (BinaryReader r = new BinaryReader(new MemoryStream(badCurve3)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new DCurve3(), r)).Message);

            byte[] neg = BitConverter.GetBytes(-3);
            using (BinaryReader r = new BinaryReader(new MemoryStream(neg)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new PolyLine2d(), r)).Message);

            using (BinaryReader r = new BinaryReader(new MemoryStream(neg)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new Polygon2d(), r)).Message);

            byte[] badSeq = Serialize(w => { w.Write(false); w.Write(-3); });
            ParametricCurveSequence2 seq = new ParametricCurveSequence2();
            using (BinaryReader r = new BinaryReader(new MemoryStream(badSeq)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(ref seq, r)).Message);

            byte[] badSolid = Serialize(w => {
                gSerialization.Store((IParametricCurve2d)new Circle2d(Vector2d.Zero, 5.0), w);
                w.Write(-3);
            });
            using (BinaryReader r = new BinaryReader(new MemoryStream(badSolid)))
                Assert.Contains("negative element count", Assert.Throws<Exception>(() => gSerialization.Restore(new PlanarSolid2d(), r)).Message);
        }

        [Fact]
        public void Restore_SimpleStoreAndTransformSequence_NegativeCountThrows()
        {
            string tmp = Path.Combine(Path.GetTempPath(), "g3_simplestore_neg_" + Guid.NewGuid().ToString("N") + ".bin");
            try {
                File.WriteAllBytes(tmp, BitConverter.GetBytes(-1));
                Exception ex = Assert.Throws<Exception>(() => SimpleStore.Restore(tmp));
                Assert.Contains("negative element count", ex.Message);
            } finally {
                if (File.Exists(tmp))
                    File.Delete(tmp);
            }

            byte[] badXform = Serialize(w => { w.Write(1); w.Write(-2); });
            using (BinaryReader r = new BinaryReader(new MemoryStream(badXform))) {
                TransformSequence xf = new TransformSequence();
                Exception ex = Assert.Throws<Exception>(() => xf.Restore(r));
                Assert.Contains("negative element count", ex.Message);
            }
        }

        [Fact]
        public void Restore_DMesh3_WithoutGroupsKeepsMaxGroupIDZero()
        {
            DMesh3 src = MakeTetrahedron(MeshComponents.None);
            Assert.Equal(0, src.MaxGroupID);

            byte[] bytes = Serialize(w => gSerialization.Store(src, w));
            DMesh3 dst = new DMesh3();
            using (MemoryStream ms = new MemoryStream(bytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(dst, r);
            }
            Assert.False(dst.HasTriangleGroups);
            Assert.Equal(0, dst.MaxGroupID);

            // Empty mesh with FaceGroups enabled also keeps MaxGroupID == 0
            DMesh3 emptyGrouped = new DMesh3(MeshComponents.FaceGroups);
            byte[] emptyBytes = Serialize(w => gSerialization.Store(emptyGrouped, w));
            DMesh3 emptyDst = new DMesh3();
            using (MemoryStream ms = new MemoryStream(emptyBytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(emptyDst, r);
            }
            Assert.True(emptyDst.HasTriangleGroups);
            Assert.Equal(0, emptyDst.MaxGroupID);

            // Mesh with FaceGroups keeps MaxGroupID == max(gid) + 1
            DMesh3 grouped = MakeTetrahedron(MeshComponents.FaceGroups);
            byte[] grpBytes = Serialize(w => gSerialization.Store(grouped, w));
            DMesh3 grpDst = new DMesh3();
            using (MemoryStream ms = new MemoryStream(grpBytes))
            using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                gSerialization.Restore(grpDst, r);
            }
            Assert.True(grpDst.HasTriangleGroups);
            Assert.Equal(5, grpDst.MaxGroupID);
        }

        private static (string Name, byte[] Bytes)[] BuildPerTypeFormatSnapshots()
        {
            var gp = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 10.0, true));
            gp.AddHole(MakeSquare(2.0, 2.0, 4.0, false));

            var seq = new ParametricCurveSequence2();
            seq.IsClosed = true;
            seq.Append(new Segment2d(new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0), 0.5));
            seq.Append(new Circle2d(new Vector2d(1.0, 2.0), 3.0) { IsReversed = true });
            seq.Append(new Arc2d(new Vector2d(2.0, 3.0), 4.0, 15.0, 90.0) { IsReversed = false });

            var solid = new PlanarSolid2d();
            solid.SetOuter(new Circle2d(new Vector2d(0.0, 0.0), 10.0), false);
            solid.AddHole(new Circle2d(new Vector2d(1.0, 0.0), 2.0));

            DMesh3 mesh = new DMesh3(MeshComponents.All);
            mesh.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), new Vector3f(0, 0, 1), new Vector3f(1, 0, 0), new Vector2f(0, 0)));
            mesh.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), new Vector3f(0, 0, 1), new Vector3f(0, 1, 0), new Vector2f(1, 0)));
            mesh.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), new Vector3f(0, 0, 1), new Vector3f(0, 0, 1), new Vector2f(0, 1)));
            mesh.AppendTriangle(0, 1, 2, 7);

            var xf = new TransformSequence();
            xf.AppendTranslation(new Vector3d(1.5, -2.5, 3.5));

            return new (string, byte[])[] {
                ("Vector2f", Serialize(w => gSerialization.Store(new Vector2f(1.25f, -2.5f), w))),
                ("Vector2d", Serialize(w => gSerialization.Store(new Vector2d(3.25, -4.5), w))),
                ("Vector3f", Serialize(w => gSerialization.Store(new Vector3f(1.0f, 2.0f, 3.0f), w))),
                ("Vector3d", Serialize(w => gSerialization.Store(new Vector3d(4.0, 5.0, 6.0), w))),
                ("Quaternionf", Serialize(w => gSerialization.Store(new Quaternionf(0.125f, -0.25f, 0.5f, 0.75f), w))),
                ("Frame3f", Serialize(w => gSerialization.Store(new Frame3f(new Vector3f(1, 2, 3), Quaternionf.Identity), w))),
                ("AxisAlignedBox2d", Serialize(w => gSerialization.Store(new AxisAlignedBox2d(new Vector2d(-1, -2), new Vector2d(3, 4)), w))),
                ("ListInt", Serialize(w => gSerialization.Store(new List<int> { -1, 0, 42 }, w))),
                ("ListFloat", Serialize(w => gSerialization.Store(new List<float> { 1.5f, -2.25f }, w))),
                ("ListDouble", Serialize(w => gSerialization.Store(new List<double> { 3.5, -4.25 }, w))),
                ("DCurve3", Serialize(w => gSerialization.Store(new DCurve3(new[] { new Vector3d(1, 2, 3), new Vector3d(4, 5, 6) }, true), w))),
                ("PolyLine2d", Serialize(w => gSerialization.Store(new PolyLine2d(new[] { new Vector2d(1, 2), new Vector2d(3, 4) }), w))),
                ("Polygon2d", Serialize(w => gSerialization.Store(MakeSquare(0, 0, 2, true), w))),
                ("GeneralPolygon2d", Serialize(w => gSerialization.Store(gp, w))),
                ("Segment2d", Serialize(w => gSerialization.Store(new Segment2d(new Vector2d(1, 2), new Vector2d(1, 0), 3.5), w))),
                ("Arc2d", Serialize(w => gSerialization.Store(new Arc2d(new Vector2d(1, 2), 3.0, 10.0, 50.0) { IsReversed = true }, w))),
                ("Circle2d", Serialize(w => gSerialization.Store(new Circle2d(new Vector2d(2, 3), 4.5) { IsReversed = false }, w))),
                ("ParametricCurveSequence2", Serialize(w => gSerialization.Store(seq, w))),
                ("IParametricCurve2d_Segment", Serialize(w => gSerialization.Store((IParametricCurve2d)new Segment2d(new Vector2d(0, 0), new Vector2d(0, 1), 2.0), w))),
                ("IParametricCurve2d_Circle", Serialize(w => gSerialization.Store((IParametricCurve2d)new Circle2d(new Vector2d(1, 1), 2.0), w))),
                ("IParametricCurve2d_Arc", Serialize(w => gSerialization.Store((IParametricCurve2d)new Arc2d(new Vector2d(0, 0), 1.0, 0.0, 45.0), w))),
                ("IParametricCurve2d_Sequence", Serialize(w => gSerialization.Store((IParametricCurve2d)seq, w))),
                ("PlanarSolid2d", Serialize(w => gSerialization.Store(solid, w))),
                ("DMesh3", Serialize(w => gSerialization.Store(mesh, w))),
                ("DVectorDouble", Serialize(w => gSerialization.Store(new DVector<double>(new[] { 1.25, -2.5 }), w))),
                ("DVectorFloat", Serialize(w => gSerialization.Store(new DVector<float>(new[] { 3.25f, -4.5f }), w))),
                ("DVectorInt", Serialize(w => gSerialization.Store(new DVector<int>(new[] { 7, -8 }), w))),
                ("DVectorShort", Serialize(w => gSerialization.Store(new DVector<short>(new short[] { 9, -10 }), w))),
                ("String", Serialize(w => gSerialization.Store("hello", w))),
                ("StringArray", Serialize(w => gSerialization.Store(new[] { "a", "bc" }, w))),
                ("TransformSequence", Serialize(w => xf.Store(w))),
            };
        }

        [Fact]
        public void Store_ByteFormat_MatchesMasterSnapshotForEverySupportedType()
        {
            // Expected bytes captured on unmodified origin/master before Package 1 changes.
            var expected = new Dictionary<string, string> {
                { "Vector2f", "AACgPwAAIMA=" },
                { "Vector2d", "AAAAAAAACkAAAAAAAAASwA==" },
                { "Vector3f", "AACAPwAAAEAAAEBA" },
                { "Vector3d", "AAAAAAAAEEAAAAAAAAAUQAAAAAAAABhA" },
                { "Quaternionf", "AAAAPgAAgL4AAAA/AABAPw==" },
                { "Frame3f", "AACAPwAAAEAAAEBAAAAAAAAAAAAAAAAAAACAPw==" },
                { "AxisAlignedBox2d", "AAAAAAAA8L8AAAAAAAAAwAAAAAAAAAhAAAAAAAAAEEA=" },
                { "ListInt", "AwAAAP////8AAAAAKgAAAA==" },
                { "ListFloat", "AgAAAAAAwD8AABDA" },
                { "ListDouble", "AgAAAAAAAAAAAAxAAAAAAAAAEcA=" },
                { "DCurve3", "AQIAAAAAAAAAAADwPwAAAAAAAABAAAAAAAAACEAAAAAAAAAQQAAAAAAAABRAAAAAAAAAGEA=" },
                { "PolyLine2d", "AgAAAAAAAAAAAPA/AAAAAAAAAEAAAAAAAAAIQAAAAAAAABBA" },
                { "Polygon2d", "BAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAQAAAAAAAAAAAAAAAAAAAAEAAAAAAAAAAQAAAAAAAAAAAAAAAAAAAAEA=" },
                { "GeneralPolygon2d", "BAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAkQAAAAAAAAAAAAAAAAAAAJEAAAAAAAAAkQAAAAAAAAAAAAAAAAAAAJEABAAAABAAAAAAAAAAAAABAAAAAAAAAAEAAAAAAAAAAQAAAAAAAABhAAAAAAAAAGEAAAAAAAAAYQAAAAAAAABhAAAAAAAAAAEA=" },
                { "Segment2d", "AAAAAAAA8D8AAAAAAAAAQAAAAAAAAPA/AAAAAAAAAAAAAAAAAAAMQA==" },
                { "Arc2d", "AAAAAAAA8D8AAAAAAAAAQAAAAAAAAAhAAAAAAAAAJEAAAAAAAABJQAE=" },
                { "Circle2d", "AAAAAAAAAEAAAAAAAAAIQAAAAAAAABJAAA==" },
                { "ParametricCurveSequence2", "AQMAAAABAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAPA/AAAAAAAAAAAAAAAAAADgPwIAAAAAAAAAAADwPwAAAAAAAABAAAAAAAAACEABAwAAAAAAAAAAAABAAAAAAAAACEAAAAAAAAAQQAAAAAAAAC5AAAAAAACAVkAA" },
                { "IParametricCurve2d_Segment", "AQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAPA/AAAAAAAAAEA=" },
                { "IParametricCurve2d_Circle", "AgAAAAAAAAAAAPA/AAAAAAAA8D8AAAAAAAAAQAA=" },
                { "IParametricCurve2d_Arc", "AwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADwPwAAAAAAAAAAAAAAAACARkAA" },
                { "IParametricCurve2d_Sequence", "ZAAAAAEDAAAAAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADwPwAAAAAAAAAAAAAAAAAA4D8CAAAAAAAAAAAA8D8AAAAAAAAAQAAAAAAAAAhAAQMAAAAAAAAAAAAAQAAAAAAAAAhAAAAAAAAAEEAAAAAAAAAuQAAAAAAAgFZAAA==" },
                { "PlanarSolid2d", "AgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAkQAABAAAAAgAAAAAAAAAAAPA/AAAAAAAAAAAAAAAAAAAAQAA=" },
                { "DMesh3", "AgAAAA8AAAAJAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA8D8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADwPwAAAAAAAAAAAwAAAAAAAAABAAAAAgAAAAwAAAAAAAAAAQAAAAAAAAD/////AQAAAAIAAAAAAAAA/////wAAAAACAAAAAAAAAP////8DAAAAAQABAAEACQAAAAAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwkAAAAAAIA/AAAAAAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAgD8GAAAAAAAAAAAAAAAAAIA/AAAAAAAAAAAAAIA/AQAAAAcAAAADAAAAAgACAAIA" },
                { "DVectorDouble", "AgAAAAAAAAAAAPQ/AAAAAAAABMA=" },
                { "DVectorFloat", "AgAAAAAAUEAAAJDA" },
                { "DVectorInt", "AgAAAAcAAAD4////" },
                { "DVectorShort", "AgAAAAkA9v8=" },
                { "String", "BQAAAGhlbGxv" },
                { "StringArray", "AgAAAAEAAABhAgAAAGJj" },
                { "TransformSequence", "AQAAAAEAAAAAAAAAAAAAAAAA+D8AAAAAAAAEwAAAAAAAAAxAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" },
            };

            (string Name, byte[] Bytes)[] actual = BuildPerTypeFormatSnapshots();
            Assert.Equal(expected.Count, actual.Length);
            foreach (var item in actual) {
                byte[] expectedBytes = Convert.FromBase64String(expected[item.Name]);
                Assert.True(
                    expectedBytes.Length == item.Bytes.Length && System.Linq.Enumerable.SequenceEqual(expectedBytes, item.Bytes),
                    $"Byte format mismatch for {item.Name}: expected {expected[item.Name]}, actual {Convert.ToBase64String(item.Bytes)}");
            }
        }
    }
}
