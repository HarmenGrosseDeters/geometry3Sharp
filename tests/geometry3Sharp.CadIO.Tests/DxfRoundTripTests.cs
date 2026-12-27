using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;
using g3;
using geometry3Sharp.Tests;
using gs;
using Xunit;

namespace geometry3Sharp.CadIO.Tests
{
    public class DxfRoundTripTests
    {
        [Fact]
        public void RoundTrip_AllSupportedEntitiesAndLayers_PreservesDataAndIsDeterministic()
        {
            var doc = new DxfDocument();
            doc.Header.AcadVersion = "AC1027";
            doc.Header.InsUnits = 6; // meters
            doc.Header.ExtMin = new Vector3d(-10, -20, -5);
            doc.Header.ExtMax = new Vector3d(100, 200, 50);

            doc.Layers.Add(new DxfLayer("WALLS") { ColorIndex = 1, LineType = "DASHED", IsLocked = true });
            doc.Layers.Add(new DxfLayer("HIDDEN") { ColorIndex = 3, IsOff = true, IsFrozen = true });

            var block = new DxfBlock("UNIT_TRI") { BasePoint = new Vector3d(1, 0, 0) };
            block.Entities.Add(new DxfLine(new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), "WALLS"));
            doc.Blocks[block.Name] = block;

            var innerBlock = new DxfBlock("NESTED");
            innerBlock.Entities.Add(new DxfInsert {
                BlockName = "UNIT_TRI",
                Position = new Vector3d(0, 5, 0),
                Scale = new Vector3d(2, 2, 1),
                RotationDeg = 90
            });
            doc.Blocks[innerBlock.Name] = innerBlock;

            doc.Entities.Add(new DxfLine(new Vector3d(0, 0, 0), new Vector3d(10, 5, 2), "WALLS") { ColorIndex = 2 });

            var lw = new DxfLwPolyline { Layer = "WALLS", IsClosed = true, Elevation = 3.5 };
            lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0), bulge: 0.0, startWidth: 0.1, endWidth: 0.2));
            lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(4, 0), bulge: 1.0));   // CCW semicircle
            lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(4, 4), bulge: -1.0));  // CW semicircle
            doc.Entities.Add(lw);

            var pl3d = new DxfPolyline { Layer = "0", Is3D = true, IsClosed = false, Flags = 8 };
            pl3d.Vertices.Add(new Vector3d(0, 0, 0));
            pl3d.Vertices.Add(new Vector3d(1, 2, 3));
            pl3d.Vertices.Add(new Vector3d(4, 5, 6));
            doc.Entities.Add(pl3d);

            var pl2d = new DxfPolyline { Layer = "WALLS", Is3D = false, IsClosed = true, Elevation = 1.25 };
            pl2d.Vertices.Add(new Vector3d(0, 0, 1.25));
            pl2d.Vertices.Add(new Vector3d(5, 0, 1.25));
            pl2d.Vertices.Add(new Vector3d(5, 5, 1.25));
            pl2d.Bulges.Add(0.0);
            pl2d.Bulges.Add(0.5);
            pl2d.Bulges.Add(0.0);
            doc.Entities.Add(pl2d);

            doc.Entities.Add(new DxfArc { Center = new Vector3d(1, 2, 3), Radius = 5.0, StartAngleDeg = 0, EndAngleDeg = 90 });
            doc.Entities.Add(new DxfCircle { Center = new Vector3d(2, 3, 0), Radius = 4.0 });
            doc.Entities.Add(new DxfEllipse {
                Center = new Vector3d(0, 0, 0),
                MajorAxisEndpoint = new Vector3d(5, 0, 0),
                MinorToMajorRatio = 0.5,
                StartParameter = 0.0,
                EndParameter = MathUtil.TwoPI
            });

            var spline = new DxfSpline { Degree = 2, Flags = 4 };
            spline.Knots.AddRange(new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
            spline.ControlPoints.Add(new Vector3d(1, 0, 0));
            spline.ControlPoints.Add(new Vector3d(1, 1, 0));
            spline.ControlPoints.Add(new Vector3d(0, 1, 0));
            spline.Weights.AddRange(new[] { 1.0, MathUtil.SqrtTwoInv, 1.0 });
            doc.Entities.Add(spline);

            doc.Entities.Add(new Dxf3DFace {
                V0 = new Vector3d(0, 0, 0),
                V1 = new Vector3d(1, 0, 0),
                V2 = new Vector3d(1, 1, 0),
                V3 = new Vector3d(0, 1, 0),
                IsQuad = true,
                InvisibleEdgeFlags = 2
            });

            doc.Entities.Add(new DxfSolid {
                V0 = new Vector3d(0, 0, 0),
                V1 = new Vector3d(2, 0, 0),
                V2 = new Vector3d(0, 2, 0),
                V3 = new Vector3d(2, 2, 0),
                IsQuad = true
            });

            doc.Entities.Add(new DxfInsert {
                BlockName = "NESTED",
                Position = new Vector3d(10, 20, 0),
                ColumnCount = 2,
                RowCount = 2,
                ColumnSpacing = 3,
                RowSpacing = 4
            });

            string text1 = DxfWriter.WriteToString(doc);
            string text2 = DxfWriter.WriteToString(doc);
            Assert.Equal(text1, text2); // byte-identical determinism
            Assert.DoesNotContain("\r\n", text1);

            DxfWriteResult writeRes;
            using (var ms = new MemoryStream()) {
                writeRes = DxfWriter.Write(ms, doc);
                Assert.True(writeRes.Ok, writeRes.Error);
            }
            Assert.Contains(writeRes.Warnings, w => w.Contains("AC1027") && w.Contains("AC1009"));
            Assert.Contains(writeRes.Warnings, w => w.Contains("$INSUNITS"));
            Assert.Contains(writeRes.Warnings, w => w.Contains("ELLIPSE"));
            Assert.Contains(writeRes.Warnings, w => w.Contains("SPLINE"));

            DxfReadResult read = DxfReader.ReadString(text1);
            Assert.True(read.Ok, read.Error);
            Assert.NotNull(read.Document);
            DxfDocument rt = read.Document;

            Assert.Equal("AC1009", rt.Header.AcadVersion);
            Assert.Equal(0, rt.Header.InsUnits);
            Assert.Equal(doc.Header.ExtMin.Value, rt.Header.ExtMin.Value);
            Assert.Equal(doc.Header.ExtMax.Value, rt.Header.ExtMax.Value);

            Assert.Contains(rt.Layers, l => l.Name == "WALLS" && l.ColorIndex == 1 && l.LineType == "DASHED" && l.IsLocked && !l.IsOff);
            Assert.Contains(rt.Layers, l => l.Name == "HIDDEN" && l.ColorIndex == 3 && l.IsOff && l.IsFrozen);
            Assert.Equal(2, rt.Blocks.Count);
            Assert.Equal(doc.Entities.Count, rt.Entities.Count);

            var rtLine = Assert.IsType<DxfLine>(rt.Entities[0]);
            Assert.Equal("WALLS", rtLine.Layer);
            Assert.Equal(2, rtLine.ColorIndex);
            Assert.Equal(new Vector3d(0, 0, 0), rtLine.Start);
            Assert.Equal(new Vector3d(10, 5, 2), rtLine.End);

            // LWPOLYLINE lowers losslessly to R12 2D POLYLINE preserving vertices, elevation, bulges, and closed flag.
            var rtLw = Assert.IsType<DxfPolyline>(rt.Entities[1]);
            Assert.False(rtLw.Is3D);
            Assert.True(rtLw.IsClosed);
            Assert.Equal(3.5, rtLw.Elevation);
            Assert.Equal(3, rtLw.Vertices.Count);
            Assert.Equal(1.0, rtLw.Bulges[1]);
            Assert.Equal(-1.0, rtLw.Bulges[2]);

            var rtArc = Assert.IsType<DxfArc>(rt.Entities[4]);
            Assert.Equal(new Vector3d(1, 2, 3), rtArc.Center);
            Assert.Equal(5.0, rtArc.Radius);
            Assert.Equal(0.0, rtArc.StartAngleDeg);
            Assert.Equal(90.0, rtArc.EndAngleDeg);

            var rtCircle = Assert.IsType<DxfCircle>(rt.Entities[5]);
            Assert.Equal(new Vector3d(2, 3, 0), rtCircle.Center);
            Assert.Equal(4.0, rtCircle.Radius);

            // ELLIPSE and SPLINE convert cleanly to R12 3D POLYLINE curves.
            var rtEllipse = Assert.IsType<DxfPolyline>(rt.Entities[6]);
            Assert.True(rtEllipse.Is3D);
            Assert.True(rtEllipse.IsClosed);
            Assert.True(rtEllipse.Vertices.Count >= 4);

            var rtSpline = Assert.IsType<DxfPolyline>(rt.Entities[7]);
            Assert.True(rtSpline.Is3D);
            Assert.True(rtSpline.Vertices.Count >= 3);
            foreach (Vector3d p in rtSpline.Vertices)
                Assert.True(Math.Abs(p.Length - 1.0) < 1e-12);

            var rtFace = Assert.IsType<Dxf3DFace>(rt.Entities[8]);
            Assert.True(rtFace.IsQuad);
            Assert.Equal(new Vector3d(0, 1, 0), rtFace.V3);
            Assert.Equal(2, rtFace.InvisibleEdgeFlags);

            var rtSolid = Assert.IsType<DxfSolid>(rt.Entities[9]);
            Assert.True(rtSolid.IsQuad);
            Assert.Equal(new Vector3d(2, 0, 0), rtSolid.V1);
            Assert.Equal(new Vector3d(0, 2, 0), rtSolid.V2);
            Assert.Equal(new Vector3d(2, 2, 0), rtSolid.V3);

            var rtIns = Assert.IsType<DxfInsert>(rt.Entities[10]);
            Assert.Equal(2, rtIns.ColumnCount);
            Assert.Equal(2, rtIns.RowCount);
            Assert.Equal(3.0, rtIns.ColumnSpacing);
            Assert.Equal(4.0, rtIns.RowSpacing);
        }

        [Fact]
        public void AsciiReader_PostR12Entities_LwPolylineEllipseAndRationalSpline_ParsedDirectly()
        {
            string dxf =
                "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1024\n0\nENDSEC\n" +
                "0\nSECTION\n2\nENTITIES\n" +
                "0\nLWPOLYLINE\n8\nWALLS\n90\n3\n70\n1\n38\n3.5\n" +
                "10\n0\n20\n0\n40\n0.1\n41\n0.2\n" +
                "10\n4\n20\n0\n42\n1\n" +
                "10\n4\n20\n4\n42\n-1\n" +
                "0\nELLIPSE\n8\n0\n10\n0\n20\n0\n30\n0\n11\n5\n21\n0\n31\n0\n40\n0.5\n41\n0\n42\n6.283185307179586\n" +
                "0\nSPLINE\n8\n0\n70\n4\n71\n2\n72\n6\n73\n3\n74\n0\n" +
                "40\n0\n40\n0\n40\n0\n40\n1\n40\n1\n40\n1\n" +
                "41\n1\n41\n0.7071067811865476\n41\n1\n" +
                "10\n1\n20\n0\n30\n0\n10\n1\n20\n1\n30\n0\n10\n0\n20\n1\n30\n0\n" +
                "0\nENDSEC\n0\nEOF\n";

            DxfReadResult rr = DxfReader.ReadString(dxf);
            Assert.True(rr.Ok, rr.Error);
            Assert.Equal("AC1024", rr.Document.Header.AcadVersion);
            Assert.Equal(3, rr.Document.Entities.Count);

            var lw = Assert.IsType<DxfLwPolyline>(rr.Document.Entities[0]);
            Assert.True(lw.IsClosed);
            Assert.Equal(3.5, lw.Elevation);
            Assert.Equal(0.1, lw.Vertices[0].StartWidth);
            Assert.Equal(0.2, lw.Vertices[0].EndWidth);
            Assert.Equal(1.0, lw.Vertices[1].Bulge);
            Assert.Equal(-1.0, lw.Vertices[2].Bulge);

            var el = Assert.IsType<DxfEllipse>(rr.Document.Entities[1]);
            Assert.Equal(new Vector3d(5, 0, 0), el.MajorAxisEndpoint);
            Assert.Equal(0.5, el.MinorToMajorRatio);
            Assert.True(Math.Abs(el.EndParameter - MathUtil.TwoPI) < 1e-12);

            var sp = Assert.IsType<DxfSpline>(rr.Document.Entities[2]);
            Assert.Equal(2, sp.Degree);
            Assert.True(sp.IsRational);
            Assert.Equal(3, sp.Weights.Count);
            Assert.True(Math.Abs(sp.Weights[1] - MathUtil.SqrtTwoInv) < 1e-15);
        }

        [Fact]
        public void StreamOverloads_LeaveStreamOpen()
        {
            var doc = new DxfDocument();
            doc.Entities.Add(new DxfLine(Vector3d.Zero, new Vector3d(1, 2, 3)));

            using (var ms = new MemoryStream()) {
                DxfWriteResult wr = DxfWriter.Write(ms, doc);
                Assert.True(wr.Ok, wr.Error);
                Assert.True(ms.CanRead && ms.CanWrite);

                ms.Position = 0;
                DxfReadResult rr = DxfReader.Read(ms);
                Assert.True(rr.Ok, rr.Error);
                Assert.True(ms.CanRead && ms.CanWrite);
                Assert.Single(rr.Document.Entities);
            }
        }

        [Fact]
        public void RationalSpline_QuarterCircle_AllSampledPointsLieOnUnitCircle()
        {
            var doc = new DxfDocument();
            var spline = new DxfSpline { Degree = 2, Flags = 4 };
            spline.Knots.AddRange(new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
            spline.ControlPoints.Add(new Vector3d(1, 0, 0));
            spline.ControlPoints.Add(new Vector3d(1, 1, 0));
            spline.ControlPoints.Add(new Vector3d(0, 1, 0));
            spline.Weights.AddRange(new[] { 1.0, MathUtil.SqrtTwoInv, 1.0 });
            doc.Entities.Add(spline);

            DxfConvertResult res = DxfGeometryConverter.Convert(doc, new DxfConvertOptions { SplineSamplesPerSpan = 32 });
            Assert.True(res.Ok, res.Error);
            PolyLine3d pl = Assert.Single(res.PolyLines3d);
            Assert.Equal(33, pl.VertexCount);
            for (int i = 0; i < pl.VertexCount; ++i) {
                Vector3d p = pl[i];
                Assert.True(p.IsFinite);
                Assert.True(Math.Abs(p.Length - 1.0) < 1e-12, "Expected unit radius, got " + p.Length);
                Assert.True(p.x >= -1e-12 && p.y >= -1e-12);
            }
            Assert.True((pl[0] - new Vector3d(1, 0, 0)).Length < 1e-12);
            Assert.True((pl[pl.VertexCount - 1] - new Vector3d(0, 1, 0)).Length < 1e-12);
        }

        [Fact]
        public void LwPolyline_PositiveAndNegativeBulge_ProducesAccurateArcs()
        {
            var doc = new DxfDocument();
            var lwPos = new DxfLwPolyline { IsClosed = false };
            lwPos.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0), bulge: 1.0)); // CCW semicircle centered at (1,0), dips to (1,-1)
            lwPos.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(2, 0), bulge: 0.0));
            doc.Entities.Add(lwPos);

            var lwNeg = new DxfLwPolyline { IsClosed = false };
            lwNeg.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0), bulge: -1.0)); // CW semicircle centered at (1,0), arches to (1,+1)
            lwNeg.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(2, 0), bulge: 0.0));
            doc.Entities.Add(lwNeg);

            DxfConvertResult res = DxfGeometryConverter.Convert(doc, new DxfConvertOptions { ChordTolerance = 1e-3 });
            Assert.True(res.Ok, res.Error);
            Assert.Equal(2, res.PolyLines2d.Count);

            PolyLine2d ccw = res.PolyLines2d[0];
            PolyLine2d cw = res.PolyLines2d[1];
            double minY = double.MaxValue, maxY = double.MinValue;
            foreach (Vector2d p in ccw.Vertices) {
                Assert.True(Math.Abs((p - new Vector2d(1, 0)).Length - 1.0) < 1e-12);
                minY = Math.Min(minY, p.y);
            }
            foreach (Vector2d p in cw.Vertices) {
                Assert.True(Math.Abs((p - new Vector2d(1, 0)).Length - 1.0) < 1e-12);
                maxY = Math.Max(maxY, p.y);
            }
            Assert.True(minY < -0.999);
            Assert.True(maxY > 0.999);
        }

        [Fact]
        public void PolygonNesting_OuterHoleAndIsland_AssignsExactWindings()
        {
            var doc = new DxfDocument();
            // Outer 20x20 (given CW to verify reversal to CCW), hole 12x12 (given CCW -> CW), island 4x4 (given CW -> CCW)
            doc.Entities.Add(MakeRectLw(0, 0, 20, 20, clockwise: true));
            doc.Entities.Add(MakeRectLw(4, 4, 16, 16, clockwise: false));
            doc.Entities.Add(MakeRectLw(8, 8, 12, 12, clockwise: true));

            DxfConvertResult res = DxfGeometryConverter.Convert(doc);
            Assert.True(res.Ok, res.Error);
            Assert.Equal(2, res.Polygons.Count);

            double totalArea = 0.0;
            foreach (GeneralPolygon2d gp in res.Polygons) {
                Assert.False(gp.Outer.IsClockwise);
                foreach (Polygon2d h in gp.Holes)
                    Assert.True(h.IsClockwise);
                totalArea += gp.Area;
            }
            // (20*20 - 12*12) + 4*4 = 256 + 16 = 272
            Assert.True(Math.Abs(totalArea - 272.0) < 1e-12);
        }

        [Fact]
        public void WriteMeshAndReadBack_ClosedUnitBox_PassesNotCleanReason()
        {
            DMesh3 box = MakeUnitBox();
            using (var ms = new MemoryStream()) {
                DxfWriteResult wr = DxfWriter.WriteMesh(ms, box);
                Assert.True(wr.Ok, wr.Error);

                ms.Position = 0;
                DxfReadResult rr = DxfReader.Read(ms);
                Assert.True(rr.Ok, rr.Error);

                DMesh3 roundTripped = DxfGeometryConverter.ToMesh(rr.Document);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(roundTripped));
                Assert.Equal(8, roundTripped.VertexCount);
                Assert.Equal(12, roundTripped.TriangleCount);
                Vector2d va = MeshMeasurements.VolumeArea(roundTripped, roundTripped.TriangleIndices(), roundTripped.GetVertex);
                Assert.True(Math.Abs(va.x - 1.0) < 1e-12);
                Assert.True(Math.Abs(va.y - 6.0) < 1e-12);
            }
        }

        [Fact]
        public void Utm1e8Coordinates_WithOriginOffset_PreservesSubMillimetrePrecision()
        {
            var utm = new Vector3d(100000000.0, 200000000.0, 500.0);
            var delta = new Vector3d(0.001, 0.002, 0.003);
            DMesh3 box = MakeUnitBox();
            using (var ms = new MemoryStream()) {
                DxfWriteResult wr = DxfWriter.WriteMesh(ms, box, utm + delta);
                Assert.True(wr.Ok, wr.Error);

                ms.Position = 0;
                DxfReadResult rr = DxfReader.Read(ms);
                Assert.True(rr.Ok, rr.Error);

                DxfConvertResult conv = DxfGeometryConverter.Convert(rr.Document, new DxfConvertOptions { OriginOffset = utm });
                Assert.True(conv.Ok, conv.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(conv.Mesh));
                Vector2d va = MeshMeasurements.VolumeArea(conv.Mesh, conv.Mesh.TriangleIndices(), conv.Mesh.GetVertex);
                Assert.True(Math.Abs(va.x - 1.0) < 1e-6);

                // Also verify AutoOriginOffset
                DxfConvertResult autoConv = DxfGeometryConverter.Convert(rr.Document, new DxfConvertOptions { AutoOriginOffset = true });
                Assert.True(autoConv.Ok, autoConv.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(autoConv.Mesh));
                Assert.True(autoConv.UsedOriginOffset.Distance(utm) < 5.0);
            }
        }

        [Fact]
        public void WritePolygonsAndPolyLines_RoundTrip_PreservesAreasAndVertices()
        {
            var outer = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) });
            var hole = new Polygon2d(new[] { new Vector2d(2, 2), new Vector2d(2, 8), new Vector2d(8, 8), new Vector2d(8, 2) });
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole);

            using (var ms = new MemoryStream()) {
                Assert.True(DxfWriter.WritePolygons(ms, new[] { gp }, "PARCEL").Ok);
                ms.Position = 0;
                DxfReadResult rr = DxfReader.Read(ms);
                Assert.True(rr.Ok, rr.Error);
                List<GeneralPolygon2d> polys = DxfGeometryConverter.ToPolygons(rr.Document);
                Assert.Single(polys);
                Assert.Single(polys[0].Holes);
                Assert.True(Math.Abs(polys[0].Area - 64.0) < 1e-12);
            }

            var pl2 = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(3, 4) });
            using (var ms = new MemoryStream()) {
                Assert.True(DxfWriter.WritePolyLines(ms, new[] { pl2 }).Ok);
                ms.Position = 0;
                List<PolyLine2d> rt = DxfGeometryConverter.ToPolyLines2d(DxfReader.Read(ms).Document);
                Assert.Single(rt);
                Assert.Equal(2, rt[0].VertexCount);
                Assert.Equal(new Vector2d(3, 4), rt[0][1]);
            }

            var pl3 = new PolyLine3d(new[] { new Vector3d(1, 2, 3), new Vector3d(4, 5, 6) });
            using (var ms = new MemoryStream()) {
                Assert.True(DxfWriter.WritePolyLines(ms, new[] { pl3 }).Ok);
                ms.Position = 0;
                List<PolyLine3d> rt = DxfGeometryConverter.ToPolyLines3d(DxfReader.Read(ms).Document);
                Assert.Single(rt);
                Assert.Equal(new Vector3d(4, 5, 6), rt[0][1]);
            }
        }

        [Fact]
        public void InsertWithMirrorScaleAndArray_FlipsFaceWindingAndAppliesBasePoint()
        {
            var doc = new DxfDocument();
            var block = new DxfBlock("TRI") { BasePoint = new Vector3d(1, 0, 0) };
            block.Entities.Add(new Dxf3DFace {
                V0 = new Vector3d(1, 0, 0),
                V1 = new Vector3d(2, 0, 0),
                V2 = new Vector3d(1, 1, 0),
                V3 = new Vector3d(1, 1, 0),
                IsQuad = false
            });
            doc.Blocks["TRI"] = block;
            doc.Entities.Add(new DxfInsert {
                BlockName = "TRI",
                Position = new Vector3d(10, 0, 0),
                Scale = new Vector3d(-1, 1, 1), // mirror X
                ColumnCount = 2,
                RowCount = 1,
                ColumnSpacing = 5
            });

            DxfConvertResult res = DxfGeometryConverter.Convert(doc);
            Assert.True(res.Ok, res.Error);
            Assert.Equal(2, res.Mesh.TriangleCount);
            AxisAlignedBox3d bounds = res.Mesh.CachedBounds;
            // Column 0: base (1,0,0) -> mirror X (0,-1,0) -> pos (10,0,0) -> x in [9,10]; Column 1: x in [14,15].
            Assert.True(Math.Abs(bounds.Min.x - 9.0) < 1e-12);
            Assert.True(Math.Abs(bounds.Max.x - 15.0) < 1e-12);
            Assert.True(Math.Abs(bounds.Min.y - 0.0) < 1e-12);
            Assert.True(Math.Abs(bounds.Max.y - 1.0) < 1e-12);
            foreach (int tid in res.Mesh.TriangleIndices()) {
                Index3i t = res.Mesh.GetTriangle(tid);
                Vector3d n = (res.Mesh.GetVertex(t.b) - res.Mesh.GetVertex(t.a)).Cross(res.Mesh.GetVertex(t.c) - res.Mesh.GetVertex(t.a));
                Assert.True(n.z > 0.0, "Mirrored triangle winding should be flipped back to +Z.");
            }
        }

        [Fact]
        public void SolidQuadZOrder_ProducesValidTwoTriangleQuad()
        {
            var doc = new DxfDocument();
            // DXF SOLID Z-order: (0,0), (2,0), (0,3), (2,3) -> area = 6, normal = +Z
            doc.Entities.Add(new DxfSolid {
                V0 = new Vector3d(0, 0, 0),
                V1 = new Vector3d(2, 0, 0),
                V2 = new Vector3d(0, 3, 0),
                V3 = new Vector3d(2, 3, 0),
                IsQuad = true
            });

            DMesh3 m = DxfGeometryConverter.ToMesh(doc);
            Assert.Equal(2, m.TriangleCount);
            Assert.Equal(4, m.VertexCount);
            double area = 0.0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d c = (m.GetVertex(t.b) - m.GetVertex(t.a)).Cross(m.GetVertex(t.c) - m.GetVertex(t.a));
                Assert.True(c.z > 0.0);
                area += 0.5 * c.Length;
            }
            Assert.True(Math.Abs(area - 6.0) < 1e-12);
        }

        [Fact]
        public void NonDefaultExtrusion_ArbitraryAxisAlgorithm_PlacesCircleInTiltedPlane()
        {
            var doc = new DxfDocument();
            doc.Entities.Add(new DxfCircle { Center = Vector3d.Zero, Radius = 2.0, Extrusion = Vector3d.AxisX });

            DxfConvertResult res = DxfGeometryConverter.Convert(doc);
            Assert.True(res.Ok, res.Error);
            PolyLine3d pl = Assert.Single(res.PolyLines3d);
            foreach (Vector3d p in pl.Vertices) {
                Assert.True(Math.Abs(p.x) < 1e-12);
                Assert.True(Math.Abs(p.Length - 2.0) < 1e-12);
            }
        }

        [Fact]
        public void SimilarityAll_RoundTripMesh_IsInvariantAndExactAtPow2Scales()
        {
            DMesh3 baseBox = MakeUnitBox();
            foreach (Similarity sim in Similarity.All()) {
                var transformed = new DMesh3(baseBox, true);
                foreach (int vid in transformed.VertexIndices())
                    transformed.SetVertex(vid, sim.Apply(transformed.GetVertex(vid)));

                string dxf = DxfWriter.WriteToString(BuildFaceDoc(transformed));
                DxfReadResult rr = DxfReader.ReadString(dxf);
                Assert.True(rr.Ok, sim.Name + ": " + rr.Error);
                DMesh3 rt = DxfGeometryConverter.ToMesh(rr.Document);

                Assert.Equal("", MeshRobustRepair.NotCleanReason(rt));
                double expectedVol = Math.Pow(sim.Scale, 3);
                double actualVol = MeshMeasurements.VolumeArea(rt, rt.TriangleIndices(), rt.GetVertex).x;
                double relTol = sim.IsExact ? 1e-14 : Math.Max(1e-9, sim.Resolution(1.0) * 100.0);
                Assert.True(Math.Abs(actualVol - expectedVol) <= expectedVol * relTol,
                    sim.Name + ": vol=" + actualVol + " expected=" + expectedVol);

                if (sim.IsExact) {
                    foreach (int vid in rt.VertexIndices()) {
                        Vector3d v = rt.GetVertex(vid);
                        Vector3d inv = sim.Inverse(v);
                        Assert.True(inv.x == 0.0 || inv.x == 1.0, sim.Name + " x=" + inv.x);
                        Assert.True(inv.y == 0.0 || inv.y == 1.0, sim.Name + " y=" + inv.y);
                        Assert.True(inv.z == 0.0 || inv.z == 1.0, sim.Name + " z=" + inv.z);
                    }
                }
            }
        }

        [Fact]
        public void LocaleIndependence_GermanCommaCulture_ReadsAndWritesDotDecimals()
        {
            CultureInfo prev = CultureInfo.CurrentCulture;
            try {
                CultureInfo.CurrentCulture = new CultureInfo("de-DE");
                var doc = new DxfDocument();
                doc.Entities.Add(new DxfLine(new Vector3d(1.25, 2.5, 3.75), new Vector3d(4.125, 5.625, 6.875)));
                string s = DxfWriter.WriteToString(doc);
                Assert.DoesNotContain(",", s);
                DxfReadResult rr = DxfReader.ReadString(s);
                Assert.True(rr.Ok, rr.Error);
                var line = Assert.IsType<DxfLine>(Assert.Single(rr.Document.Entities));
                Assert.Equal(new Vector3d(1.25, 2.5, 3.75), line.Start);
                Assert.Equal(new Vector3d(4.125, 5.625, 6.875), line.End);
            } finally {
                CultureInfo.CurrentCulture = prev;
            }
        }

        [Fact]
        public void PolygonNesting_InscribedDiamondHoleTouchingOuterAabb_NestsCorrectly()
        {
            var doc = new DxfDocument();
            doc.Entities.Add(MakeRectLw(0, 0, 10, 10, clockwise: false));
            var diamond = new DxfLwPolyline { IsClosed = true };
            diamond.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(5, 0)));
            diamond.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(10, 5)));
            diamond.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(5, 10)));
            diamond.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 5)));
            doc.Entities.Add(diamond);

            DxfConvertResult res = DxfGeometryConverter.Convert(doc);
            Assert.True(res.Ok, res.Error);
            GeneralPolygon2d gp = Assert.Single(res.Polygons);
            Assert.Single(gp.Holes);
            Assert.True(Math.Abs(gp.Area - 50.0) < 1e-12);
        }

        [Fact]
        public void PolygonNesting_ExtremePow2Scales_PreservesNestingAndWinding()
        {
            foreach (int exp in new[] { 540, -540 }) {
                double s = Math.Pow(2.0, exp);
                var doc = new DxfDocument();
                // Outer 20s x 20s (given CW -> CCW), hole 12s x 12s (given CCW -> CW), island 4s x 4s (given CW -> CCW).
                doc.Entities.Add(MakeRectLw(0, 0, 20 * s, 20 * s, clockwise: true));
                doc.Entities.Add(MakeRectLw(4 * s, 4 * s, 16 * s, 16 * s, clockwise: false));
                doc.Entities.Add(MakeRectLw(8 * s, 8 * s, 12 * s, 12 * s, clockwise: true));

                DxfConvertResult res = DxfGeometryConverter.Convert(doc);
                Assert.True(res.Ok, "exp=" + exp + ": " + res.Error);
                Assert.Equal(2, res.Polygons.Count);

                GeneralPolygon2d withHole = res.Polygons[0].Holes.Count == 1 ? res.Polygons[0] : res.Polygons[1];
                Assert.Single(withHole.Holes);
                Assert.True(withHole.Outer.VertexCount == 4);
                Assert.True(withHole.Holes[0].VertexCount == 4);
                // Verify windings via scaled signed area (unscaled Polygon2d.IsClockwise overflows/underflows at 2^+-540).
                Assert.True(CadInternalMath.TryComputeScaledSignedArea2d(withHole.Outer.Vertices, out double outerM, out _));
                Assert.True(CadInternalMath.TryComputeScaledSignedArea2d(withHole.Holes[0].Vertices, out double holeM, out _));
                Assert.True(outerM > 0.0, "exp=" + exp + ": outer must be CCW");
                Assert.True(holeM < 0.0, "exp=" + exp + ": hole must be CW");
            }
        }

        [Fact]
        public void BulgeArc_ExtremeScalesHugeBulgeAndOverflowChord_PreservesEndpointAndPrecision()
        {
            foreach (int exp in new[] { 540, -540 }) {
                double s = Math.Pow(2.0, exp);
                var doc = new DxfDocument();
                var lw = new DxfLwPolyline { IsClosed = false };
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0), bulge: 1.0));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(2 * s, 0)));
                doc.Entities.Add(lw);

                DxfConvertResult res = DxfGeometryConverter.Convert(doc);
                Assert.True(res.Ok, res.Error);
                PolyLine2d pl = Assert.Single(res.PolyLines2d);
                Assert.True(pl.VertexCount >= 3);
                Assert.Equal(new Vector2d(2 * s, 0), pl[pl.VertexCount - 1]);
                double minY = double.PositiveInfinity;
                foreach (Vector2d p in pl.Vertices) {
                    Assert.True(p.IsFinite);
                    minY = Math.Min(minY, p.y);
                }
                Assert.True(minY < -0.99 * s, "exp=" + exp + ": semicircle dipped to " + minY);
            }

            // Huge |bulge| stays finite and preserves exact endpoint.
            var hugeBulgeDoc = new DxfDocument();
            var hb = new DxfLwPolyline { IsClosed = false };
            hb.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0), bulge: 1e10));
            hb.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(2, 0)));
            hugeBulgeDoc.Entities.Add(hb);
            DxfConvertResult hbRes = DxfGeometryConverter.Convert(hugeBulgeDoc);
            Assert.True(hbRes.Ok, hbRes.Error);
            PolyLine2d hbPl = Assert.Single(hbRes.PolyLines2d);
            Assert.Equal(new Vector2d(2, 0), hbPl[hbPl.VertexCount - 1]);
            foreach (Vector2d p in hbPl.Vertices)
                Assert.True(p.IsFinite);

            // Chord difference overflowing double (-1e308 to +1e308) falls back cleanly without dropping p1.
            var ovfDoc = new DxfDocument();
            var ovf = new DxfLwPolyline { IsClosed = false };
            ovf.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(-1e308, 0), bulge: 1.0));
            ovf.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(1e308, 0)));
            ovfDoc.Entities.Add(ovf);
            DxfConvertResult ovfRes = DxfGeometryConverter.Convert(ovfDoc);
            Assert.True(ovfRes.Ok, ovfRes.Error);
            PolyLine2d ovfPl = Assert.Single(ovfRes.PolyLines2d);
            Assert.Equal(new Vector2d(1e308, 0), ovfPl[ovfPl.VertexCount - 1]);
        }

        [Fact]
        public void Spline_NanKnot0NegativeWeightSkipped_HugeWeightScaled_AndClosedFlagClosed()
        {
            // Knots[0] = NaN must be skipped with warning.
            var nanKnot = new DxfDocument();
            var s1 = new DxfSpline { Degree = 2 };
            s1.Knots.AddRange(new[] { double.NaN, 0.0, 0.0, 1.0, 1.0, 1.0 });
            s1.ControlPoints.AddRange(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(2, 0, 0) });
            nanKnot.Entities.Add(s1);
            DxfConvertResult r1 = DxfGeometryConverter.Convert(nanKnot);
            Assert.True(r1.Ok);
            Assert.Empty(r1.PolyLines3d);
            Assert.NotEmpty(r1.Warnings);

            // Negative weight must be skipped with warning.
            var negW = new DxfDocument();
            var s2 = new DxfSpline { Degree = 2, Flags = 4 };
            s2.Knots.AddRange(new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
            s2.ControlPoints.AddRange(new[] { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) });
            s2.Weights.AddRange(new[] { 1.0, -0.5, 1.0 });
            negW.Entities.Add(s2);
            DxfConvertResult r2 = DxfGeometryConverter.Convert(negW);
            Assert.True(r2.Ok);
            Assert.Empty(r2.PolyLines3d);
            Assert.NotEmpty(r2.Warnings);

            // Huge weights (1e305) must scale safely and still trace the unit quarter circle.
            var bigW = new DxfDocument();
            var s3 = new DxfSpline { Degree = 2, Flags = 4 };
            s3.Knots.AddRange(new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
            s3.ControlPoints.AddRange(new[] { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) });
            s3.Weights.AddRange(new[] { 1e305, 1e305 * MathUtil.SqrtTwoInv, 1e305 });
            bigW.Entities.Add(s3);
            DxfConvertResult r3 = DxfGeometryConverter.Convert(bigW, new DxfConvertOptions { SplineSamplesPerSpan = 16 });
            Assert.True(r3.Ok, r3.Error);
            PolyLine3d pl3 = Assert.Single(r3.PolyLines3d);
            foreach (Vector3d p in pl3.Vertices) {
                Assert.True(p.IsFinite);
                Assert.True(Math.Abs(p.Length - 1.0) < 1e-12);
            }

            // Closed spline whose evaluated end != start must close polyline explicitly.
            var closedDoc = new DxfDocument();
            var s4 = new DxfSpline { Degree = 2, Flags = 1 };
            s4.Knots.AddRange(new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
            s4.ControlPoints.AddRange(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 2, 0), new Vector3d(3, 0, 0) });
            closedDoc.Entities.Add(s4);
            DxfConvertResult r4 = DxfGeometryConverter.Convert(closedDoc, new DxfConvertOptions { SplineSamplesPerSpan = 4 });
            Assert.True(r4.Ok, r4.Error);
            PolyLine3d pl4 = Assert.Single(r4.PolyLines3d);
            Assert.Equal(pl4[0], pl4[pl4.VertexCount - 1]);
        }

        [Fact]
        public void TinyMirrorInsert_CollinearEllipse_NegativeEllipseSweep_LayerDedup_AndBomString()
        {
            // Tiny mirror scale (-1e-110, 1e-110, 1e-110) must still flip winding so normal stays +Z.
            var tinyMirror = new DxfDocument();
            var blk = new DxfBlock("T");
            blk.Entities.Add(new Dxf3DFace {
                V0 = new Vector3d(0, 0, 0),
                V1 = new Vector3d(1, 0, 0),
                V2 = new Vector3d(0, 1, 0),
                V3 = new Vector3d(0, 1, 0)
            });
            tinyMirror.Blocks["T"] = blk;
            tinyMirror.Entities.Add(new DxfInsert { BlockName = "T", Scale = new Vector3d(-1e-110, 1e-110, 1e-110) });
            DxfConvertResult tmRes = DxfGeometryConverter.Convert(tinyMirror);
            Assert.True(tmRes.Ok, tmRes.Error);
            Index3i tri = tmRes.Mesh.GetTriangle(0);
            Vector3d a = tmRes.Mesh.GetVertex(tri.a) * Math.Pow(2, 366);
            Vector3d b = tmRes.Mesh.GetVertex(tri.b) * Math.Pow(2, 366);
            Vector3d c = tmRes.Mesh.GetVertex(tri.c) * Math.Pow(2, 366);
            Assert.True((b - a).Cross(c - a).z > 0.0);

            // Collinear ellipse normal & major axis skipped cleanly with warning.
            var colEl = new DxfDocument();
            colEl.Entities.Add(new DxfEllipse {
                Center = Vector3d.Zero,
                MajorAxisEndpoint = new Vector3d(1, 2, 3),
                Extrusion = new Vector3d(3, 6, 9),
                MinorToMajorRatio = 0.5
            });
            DxfConvertResult ceRes = DxfGeometryConverter.Convert(colEl);
            Assert.True(ceRes.Ok);
            Assert.Empty(ceRes.PolyLines3d);
            Assert.NotEmpty(ceRes.Warnings);

            // Negative ellipse sweep (0 to -3*PI) wraps to +PI (open half-ellipse).
            var negEl = new DxfDocument();
            negEl.Entities.Add(new DxfEllipse {
                Center = Vector3d.Zero,
                MajorAxisEndpoint = new Vector3d(2, 0, 0),
                MinorToMajorRatio = 0.5,
                StartParameter = 0.0,
                EndParameter = -3.0 * Math.PI
            });
            DxfConvertResult neRes = DxfGeometryConverter.Convert(negEl);
            Assert.True(neRes.Ok);
            Assert.Empty(neRes.Polygons);
            PolyLine2d nePl = Assert.Single(neRes.PolyLines2d);
            Assert.True((nePl[nePl.VertexCount - 1] - new Vector2d(-2, 0)).Length < 1e-12);

            // Duplicate case-insensitive layers deduplicated on write.
            var dupLayerDoc = new DxfDocument();
            dupLayerDoc.Layers.Add(new DxfLayer("WALLS") { ColorIndex = 1 });
            dupLayerDoc.Layers.Add(new DxfLayer("walls") { ColorIndex = 2 });
            string dupText = DxfWriter.WriteToString(dupLayerDoc);
            DxfReadResult dupRead = DxfReader.ReadString(dupText);
            Assert.True(dupRead.Ok, dupRead.Error);
            int wallCount = 0;
            foreach (DxfLayer l in dupRead.Document.Layers) {
                if (string.Equals(l.Name, "WALLS", StringComparison.OrdinalIgnoreCase)) ++wallCount;
            }
            Assert.Equal(1, wallCount);

            // Leading UTF-8 BOM stripped in ReadString.
            DxfReadResult bomRead = DxfReader.ReadString("\uFEFF" + dupText);
            Assert.True(bomRead.Ok, bomRead.Error);
        }

        [Fact]
        public void DxfWriter_EmitsValidR12TextStructureTablesPolylinesAndWarnings()
        {
            var doc = new DxfDocument();
            doc.Header.AcadVersion = "AC1015";
            doc.Layers.Add(new DxfLayer("WALLS") { ColorIndex = 1, LineType = "DASHED" });

            var blk = new DxfBlock("BLK1") { BasePoint = new Vector3d(1, 2, 0) };
            blk.Entities.Add(new DxfLine(new Vector3d(1, 2, 0), new Vector3d(3, 2, 0), "BLK_AUTO_LAYER") { LineType = "CENTER" });
            doc.Blocks["BLK1"] = blk;

            var lw = new DxfLwPolyline { Layer = "WALLS", IsClosed = true, Elevation = 2.5, Handle = "ABC" };
            lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0), bulge: 0.0, startWidth: 0.25, endWidth: 0.5));
            lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(4, 0), bulge: 1.0));
            lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(4, 4), bulge: 0.0));
            doc.Entities.Add(lw);

            var pl3d = new DxfPolyline { Layer = "AUTO_ENTITY_LAYER", Is3D = true, IsClosed = true };
            pl3d.Vertices.Add(new Vector3d(0, 0, 0));
            pl3d.Vertices.Add(new Vector3d(1, 0, 1));
            pl3d.Vertices.Add(new Vector3d(0, 1, 2));
            doc.Entities.Add(pl3d);

            doc.Entities.Add(new DxfEllipse {
                Center = Vector3d.Zero,
                MajorAxisEndpoint = new Vector3d(3, 0, 0),
                MinorToMajorRatio = 0.5,
                StartParameter = 0.0,
                EndParameter = MathUtil.TwoPI
            });

            var spline = new DxfSpline { Degree = 2, Flags = 4 };
            spline.Knots.AddRange(new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
            spline.ControlPoints.AddRange(new[] { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) });
            spline.Weights.AddRange(new[] { 1.0, MathUtil.SqrtTwoInv, 1.0 });
            doc.Entities.Add(spline);

            doc.Entities.Add(new DxfInsert { BlockName = "BLK1", Position = new Vector3d(5, 0, 0) });

            DxfWriteResult wr;
            string text;
            using (var ms = new MemoryStream()) {
                wr = DxfWriter.Write(ms, doc);
                Assert.True(wr.Ok, wr.Error);
                text = Encoding.UTF8.GetString(ms.ToArray());
            }

            Assert.Contains(wr.Warnings, w => w.Contains("AC1015") && w.Contains("AC1009"));
            Assert.Contains(wr.Warnings, w => w.Contains("ELLIPSE"));
            Assert.Contains(wr.Warnings, w => w.Contains("SPLINE"));

            List<(int code, string val)> pairs = ParseRawPairs(text);
            Assert.DoesNotContain(pairs, p => p.code == 5); // R12 omits handles when $HANDLING is disabled
            Assert.DoesNotContain(pairs, p => p.code == 0 && (p.val == "LWPOLYLINE" || p.val == "ELLIPSE" || p.val == "SPLINE"));
            Assert.Equal((0, "EOF"), pairs[pairs.Count - 1]);

            // Sections in canonical R12 order: HEADER, TABLES, BLOCKS, ENTITIES.
            var sections = new List<string>();
            for (int i = 0; i + 1 < pairs.Count; ++i) {
                if (pairs[i].code == 0 && pairs[i].val == "SECTION") {
                    Assert.Equal(2, pairs[i + 1].code);
                    sections.Add(pairs[i + 1].val);
                }
            }
            Assert.Equal(new[] { "HEADER", "TABLES", "BLOCKS", "ENTITIES" }, sections.ToArray());

            // HEADER variables.
            Assert.Contains((9, "$ACADVER"), pairs);
            int verIdx = pairs.FindIndex(p => p.code == 9 && p.val == "$ACADVER");
            Assert.Equal((1, "AC1009"), pairs[verIdx + 1]);
            Assert.Contains((9, "$INSBASE"), pairs);

            // TABLES contains LTYPE, LAYER, STYLE with auto-declared entity/block layers & linetypes.
            Assert.Contains((2, "LTYPE"), pairs);
            Assert.Contains((2, "CONTINUOUS"), pairs);
            Assert.Contains((2, "DASHED"), pairs);
            Assert.Contains((2, "CENTER"), pairs);
            Assert.Contains((2, "LAYER"), pairs);
            Assert.Contains((2, "0"), pairs);
            Assert.Contains((2, "WALLS"), pairs);
            Assert.Contains((2, "AUTO_ENTITY_LAYER"), pairs);
            Assert.Contains((2, "BLK_AUTO_LAYER"), pairs);
            Assert.Contains((2, "STYLE"), pairs);
            Assert.Contains((2, "STANDARD"), pairs);

            // First entity is lowered LWPOLYLINE -> POLYLINE (66=1, 70=1) + VERTEX (widths + bulge 42=1) + SEQEND.
            int entStart = pairs.FindIndex(p => p.code == 2 && p.val == "ENTITIES");
            Assert.Equal((0, "POLYLINE"), pairs[entStart + 1]);
            int seqEnd = pairs.FindIndex(entStart + 1, p => p.code == 0 && p.val == "SEQEND");
            List<(int code, string val)> lwPairs = pairs.GetRange(entStart + 1, seqEnd - entStart);
            Assert.Contains((66, "1"), lwPairs);
            Assert.Contains((70, "1"), lwPairs);
            Assert.Contains((30, "2.5"), lwPairs);
            Assert.Contains((40, "0.25"), lwPairs);
            Assert.Contains((41, "0.5"), lwPairs);
            Assert.Contains((42, "1"), lwPairs);
            Assert.Equal(3, lwPairs.FindAll(p => p.code == 0 && p.val == "VERTEX").Count);
            Assert.Equal((8, "WALLS"), pairs[seqEnd + 1]);

            // BLOCKS section contains BLOCK BLK1 and matching ENDBLK.
            int blocksStart = pairs.FindIndex(p => p.code == 2 && p.val == "BLOCKS");
            int blocksEnd = pairs.FindIndex(blocksStart, p => p.code == 0 && p.val == "ENDSEC");
            List<(int code, string val)> blockPairs = pairs.GetRange(blocksStart, blocksEnd - blocksStart + 1);
            Assert.Contains((0, "BLOCK"), blockPairs);
            Assert.Contains((2, "BLK1"), blockPairs);
            Assert.Contains((0, "ENDBLK"), blockPairs);

            // Second entity is closed 3D POLYLINE (70=9) with VERTEX 70=32.
            int pl3Start = seqEnd + 2;
            Assert.Equal((0, "POLYLINE"), pairs[pl3Start]);
            int pl3End = pairs.FindIndex(pl3Start, p => p.code == 0 && p.val == "SEQEND");
            List<(int code, string val)> pl3Pairs = pairs.GetRange(pl3Start, pl3End - pl3Start + 1);
            Assert.Contains((70, "9"), pl3Pairs);
            Assert.Equal(3, pl3Pairs.FindAll(p => p.code == 70 && p.val == "32").Count);

            // Third entity is closed ELLIPSE lowered to 3D POLYLINE (70=9) with no duplicate closing vertex.
            int elStart = pl3End + 2;
            Assert.Equal((0, "POLYLINE"), pairs[elStart]);
            int elEnd = pairs.FindIndex(elStart, p => p.code == 0 && p.val == "SEQEND");
            List<(int code, string val)> elPairs = pairs.GetRange(elStart, elEnd - elStart + 1);
            Assert.Contains((70, "9"), elPairs);
            Assert.Contains((70, "32"), elPairs);
            int firstV = elPairs.FindIndex(p => p.code == 0 && p.val == "VERTEX");
            int lastV = elPairs.FindLastIndex(p => p.code == 0 && p.val == "VERTEX");
            Assert.NotEqual(elPairs[firstV + 2], elPairs[lastV + 2]); // distinct X or Y from vertex 0

            // Fourth entity is open SPLINE lowered to 3D POLYLINE (70=8) with VERTEX 70=32 and SEQEND.
            int spStart = elEnd + 2;
            Assert.Equal((0, "POLYLINE"), pairs[spStart]);
            int spEnd = pairs.FindIndex(spStart, p => p.code == 0 && p.val == "SEQEND");
            List<(int code, string val)> spPairs = pairs.GetRange(spStart, spEnd - spStart + 1);
            Assert.Contains((70, "8"), spPairs);
            Assert.Contains((70, "32"), spPairs);
            Assert.True(spPairs.FindAll(p => p.code == 0 && p.val == "VERTEX").Count >= 2);
            Assert.Equal((0, "SEQEND"), spPairs[spPairs.Count - 1]);

            // Fifth entity is INSERT referencing BLK1.
            int insStart = spEnd + 2;
            Assert.Equal((0, "INSERT"), pairs[insStart]);
            int insEnd = pairs.FindIndex(insStart + 1, p => p.code == 0);
            List<(int code, string val)> insPairs = pairs.GetRange(insStart, insEnd - insStart);
            Assert.Contains((2, "BLK1"), insPairs);

            // WriteMesh emits 3DFACEs and records a warning naming MESH.
            using (var ms = new MemoryStream()) {
                DxfWriteResult mwr = DxfWriter.WriteMesh(ms, MakeUnitBox());
                Assert.True(mwr.Ok, mwr.Error);
                Assert.Contains(mwr.Warnings, w => w.Contains("MESH") && w.Contains("3DFACE"));
                string mText = Encoding.UTF8.GetString(ms.ToArray());
                List<(int code, string val)> mPairs = ParseRawPairs(mText);
                Assert.Equal(12, mPairs.FindAll(p => p.code == 0 && p.val == "3DFACE").Count);
            }
        }

        [Fact]
        public void InsertMixedExponentMirror_AndDxfWriterValidationWarnings()
        {
            // B3: Scale = (-1e100, 1e-100, 1e-100) on pre-scaled triangle yields finite (0,0,0), (-1,0,0), (0,1,0) flipped to +Z.
            var doc = new DxfDocument();
            var blk = new DxfBlock("EXTREME");
            blk.Entities.Add(new Dxf3DFace {
                V0 = new Vector3d(0, 0, 0),
                V1 = new Vector3d(1e-100, 0, 0),
                V2 = new Vector3d(0, 1e100, 0),
                V3 = new Vector3d(0, 1e100, 0),
                IsQuad = false
            });
            doc.Blocks["EXTREME"] = blk;
            doc.Entities.Add(new DxfInsert { BlockName = "EXTREME", Scale = new Vector3d(-1e100, 1e-100, 1e-100) });

            DxfConvertResult res = DxfGeometryConverter.Convert(doc);
            Assert.True(res.Ok, res.Error);
            Assert.Equal(1, res.Mesh.TriangleCount);
            Index3i t = res.Mesh.GetTriangle(0);
            Vector3d n = (res.Mesh.GetVertex(t.b) - res.Mesh.GetVertex(t.a)).Cross(res.Mesh.GetVertex(t.c) - res.Mesh.GetVertex(t.a));
            Assert.True(n.z > 0.5, "Expected flipped +Z normal near +1, got " + n.z);

            // N4: Empty DxfInsert.BlockName is rejected.
            var emptyIns = new DxfDocument();
            emptyIns.Entities.Add(new DxfInsert { BlockName = "" });
            using (var ms = new MemoryStream())
                Assert.Equal(DxfStatus.InvalidFormat, DxfWriter.Write(ms, emptyIns).Status);

            // N4: Stripping polyface/polygon mesh flag bits (16|64) emits a warning.
            var flagDoc = new DxfDocument();
            var flagPl = new DxfPolyline { Flags = 64 | 16, Is3D = false };
            flagPl.Vertices.Add(new Vector3d(0, 0, 0));
            flagPl.Vertices.Add(new Vector3d(1, 0, 0));
            flagDoc.Entities.Add(flagPl);
            using (var ms = new MemoryStream()) {
                DxfWriteResult fwr = DxfWriter.Write(ms, flagDoc);
                Assert.True(fwr.Ok, fwr.Error);
                Assert.Contains(fwr.Warnings, w => w.Contains("16|64"));
            }

            // N4: Non-finite z on a 2D polyline vertex is rejected even though 2D output writes Elevation.
            var badZDoc = new DxfDocument();
            var badZPl = new DxfPolyline { Is3D = false, Elevation = 1.0 };
            badZPl.Vertices.Add(new Vector3d(0, 0, double.NaN));
            badZDoc.Entities.Add(badZPl);
            using (var ms = new MemoryStream())
                Assert.Equal(DxfStatus.NonFiniteValue, DxfWriter.Write(ms, badZDoc).Status);
        }

        [Fact]
        public void DxfReader_BinaryDxf_R12AndR13Plus_ReadsEntitiesBlocksAndWarnings()
        {
            foreach (bool isR13 in new[] { false, true }) {
                byte[] bin = BuildSyntheticBinaryDxf(isR13);
                DxfReadResult rr;
                using (var ms = new MemoryStream(bin)) {
                    rr = DxfReader.Read(ms);
                    Assert.True(ms.CanRead);
                }

                Assert.True(rr.Ok, "isR13=" + isR13 + ": " + rr.Error);
                Assert.NotNull(rr.Document);
                Assert.Equal(isR13 ? "AC1015" : "AC1009", rr.Document.Header.AcadVersion);
                Assert.Contains(rr.Document.Layers, l => l.Name == "WALLS" && l.ColorIndex == 3);
                Assert.True(rr.Document.Blocks.ContainsKey("MYBLK"));
                Assert.Contains(rr.Warnings, w => w.Contains("TEXT"));

                Assert.Equal(5, rr.Document.Entities.Count);
                var line = Assert.IsType<DxfLine>(rr.Document.Entities[0]);
                Assert.Equal(new Vector3d(1.25, -2.5, 3.75), line.Start);
                Assert.Equal(new Vector3d(4.5, 5.25, 0.0), line.End);

                var lw = Assert.IsType<DxfLwPolyline>(rr.Document.Entities[1]);
                Assert.True(lw.IsClosed);
                Assert.Equal(2, lw.Vertices.Count);
                Assert.Equal(0.5, lw.Vertices[0].Bulge);

                var circle = Assert.IsType<DxfCircle>(rr.Document.Entities[2]);
                Assert.Equal(new Vector3d(2.0, 3.0, 0.0), circle.Center);
                Assert.Equal(1.5, circle.Radius);

                var face = Assert.IsType<Dxf3DFace>(rr.Document.Entities[3]);
                Assert.False(face.IsQuad);
                Assert.Equal(new Vector3d(0, 0, 1), face.V2);

                var ins = Assert.IsType<DxfInsert>(rr.Document.Entities[4]);
                Assert.Equal("MYBLK", ins.BlockName);
                Assert.Equal(new Vector3d(10, 0, 0), ins.Position);

                DxfConvertResult conv = DxfGeometryConverter.Convert(rr.Document);
                Assert.True(conv.Ok, conv.Error);
                Assert.Equal(1, conv.Mesh.TriangleCount);
                Assert.Equal(4, conv.PolyLines3d.Count); // LINE + LWPOLYLINE + CIRCLE + expanded INSERT LINE
            }
        }

        [Fact]
        public void DxfReader_PolyfaceAndPolygonMeshPolylines_SkippedWithExplicitWarning()
        {
            string dxf =
                "0\nSECTION\n2\nENTITIES\n" +
                "0\nPOLYLINE\n8\n0\n66\n1\n70\n64\n" +
                "0\nVERTEX\n8\n0\n10\n0\n20\n0\n30\n0\n70\n192\n" +
                "0\nVERTEX\n8\n0\n10\n1\n20\n0\n30\n0\n70\n192\n" +
                "0\nVERTEX\n8\n0\n10\n0\n20\n1\n30\n0\n70\n192\n" +
                "0\nVERTEX\n8\n0\n10\n0\n20\n0\n30\n0\n70\n128\n71\n1\n72\n2\n73\n3\n" +
                "0\nSEQEND\n8\n0\n" +
                "0\nPOLYLINE\n8\n0\n66\n1\n70\n16\n" +
                "0\nVERTEX\n8\n0\n10\n0\n20\n0\n30\n0\n70\n64\n" +
                "0\nSEQEND\n8\n0\n" +
                "0\nENDSEC\n0\nEOF\n";

            DxfReadResult rr = DxfReader.ReadString(dxf);
            Assert.True(rr.Ok, rr.Error);
            Assert.Empty(rr.Document.Entities);
            Assert.Contains(rr.Warnings, w => w.Contains("POLYLINE (polyface mesh)"));
            Assert.Contains(rr.Warnings, w => w.Contains("POLYLINE (polygon mesh)"));
        }

        private static List<(int code, string val)> ParseRawPairs(string dxfText)
        {
            string[] lines = dxfText.Split(new[] { '\n' }, StringSplitOptions.None);
            int len = lines.Length;
            if (len > 0 && lines[len - 1].Length == 0) --len;
            Assert.True(len % 2 == 0, "DXF output must contain an even number of lines.");
            var pairs = new List<(int, string)>(len / 2);
            for (int i = 0; i < len; i += 2)
                pairs.Add((int.Parse(lines[i].Trim(), CultureInfo.InvariantCulture), lines[i + 1]));
            return pairs;
        }

        private static byte[] BuildSyntheticBinaryDxf(bool isR13)
        {
            using (var ms = new MemoryStream()) {
                byte[] magic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0");
                ms.Write(magic, 0, magic.Length);

                Action<int> writeCode = code => {
                    if (isR13) {
                        ms.WriteByte((byte)(code & 0xFF));
                        ms.WriteByte((byte)((code >> 8) & 0xFF));
                    } else if (code >= 0 && code < 255) {
                        ms.WriteByte((byte)code);
                    } else {
                        ms.WriteByte(0xFF);
                        ms.WriteByte((byte)(code & 0xFF));
                        ms.WriteByte((byte)((code >> 8) & 0xFF));
                    }
                };
                Action<int, string> ws = (code, s) => {
                    writeCode(code);
                    byte[] b = Encoding.UTF8.GetBytes(s);
                    ms.Write(b, 0, b.Length);
                    ms.WriteByte(0);
                };
                Action<int, double> wd = (code, d) => {
                    writeCode(code);
                    byte[] b = BitConverter.GetBytes(d);
                    ms.Write(b, 0, b.Length);
                };
                Action<int, short> wh = (code, v) => {
                    writeCode(code);
                    ms.WriteByte((byte)(v & 0xFF));
                    ms.WriteByte((byte)((v >> 8) & 0xFF));
                };
                Action<int, int> wi = (code, v) => {
                    writeCode(code);
                    ms.WriteByte((byte)(v & 0xFF));
                    ms.WriteByte((byte)((v >> 8) & 0xFF));
                    ms.WriteByte((byte)((v >> 16) & 0xFF));
                    ms.WriteByte((byte)((v >> 24) & 0xFF));
                };
                Action<int, long> wl = (code, v) => {
                    writeCode(code);
                    for (int shift = 0; shift < 64; shift += 8)
                        ms.WriteByte((byte)((v >> shift) & 0xFF));
                };

                ws(999, "synthetic binary DXF comment");
                ws(0, "SECTION"); ws(2, "HEADER");
                ws(9, "$ACADVER"); ws(1, isR13 ? "AC1015" : "AC1009");
                if (isR13) {
                    // Exercise R13+ 2-byte group codes including 160 (int64), 280 (int16), 290 (bool byte), 310 & 1004 (binary chunks).
                    wl(160, 0x0102030405060708L);
                    writeCode(290); ms.WriteByte(1);
                    writeCode(310); ms.WriteByte(3); ms.WriteByte(0xAA); ms.WriteByte(0xBB); ms.WriteByte(0xCC);
                    writeCode(1004); ms.WriteByte(2); ms.WriteByte(0xDE); ms.WriteByte(0xAD);
                    wh(280, 0);
                } else {
                    // Exercise pre-R13 0xFF escape for extended codes >= 255.
                    wh(280, 0);
                    writeCode(290); ms.WriteByte(1);
                    writeCode(1004); ms.WriteByte(2); ms.WriteByte(0xDE); ms.WriteByte(0xAD);
                }
                ws(0, "ENDSEC");

                ws(0, "SECTION"); ws(2, "TABLES");
                ws(0, "TABLE"); ws(2, "LAYER"); wh(70, 1);
                ws(0, "LAYER"); ws(2, "WALLS"); wh(70, 0); wh(62, 3); ws(6, "CONTINUOUS");
                ws(0, "ENDTAB"); ws(0, "ENDSEC");

                ws(0, "SECTION"); ws(2, "BLOCKS");
                ws(0, "BLOCK"); ws(8, "0"); ws(2, "MYBLK"); wh(70, 0); wd(10, 0); wd(20, 0); wd(30, 0);
                ws(0, "LINE"); ws(8, "WALLS"); wd(10, 0); wd(20, 0); wd(30, 0); wd(11, 2); wd(21, 0); wd(31, 0);
                ws(0, "ENDBLK"); ws(8, "0");
                ws(0, "ENDSEC");

                ws(0, "SECTION"); ws(2, "ENTITIES");
                ws(0, "LINE"); ws(8, "WALLS"); wd(10, 1.25); wd(20, -2.5); wd(30, 3.75); wd(11, 4.5); wd(21, 5.25); wd(31, 0.0);
                ws(0, "LWPOLYLINE"); ws(8, "0"); wi(90, 2); wh(70, 1); wd(10, 0); wd(20, 0); wd(42, 0.5); wd(10, 2); wd(20, 0);
                ws(0, "CIRCLE"); ws(8, "0"); wd(10, 2.0); wd(20, 3.0); wd(30, 0.0); wd(40, 1.5);
                ws(0, "3DFACE"); ws(8, "0");
                wd(10, 0); wd(20, 0); wd(30, 0);
                wd(11, 1); wd(21, 0); wd(31, 0);
                wd(12, 0); wd(22, 0); wd(32, 1);
                wd(13, 0); wd(23, 0); wd(33, 1);
                ws(0, "INSERT"); ws(8, "0"); ws(2, "MYBLK"); wd(10, 10); wd(20, 0); wd(30, 0);
                ws(0, "TEXT"); ws(8, "0"); ws(1, "skipped"); wd(10, 0); wd(20, 0); wd(30, 0);
                ws(0, "ENDSEC");
                ws(0, "EOF");
                return ms.ToArray();
            }
        }

        private static DxfLwPolyline MakeRectLw(double x0, double y0, double x1, double y1, bool clockwise)
        {
            var lw = new DxfLwPolyline { IsClosed = true };
            if (clockwise) {
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x0, y0)));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x0, y1)));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x1, y1)));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x1, y0)));
            } else {
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x0, y0)));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x1, y0)));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x1, y1)));
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(x0, y1)));
            }
            return lw;
        }

        private static DxfDocument BuildFaceDoc(DMesh3 mesh)
        {
            var doc = new DxfDocument();
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d v0 = mesh.GetVertex(t.a);
                Vector3d v1 = mesh.GetVertex(t.b);
                Vector3d v2 = mesh.GetVertex(t.c);
                doc.Entities.Add(new Dxf3DFace { V0 = v0, V1 = v1, V2 = v2, V3 = v2, IsQuad = false });
            }
            return doc;
        }

        private static DMesh3 MakeUnitBox()
        {
            var m = new DMesh3(false, false, false, false);
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(1, 1, 0));
            m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendVertex(new Vector3d(1, 0, 1));
            m.AppendVertex(new Vector3d(1, 1, 1));
            m.AppendVertex(new Vector3d(0, 1, 1));
            int[,] tris = {
                {0,3,2}, {0,2,1}, // bottom
                {4,5,6}, {4,6,7}, // top
                {0,1,5}, {0,5,4}, // front
                {3,7,6}, {3,6,2}, // back
                {0,4,7}, {0,7,3}, // left
                {1,2,6}, {1,6,5}  // right
            };
            for (int i = 0; i < 12; ++i)
                m.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
            return m;
        }
    }
}
