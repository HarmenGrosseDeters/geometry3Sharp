using System;
using System.IO;
using System.Text;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.CadIO.Tests
{
    public class CadIOAdversarialTests
    {
        private const string IfcHeader =
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n";
        private const string IfcFooter =
            "ENDSEC;\nEND-ISO-10303-21;\n";

        [Fact]
        public void Dxf_CyclicBlockReferences_ReturnsCyclicStatus()
        {
            var selfCycle = new DxfDocument();
            var bA = new DxfBlock("A");
            bA.Entities.Add(new DxfInsert { BlockName = "A" });
            selfCycle.Blocks["A"] = bA;
            selfCycle.Entities.Add(new DxfInsert { BlockName = "A" });

            Assert.Equal(DxfConvertStatus.CyclicBlockReference, DxfGeometryConverter.Convert(selfCycle).Status);

            var mutual = new DxfDocument();
            var m1 = new DxfBlock("B1");
            var m2 = new DxfBlock("B2");
            m1.Entities.Add(new DxfInsert { BlockName = "B2" });
            m2.Entities.Add(new DxfInsert { BlockName = "B1" });
            mutual.Blocks["B1"] = m1;
            mutual.Blocks["B2"] = m2;
            mutual.Entities.Add(new DxfInsert { BlockName = "B1" });

            Assert.Equal(DxfConvertStatus.CyclicBlockReference, DxfGeometryConverter.Convert(mutual).Status);
        }

        [Fact]
        public void Dxf_DagReuse_SucceedsAndRespectsDepthAndExpansionCaps()
        {
            var dag = new DxfDocument();
            var leaf = new DxfBlock("LEAF");
            leaf.Entities.Add(new DxfLine(Vector3d.Zero, Vector3d.AxisX));
            dag.Blocks["LEAF"] = leaf;
            // Same block inserted twice as siblings is a valid DAG, not a cycle.
            dag.Entities.Add(new DxfInsert { BlockName = "LEAF", Position = Vector3d.Zero });
            dag.Entities.Add(new DxfInsert { BlockName = "LEAF", Position = Vector3d.AxisY });

            DxfConvertResult okRes = DxfGeometryConverter.Convert(dag, new DxfConvertOptions { MaxBlockNestingDepth = 1 });
            Assert.True(okRes.Ok, okRes.Error);
            Assert.Equal(2, okRes.PolyLines3d.Count);

            // Just past depth cap (depth 0 -> LEAF needs depth < 0 -> fails)
            DxfConvertResult depthFail = DxfGeometryConverter.Convert(dag, new DxfConvertOptions { MaxBlockNestingDepth = 0 });
            Assert.Equal(DxfConvertStatus.BlockDepthExceeded, depthFail.Status);

            // Exponential "billion laughs" DAG must hit MaxExpandedEntities.
            var bomb = new DxfDocument();
            var prev = new DxfBlock("L0");
            prev.Entities.Add(new DxfLine(Vector3d.Zero, Vector3d.AxisX));
            bomb.Blocks["L0"] = prev;
            for (int i = 1; i <= 20; ++i) {
                var blk = new DxfBlock("L" + i);
                blk.Entities.Add(new DxfInsert { BlockName = "L" + (i - 1) });
                blk.Entities.Add(new DxfInsert { BlockName = "L" + (i - 1) });
                bomb.Blocks[blk.Name] = blk;
            }
            bomb.Entities.Add(new DxfInsert { BlockName = "L20" });
            DxfConvertResult bombRes = DxfGeometryConverter.Convert(bomb, new DxfConvertOptions { MaxExpandedEntities = 500 });
            Assert.Equal(DxfConvertStatus.LimitExceeded, bombRes.Status);
        }

        [Fact]
        public void Dxf_MalformedTruncatedBinaryAndNonFinite_ReturnExpectedStatuses()
        {
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString("").Status);
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString("0\nSECTION\n2\nENTITIES\n").Status);
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString("0\nSECTION\n2\nENTITIES\n0\nLINE\n10\n").Status); // odd pair
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString("0\nSECTION\n2\nBLOCKS\n0\nBLOCK\n2\nB1\n0\nENDSEC\n0\nEOF\n").Status);
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString("0\nSECTION\n2\nENTITIES\n0\nPOLYLINE\n0\nVERTEX\n10\n0\n20\n0\n0\nENDSEC\n0\nEOF\n").Status);

            byte[] binMagic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0extra");
            using (var ms = new MemoryStream(binMagic)) {
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);
            }
            Assert.Equal(DxfStatus.BinaryDxfUnsupported, DxfReader.ReadString("AutoCAD Binary DXF\r\n\x1a\0extra").Status);

            string[] badNums = { "NaN", "Infinity", "-Infinity", "1e400" };
            foreach (string num in badNums) {
                string dxf = "0\nSECTION\n2\nENTITIES\n0\nLINE\n10\n" + num + "\n20\n0\n30\n0\n11\n1\n21\n0\n31\n0\n0\nENDSEC\n0\nEOF\n";
                Assert.Equal(DxfStatus.NonFiniteValue, DxfReader.ReadString(dxf).Status);
            }

            // German comma decimal must fail cleanly, never misparse as 1.5 or 15.
            string commaDxf = "0\nSECTION\n2\nENTITIES\n0\nLINE\n10\n1,5\n20\n0\n30\n0\n11\n1\n21\n0\n31\n0\n0\nENDSEC\n0\nEOF\n";
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString(commaDxf).Status);
        }

        [Fact]
        public void Dxf_LimitsAtBoundaryAndOnePast_EnforcedStrictly()
        {
            string dxf = "0\nSECTION\n2\nENTITIES\n0\nLINE\n10\n0\n20\n0\n30\n0\n11\n1\n21\n0\n31\n0\n0\nLINE\n10\n1\n20\n0\n30\n0\n11\n2\n21\n0\n31\n0\n0\nENDSEC\n0\nEOF\n";
            Assert.True(DxfReader.ReadString(dxf, new DxfReadOptions { MaxEntities = 2 }).Ok);
            Assert.Equal(DxfStatus.LimitExceeded, DxfReader.ReadString(dxf, new DxfReadOptions { MaxEntities = 1 }).Status);

            long exactBytes = Encoding.UTF8.GetByteCount(dxf);
            Assert.True(DxfReader.ReadString(dxf, new DxfReadOptions { MaxFileBytes = exactBytes }).Ok);
            Assert.Equal(DxfStatus.LimitExceeded, DxfReader.ReadString(dxf, new DxfReadOptions { MaxFileBytes = exactBytes - 1 }).Status);

            // Huge LWPOLYLINE vertex count hint must be rejected before allocating.
            string hintBomb = "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n90\n2000000000\n0\nENDSEC\n0\nEOF\n";
            Assert.Equal(DxfStatus.LimitExceeded, DxfReader.ReadString(hintBomb).Status);

            // Default options values pinned.
            var defaults = new DxfReadOptions();
            Assert.Equal(1_000_000, defaults.MaxEntities);
            Assert.Equal(256L * 1024 * 1024, defaults.MaxFileBytes);
            Assert.Equal(32, defaults.MaxBlockNestingDepth);
            Assert.True(defaults.RejectNonFinite);
        }

        [Fact]
        public void Ifc_CyclicLocalPlacementAndNestingLimits_RejectedCleanly()
        {
            string selfCycle = IfcHeader +
                "#1=IFCAXIS2PLACEMENT3D($,$,$);\n" +
                "#2=IFCLOCALPLACEMENT(#2,#1);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.CyclicPlacement, IfcPolygonalReader.ReadString(selfCycle).Status);

            string twoCycle = IfcHeader +
                "#1=IFCAXIS2PLACEMENT3D($,$,$);\n" +
                "#2=IFCLOCALPLACEMENT(#3,#1);\n" +
                "#3=IFCLOCALPLACEMENT(#2,#1);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.CyclicPlacement, IfcPolygonalReader.ReadString(twoCycle).Status);

            string deepTuples = IfcHeader + "#1=IFCDIRECTION((((((((((1.,0.,0.)))))))))));\n" + IfcFooter;
            Assert.Equal(IfcStatus.NestingDepthExceeded, IfcPolygonalReader.ReadString(deepTuples, new IfcReadOptions { MaxNestingDepth = 4 }).Status);
        }

        [Fact]
        public void Ifc_OutOfRangeIndicesNonFiniteTruncatedAndDuplicateIds_RejectedCleanly()
        {
            string zeroIdx = IfcHeader +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((0,1,2)),$);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.InvalidIndex, IfcPolygonalReader.ReadString(zeroIdx).Status);

            string overIdx = IfcHeader +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,4)),$);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.InvalidIndex, IfcPolygonalReader.ReadString(overIdx).Status);

            string badPn = IfcHeader +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,3)),(1,2,99));\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.InvalidIndex, IfcPolygonalReader.ReadString(badPn).Status);

            string nonFinite = IfcHeader +
                "#1=IFCCARTESIANPOINTLIST3D(((1e400,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,3)),$);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.NonFiniteValue, IfcPolygonalReader.ReadString(nonFinite).Status);

            string dupId = IfcHeader +
                "#1=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#1=IFCCARTESIANPOINT((1.,0.,0.));\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.InvalidFormat, IfcPolygonalReader.ReadString(dupId).Status);

            // Truncated streams, unterminated comment, unterminated string.
            Assert.Equal(IfcStatus.InvalidFormat, IfcPolygonalReader.ReadString(IfcHeader + "#1=IFCCARTESIANPOINT((0.,0.));\n").Status);
            Assert.Equal(IfcStatus.InvalidFormat, IfcPolygonalReader.ReadString(IfcHeader + "/* unclosed comment").Status);
            Assert.Equal(IfcStatus.InvalidFormat, IfcPolygonalReader.ReadString(IfcHeader + "#1=IFCWALL('unclosed").Status);

            // Limits at boundary and one past.
            string small = IfcHeader + "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((1.,0.,0.));\n" + IfcFooter;
            Assert.True(IfcPolygonalReader.ReadString(small, new IfcReadOptions { MaxEntities = 2 }).Ok);
            Assert.Equal(IfcStatus.LimitExceeded, IfcPolygonalReader.ReadString(small, new IfcReadOptions { MaxEntities = 1 }).Status);
            long exactBytes = Encoding.UTF8.GetByteCount(small);
            Assert.True(IfcPolygonalReader.ReadString(small, new IfcReadOptions { MaxFileBytes = exactBytes }).Ok);
            Assert.Equal(IfcStatus.LimitExceeded, IfcPolygonalReader.ReadString(small, new IfcReadOptions { MaxFileBytes = exactBytes - 1 }).Status);
        }

        [Fact]
        public void MidStreamCancellation_BothReaders_ReturnCancelled()
        {
            var sbDxf = new StringBuilder("0\nSECTION\n2\nENTITIES\n");
            for (int i = 0; i < 400; ++i)
                sbDxf.Append("0\nLINE\n10\n0\n20\n0\n30\n0\n11\n1\n21\n1\n31\n0\n");
            sbDxf.Append("0\nENDSEC\n0\nEOF\n");

            using (var cts = new CancellationTokenSource())
            using (var stream = new CancelAfterChunksStream(Encoding.UTF8.GetBytes(sbDxf.ToString()), 256, 2, cts)) {
                DxfReadResult res = DxfReader.Read(stream, cancellationToken: cts.Token);
                Assert.Equal(DxfStatus.Cancelled, res.Status);
            }

            var sbIfc = new StringBuilder(IfcHeader);
            for (int i = 1; i <= 400; ++i)
                sbIfc.Append('#').Append(i).Append("=IFCCARTESIANPOINT((0.,0.,0.));\n");
            sbIfc.Append(IfcFooter);

            using (var cts = new CancellationTokenSource())
            using (var stream = new CancelAfterChunksStream(Encoding.UTF8.GetBytes(sbIfc.ToString()), 256, 2, cts)) {
                IfcReadResult res = IfcPolygonalReader.Read(stream, cancellationToken: cts.Token);
                Assert.Equal(IfcStatus.Cancelled, res.Status);
            }
        }

        [Fact]
        public void Dxf_EmptyLeafBinaryDag_AutoOriginOffset_CompletesQuicklyAndRespectsLayerAndCancel()
        {
            var doc = new DxfDocument();
            doc.Blocks["E0"] = new DxfBlock("E0");
            for (int i = 1; i <= 32; ++i) {
                var blk = new DxfBlock("E" + i);
                blk.Entities.Add(new DxfInsert { BlockName = "E" + (i - 1) });
                blk.Entities.Add(new DxfInsert { BlockName = "E" + (i - 1) });
                doc.Blocks[blk.Name] = blk;
            }
            doc.Entities.Add(new DxfInsert { BlockName = "E32" });
            doc.Entities.Add(new DxfLine(new Vector3d(10, 20, 0), new Vector3d(11, 20, 0), "IGNORE"));
            doc.Entities.Add(new DxfLine(new Vector3d(100000.0, 200000.0, 0), new Vector3d(100001.0, 200000.0, 0), "KEEP"));

            // With memoization this completes in O(|blocks|) instead of 2^32 visits; hits MaxExpandedEntities in ProcessEntities.
            var sw = System.Diagnostics.Stopwatch.StartNew();
            DxfConvertResult res = DxfGeometryConverter.Convert(doc, new DxfConvertOptions {
                AutoOriginOffset = true,
                LayerFilter = "KEEP",
                MaxBlockNestingDepth = 35,
                MaxExpandedEntities = 200
            });
            sw.Stop();
            Assert.True(sw.ElapsedMilliseconds < 2000, "Empty-leaf DAG took " + sw.ElapsedMilliseconds + " ms");
            Assert.Equal(DxfConvertStatus.LimitExceeded, res.Status);
            Assert.Equal(new Vector3d(100000.0, 200000.0, 0.0), res.UsedOriginOffset);

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                DxfConvertResult cancelled = DxfGeometryConverter.Convert(doc, new DxfConvertOptions { AutoOriginOffset = true }, cts.Token);
                Assert.Equal(DxfConvertStatus.Cancelled, cancelled.Status);
            }
        }

        [Fact]
        public void Dxf_WriterNewlineInjectionAndIntMinColorAndExportersCancel_HandledSafely()
        {
            var badLayer = new DxfDocument();
            badLayer.Layers.Add(new DxfLayer("BAD\n0\nLINE"));
            Assert.Equal(DxfStatus.InvalidFormat, DxfWriter.Write(new MemoryStream(), badLayer).Status);

            var badCr = new DxfDocument();
            badCr.Entities.Add(new DxfLine(Vector3d.Zero, Vector3d.AxisX, "L\rNAME"));
            Assert.Equal(DxfStatus.InvalidFormat, DxfWriter.Write(new MemoryStream(), badCr).Status);

            var badNul = new DxfDocument();
            badNul.Blocks["B\0X"] = new DxfBlock("B\0X");
            Assert.Equal(DxfStatus.InvalidFormat, DxfWriter.Write(new MemoryStream(), badNul).Status);

            var badColor = new DxfDocument();
            badColor.Layers.Add(new DxfLayer("MINC") { ColorIndex = int.MinValue });
            Assert.Equal(DxfStatus.InvalidFormat, DxfWriter.Write(new MemoryStream(), badColor).Status);

            string badColorDxf = "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n0\nLAYER\n2\nMINC\n62\n-2147483648\n0\nENDTAB\n0\nENDSEC\n0\nEOF\n";
            Assert.Equal(DxfStatus.InvalidFormat, DxfReader.ReadString(badColorDxf).Status);

            // Convenience exporters must return Cancelled instead of throwing OperationCanceledException.
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                var poly = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1) }));
                var pl2 = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0) });
                var pl3 = new PolyLine3d(new[] { Vector3d.Zero, Vector3d.AxisX });
                var mesh = new DMesh3(false, false, false, false);
                mesh.AppendVertex(Vector3d.Zero);
                mesh.AppendVertex(Vector3d.AxisX);
                mesh.AppendVertex(Vector3d.AxisY);
                mesh.AppendTriangle(0, 1, 2);

                Assert.Equal(DxfStatus.Cancelled, DxfWriter.WritePolygons(new MemoryStream(), new[] { poly }, cancellationToken: cts.Token).Status);
                Assert.Equal(DxfStatus.Cancelled, DxfWriter.WritePolyLines(new MemoryStream(), new[] { pl2 }, cancellationToken: cts.Token).Status);
                Assert.Equal(DxfStatus.Cancelled, DxfWriter.WritePolyLines(new MemoryStream(), new[] { pl3 }, cancellationToken: cts.Token).Status);
                Assert.Equal(DxfStatus.Cancelled, DxfWriter.WriteMesh(new MemoryStream(), mesh, cancellationToken: cts.Token).Status);
            }
        }

        [Fact]
        public void Dxf_SkippedFlag16PolylineVertices_CountTowardMaxVerticesPerEntity()
        {
            string dxf =
                "0\nSECTION\n2\nENTITIES\n0\nPOLYLINE\n70\n0\n" +
                "0\nVERTEX\n10\n0\n20\n0\n70\n16\n" +
                "0\nVERTEX\n10\n1\n20\n0\n70\n16\n" +
                "0\nVERTEX\n10\n2\n20\n0\n70\n16\n" +
                "0\nSEQEND\n0\nENDSEC\n0\nEOF\n";
            Assert.Equal(DxfStatus.LimitExceeded, DxfReader.ReadString(dxf, new DxfReadOptions { MaxVerticesPerEntity = 2 }).Status);
        }

        [Fact]
        public void Ifc_AscendingPlacementChain_EnforcesMaxNestingDepthAcrossCacheHits()
        {
            // Ascending IDs populate placementCache bottom-up (#1 depth 1, #2 depth 2, #3 depth 3, #4 depth 4 -> exceeds 3).
            string ifc = IfcHeader +
                "#100=IFCAXIS2PLACEMENT3D($,$,$);\n" +
                "#1=IFCLOCALPLACEMENT($,#100);\n" +
                "#2=IFCLOCALPLACEMENT(#1,#100);\n" +
                "#3=IFCLOCALPLACEMENT(#2,#100);\n" +
                "#4=IFCLOCALPLACEMENT(#3,#100);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.NestingDepthExceeded, IfcPolygonalReader.ReadString(ifc, new IfcReadOptions { MaxNestingDepth = 3 }).Status);
            Assert.True(IfcPolygonalReader.ReadString(ifc, new IfcReadOptions { MaxNestingDepth = 4 }).Ok);
        }

        [Fact]
        public void Ifc_FallbackDetachEnforcesMaxVerticesPerMesh_AndSignedNonFiniteWordsRejected()
        {
            // Third identical triangle triggers NonManifoldID -> AppendTriangleWithFallback (+3 detached vertices = 6 total > MaxVerticesPerMesh = 4).
            string dupTri = IfcHeader +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,3),(1,2,3),(1,2,3)),$);\n" +
                IfcFooter;
            Assert.Equal(IfcStatus.LimitExceeded, IfcPolygonalReader.ReadString(dupTri, new IfcReadOptions { MaxVerticesPerMesh = 4 }).Status);
            IfcReadResult okDetach = IfcPolygonalReader.ReadString(dupTri, new IfcReadOptions { MaxVerticesPerMesh = 6 });
            Assert.True(okDetach.Ok, okDetach.Error);
            Assert.NotEmpty(okDetach.Warnings);

            foreach (string badWord in new[] { "-INF", "-INFINITY", "-NAN", "+INF" }) {
                string bad = IfcHeader +
                    "#1=IFCCARTESIANPOINTLIST3D(((" + badWord + ",0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                    "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,3)),$);\n" +
                    IfcFooter;
                Assert.Equal(IfcStatus.NonFiniteValue, IfcPolygonalReader.ReadString(bad).Status);
            }
        }

        [Fact]
        public void SeededMutationFuzz_DxfAndIfc_NeverThrowUnhandledExceptions()
        {
            string[] dxfSeeds = {
                "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n90\n3\n70\n1\n10\n0\n20\n0\n42\n0.5\n10\n1\n20\n0\n10\n1\n20\n1\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nBLOCKS\n0\nBLOCK\n2\nB1\n0\nLINE\n10\n0\n20\n0\n11\n1\n21\n0\n0\nENDBLK\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nINSERT\n2\nB1\n10\n2\n20\n3\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n70\n4\n71\n2\n40\n0\n40\n0\n40\n0\n40\n1\n40\n1\n40\n1\n41\n1\n41\n0.7\n41\n1\n10\n0\n20\n0\n10\n1\n20\n1\n10\n2\n20\n0\n0\nPOLYLINE\n70\n8\n0\nVERTEX\n10\n0\n20\n0\n30\n0\n0\nSEQEND\n0\nENDSEC\n0\nEOF\n"
            };
            string[] ifcSeeds = {
                IfcHeader + "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,3)),$);\n" + IfcFooter,
                IfcHeader + "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(4.,0.,0.),(4.,4.,0.),(0.,4.,0.),(1.,1.,0.),(1.,3.,0.),(3.,3.,0.),(3.,1.,0.)));\n#2=IFCINDEXEDPOLYGONALFACEWITHVOIDS((1,2,3,4),((5,6,7,8)));\n#3=IFCPOLYGONALFACESET(#1,.F.,(#2),$);\n" + IfcFooter,
                IfcHeader + "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((1.,0.,0.));\n#3=IFCCARTESIANPOINT((0.,1.,0.));\n#4=IFCPOLYLOOP((#1,#2,#3));\n#5=IFCFACEOUTERBOUND(#4,.T.);\n#6=IFCFACE((#5));\n#7=IFCCLOSEDSHELL((#6));\n#8=IFCFACETEDBREP(#7);\n#9=IFCMAPCONVERSION($,$,10.,20.,30.,1.,0.,1.);\n#10=IFCLOCALPLACEMENT($,$);\n" + IfcFooter
            };

            var rng = new Random(12345);
            string alphabet = "0123456789.-+eE\n(),;=#$*'/.:ABCDXYZ \t";
            for (int i = 0; i < 150; ++i) {
                string mutDxf = Mutate(dxfSeeds[i % dxfSeeds.Length], rng, alphabet);
                DxfReadResult dr = DxfReader.ReadString(mutDxf, new DxfReadOptions { MaxEntities = 500, MaxVerticesPerEntity = 500 });
                if (dr.Ok && dr.Document != null)
                    DxfGeometryConverter.Convert(dr.Document, new DxfConvertOptions { MaxExpandedEntities = 500 });

                string mutIfc = Mutate(ifcSeeds[i % ifcSeeds.Length], rng, alphabet);
                IfcPolygonalReader.ReadString(mutIfc, new IfcReadOptions { MaxEntities = 500, MaxNestingDepth = 16 });
            }
        }

        [Fact]
        public void Dxf_BinaryTruncatedCorruptNonFiniteAndFuzz_HandledSafely()
        {
            byte[] magic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0");

            // Header-only and header + 1 byte must return InvalidFormat.
            using (var ms = new MemoryStream(magic))
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);
            var hdrPlusOne = new byte[magic.Length + 1];
            Buffer.BlockCopy(magic, 0, hdrPlusOne, 0, magic.Length);
            using (var ms = new MemoryStream(hdrPlusOne))
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);

            // Unterminated string in binary DXF.
            byte[] unterminated = Concat(magic, new byte[] { 0x00, 0x00, (byte)'S', (byte)'E', (byte)'C' });
            using (var ms = new MemoryStream(unterminated))
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);

            // Unknown group code (500) in R13+ binary DXF.
            byte[] unknownCode = Concat(magic, new byte[] { 0x00, 0x00, (byte)'S', (byte)'E', (byte)'C', (byte)'T', (byte)'I', (byte)'O', (byte)'N', 0x00, 0xF4, 0x01 });
            using (var ms = new MemoryStream(unknownCode))
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);

            // Binary IEEE-754 NaN and +Infinity rejected when RejectNonFinite=true.
            foreach (double badVal in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                using (var ms = new MemoryStream()) {
                    ms.Write(magic, 0, magic.Length);
                    WriteBinStr(ms, true, 0, "SECTION");
                    WriteBinStr(ms, true, 2, "ENTITIES");
                    WriteBinStr(ms, true, 0, "LINE");
                    WriteBinCode(ms, true, 10);
                    byte[] db = BitConverter.GetBytes(badVal);
                    ms.Write(db, 0, db.Length);
                    WriteBinStr(ms, true, 0, "ENDSEC");
                    WriteBinStr(ms, true, 0, "EOF");
                    ms.Position = 0;
                    Assert.Equal(DxfStatus.NonFiniteValue, DxfReader.Read(ms).Status);
                }
            }

            // Build valid R12 and R13+ seeds and fuzz truncations + bit flips.
            byte[][] seeds = { BuildMinimalBinarySeed(false), BuildMinimalBinarySeed(true) };
            for (int s = 0; s < seeds.Length; ++s) {
                byte[] seed = seeds[s];
                using (var ms = new MemoryStream(seed))
                    Assert.True(DxfReader.Read(ms).Ok);

                // Every single prefix truncation before full length must fail cleanly (never throw).
                for (int len = magic.Length; len < seed.Length; len += 3) {
                    var trunc = new byte[len];
                    Buffer.BlockCopy(seed, 0, trunc, 0, len);
                    using (var ms = new MemoryStream(trunc)) {
                        DxfReadResult rr = DxfReader.Read(ms, new DxfReadOptions { MaxEntities = 100, MaxVerticesPerEntity = 100 });
                        Assert.False(rr.Ok);
                    }
                }
            }

            var rng = new Random(54321);
            for (int i = 0; i < 150; ++i) {
                byte[] seed = seeds[i % seeds.Length];
                var mut = (byte[])seed.Clone();
                int edits = rng.Next(1, 5);
                for (int e = 0; e < edits; ++e) {
                    int pos = rng.Next(magic.Length, mut.Length);
                    mut[pos] = (byte)rng.Next(0, 256);
                }
                using (var ms = new MemoryStream(mut)) {
                    DxfReadResult dr = DxfReader.Read(ms, new DxfReadOptions { MaxEntities = 200, MaxVerticesPerEntity = 200, MaxFileBytes = 4096 });
                    if (dr.Ok && dr.Document != null)
                        DxfGeometryConverter.Convert(dr.Document, new DxfConvertOptions { MaxExpandedEntities = 200 });
                }
            }
        }

        [Fact]
        public void DxfReader_BinaryDxf_R2007PlusRejected_Truncated310AndEscapeHandled()
        {
            byte[] magic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0");

            // AC1021 (R2007+) with group code 280 must return BinaryDxfUnsupported immediately.
            using (var ms = new MemoryStream()) {
                ms.Write(magic, 0, magic.Length);
                WriteBinStr(ms, true, 0, "SECTION");
                WriteBinStr(ms, true, 2, "HEADER");
                WriteBinStr(ms, true, 9, "$ACADVER");
                WriteBinStr(ms, true, 1, "AC1021");
                WriteBinCode(ms, true, 280);
                ms.WriteByte(0);
                WriteBinStr(ms, true, 0, "ENDSEC");
                WriteBinStr(ms, true, 0, "EOF");
                ms.Position = 0;
                Assert.Equal(DxfStatus.BinaryDxfUnsupported, DxfReader.Read(ms).Status);
            }

            // Truncated 310 binary chunk payload must fail cleanly with InvalidFormat.
            using (var ms = new MemoryStream()) {
                ms.Write(magic, 0, magic.Length);
                WriteBinStr(ms, true, 0, "SECTION");
                WriteBinStr(ms, true, 2, "HEADER");
                WriteBinCode(ms, true, 310);
                ms.WriteByte(10); // claims 10 bytes, provides only 2
                ms.WriteByte(0xAA);
                ms.WriteByte(0xBB);
                ms.Position = 0;
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);
            }

            // Pre-R13 truncated 0xFF extended escape code (only 1 byte after 0xFF) must fail cleanly.
            using (var ms = new MemoryStream()) {
                ms.Write(magic, 0, magic.Length);
                ms.WriteByte(0xFF);
                ms.WriteByte(0x18);
                ms.Position = 0;
                Assert.Equal(DxfStatus.InvalidFormat, DxfReader.Read(ms).Status);
            }
        }

        [Fact]
        public void DxfReader_OutOfOrderNonFiniteCodes_SkippedBucketCap_AndEllipseSweepOverflow()
        {
            string[] badOutOfOrder = {
                "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n40\nNaN\n10\n0\n20\n0\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n41\nInf\n10\n0\n20\n0\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n8\n0\n20\nNaN\n10\n0\n20\n0\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n8\n0\n30\n-Inf\n10\n0\n20\n0\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n8\n0\n21\nNaN\n11\n0\n21\n0\n0\nENDSEC\n0\nEOF\n",
                "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n8\n0\n31\nInf\n11\n0\n21\n0\n0\nENDSEC\n0\nEOF\n"
            };
            foreach (string bad in badOutOfOrder)
                Assert.Equal(DxfStatus.NonFiniteValue, DxfReader.ReadString(bad).Status);

            // >256 distinct skipped DXF entity types cap into "<other>".
            var sb = new StringBuilder();
            sb.Append("0\nSECTION\n2\nENTITIES\n");
            for (int i = 1; i <= 265; ++i)
                sb.Append("0\nUNSUP_").Append(i).Append("\n8\n0\n");
            sb.Append("0\nENDSEC\n0\nEOF\n");
            DxfReadResult sr = DxfReader.ReadString(sb.ToString(), new DxfReadOptions { MaxWarnings = 500 });
            Assert.True(sr.Ok, sr.Error);
            Assert.True(sr.Warnings.Count <= 256, "Expected <= 256 skipped warnings, got " + sr.Warnings.Count);
            Assert.Contains(sr.Warnings, w => w.Contains("'<other>'"));

            // Ellipse whose end - start overflows double (sweep becomes NaN) is skipped cleanly with warning.
            var ovfDoc = new DxfDocument();
            ovfDoc.Entities.Add(new DxfEllipse {
                Center = Vector3d.Zero,
                MajorAxisEndpoint = new Vector3d(2, 0, 0),
                MinorToMajorRatio = 0.5,
                StartParameter = -1e308,
                EndParameter = 1e308
            });
            DxfConvertResult conv = DxfGeometryConverter.Convert(ovfDoc);
            Assert.True(conv.Ok, conv.Error);
            Assert.Empty(conv.PolyLines3d);
            Assert.Contains(conv.Warnings, w => w.Contains("non-finite parameter sweep"));
        }

        [Fact]
        public void DxfWriter_MidWriteCancellation_DoesNotFlushStream_AndThrowsFromWriteToString()
        {
            var doc = new DxfDocument();
            var lw = new DxfLwPolyline { Layer = "0" };
            for (int i = 0; i < 500; ++i)
                lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(i, i * 0.5)));
            doc.Entities.Add(lw);

            var cts = new CancellationTokenSource();
            using (var tw = new CancelAfterWritesTextWriter(10, cts)) {
                DxfWriteResult res = DxfWriter.Write(tw, doc, cts.Token);
                Assert.Equal(DxfStatus.Cancelled, res.Status);
            }

            // Stream overload must return Cancelled and must not flush the buffered StreamWriter tail.
            var cts2 = new CancellationTokenSource();
            var backing = new CancelOnWriteStream(cts2);
            DxfWriteResult sRes = DxfWriter.Write(backing, doc, cts2.Token);
            Assert.Equal(DxfStatus.Cancelled, sRes.Status);
            Assert.Equal(1, backing.WriteCalls);
            Assert.Equal(backing.BytesAtCancel, backing.Length);

            // WriteToString must throw OperationCanceledException when cancelled.
            var preCancelled = new CancellationTokenSource();
            preCancelled.Cancel();
            Assert.Throws<OperationCanceledException>(() => DxfWriter.WriteToString(doc, preCancelled.Token));
        }

        private sealed class CancelAfterWritesTextWriter : TextWriter
        {
            private readonly int limit;
            private readonly CancellationTokenSource cts;
            private int count;
            public CancelAfterWritesTextWriter(int limit, CancellationTokenSource cts) { this.limit = limit; this.cts = cts; }
            public override Encoding Encoding => Encoding.UTF8;
            public override void Write(char value) { if (++count >= limit) cts.Cancel(); }
            public override void Write(string value) { if (++count >= limit) cts.Cancel(); }
        }

        private sealed class CancelOnWriteStream : Stream
        {
            private readonly CancellationTokenSource cts;
            private readonly MemoryStream inner = new MemoryStream();
            public int WriteCalls { get; private set; }
            public long BytesAtCancel { get; private set; }
            public CancelOnWriteStream(CancellationTokenSource cts) { this.cts = cts; }
            public override bool CanRead => false;
            public override bool CanSeek => false;
            public override bool CanWrite => true;
            public override long Length => inner.Length;
            public override long Position { get => inner.Position; set => throw new NotSupportedException(); }
            public override void Flush() => inner.Flush();
            public override int Read(byte[] buffer, int offset, int count) => throw new NotSupportedException();
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count)
            {
                ++WriteCalls;
                inner.Write(buffer, offset, count);
                if (WriteCalls == 1) {
                    BytesAtCancel = inner.Length;
                    cts.Cancel();
                }
            }
        }

        private static byte[] BuildMinimalBinarySeed(bool isR13)
        {
            using (var ms = new MemoryStream()) {
                byte[] magic = Encoding.ASCII.GetBytes("AutoCAD Binary DXF\r\n\x1a\0");
                ms.Write(magic, 0, magic.Length);
                WriteBinStr(ms, isR13, 0, "SECTION");
                WriteBinStr(ms, isR13, 2, "ENTITIES");
                WriteBinStr(ms, isR13, 0, "LINE");
                WriteBinStr(ms, isR13, 8, "0");
                WriteBinCode(ms, isR13, 10); ms.Write(BitConverter.GetBytes(1.0), 0, 8);
                WriteBinCode(ms, isR13, 20); ms.Write(BitConverter.GetBytes(2.0), 0, 8);
                WriteBinCode(ms, isR13, 30); ms.Write(BitConverter.GetBytes(0.0), 0, 8);
                WriteBinCode(ms, isR13, 11); ms.Write(BitConverter.GetBytes(3.0), 0, 8);
                WriteBinCode(ms, isR13, 21); ms.Write(BitConverter.GetBytes(4.0), 0, 8);
                WriteBinCode(ms, isR13, 31); ms.Write(BitConverter.GetBytes(0.0), 0, 8);
                WriteBinStr(ms, isR13, 0, "ENDSEC");
                WriteBinStr(ms, isR13, 0, "EOF");
                return ms.ToArray();
            }
        }

        private static void WriteBinCode(Stream ms, bool isR13, int code)
        {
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
        }

        private static void WriteBinStr(Stream ms, bool isR13, int code, string value)
        {
            WriteBinCode(ms, isR13, code);
            byte[] b = Encoding.UTF8.GetBytes(value);
            ms.Write(b, 0, b.Length);
            ms.WriteByte(0);
        }

        private static byte[] Concat(byte[] a, byte[] b)
        {
            var r = new byte[a.Length + b.Length];
            Buffer.BlockCopy(a, 0, r, 0, a.Length);
            Buffer.BlockCopy(b, 0, r, a.Length, b.Length);
            return r;
        }

        private static string Mutate(string src, Random rng, string alphabet)
        {
            int len = rng.Next(0, src.Length + 1);
            char[] chars = src.Substring(0, Math.Min(len, src.Length)).ToCharArray();
            int edits = rng.Next(1, 5);
            for (int e = 0; e < edits && chars.Length > 0; ++e) {
                int pos = rng.Next(chars.Length);
                chars[pos] = alphabet[rng.Next(alphabet.Length)];
            }
            return new string(chars);
        }

        private sealed class CancelAfterChunksStream : Stream
        {
            private readonly byte[] data;
            private readonly int chunkSize;
            private readonly int cancelAfterReads;
            private readonly CancellationTokenSource cts;
            private int offset;
            private int reads;

            public CancelAfterChunksStream(byte[] data, int chunkSize, int cancelAfterReads, CancellationTokenSource cts)
            {
                this.data = data;
                this.chunkSize = chunkSize;
                this.cancelAfterReads = cancelAfterReads;
                this.cts = cts;
            }

            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => data.Length;
            public override long Position { get => offset; set => throw new NotSupportedException(); }
            public override void Flush() { }

            public override int Read(byte[] buffer, int destOffset, int count)
            {
                if (++reads >= cancelAfterReads)
                    cts.Cancel();
                int toCopy = Math.Min(Math.Min(count, chunkSize), data.Length - offset);
                if (toCopy <= 0) return 0;
                Buffer.BlockCopy(data, offset, buffer, destOffset, toCopy);
                offset += toCopy;
                return toCopy;
            }

            public override long Seek(long o, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int o, int count) => throw new NotSupportedException();
        }
    }
}
