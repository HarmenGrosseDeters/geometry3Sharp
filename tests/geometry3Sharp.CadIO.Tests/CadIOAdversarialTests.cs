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
                Assert.Equal(DxfStatus.BinaryDxfUnsupported, DxfReader.Read(ms).Status);
            }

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
        public void SeededMutationFuzz_DxfAndIfc_NeverThrowUnhandledExceptions()
        {
            string seedDxf = "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n90\n3\n70\n1\n10\n0\n20\n0\n42\n0.5\n10\n1\n20\n0\n10\n1\n20\n1\n0\nENDSEC\n0\nEOF\n";
            string seedIfc = IfcHeader +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.F.,((1,2,3)),$);\n" +
                IfcFooter;

            var rng = new Random(12345);
            string alphabet = "0123456789.-+eE\n(),;=#$*'/.:ABCDXYZ \t";
            for (int i = 0; i < 100; ++i) {
                string mutDxf = Mutate(seedDxf, rng, alphabet);
                DxfReadResult dr = DxfReader.ReadString(mutDxf, new DxfReadOptions { MaxEntities = 500, MaxVerticesPerEntity = 500 });
                if (dr.Ok && dr.Document != null)
                    DxfGeometryConverter.Convert(dr.Document, new DxfConvertOptions { MaxExpandedEntities = 500 });

                string mutIfc = Mutate(seedIfc, rng, alphabet);
                IfcPolygonalReader.ReadString(mutIfc, new IfcReadOptions { MaxEntities = 500, MaxNestingDepth = 16 });
            }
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
