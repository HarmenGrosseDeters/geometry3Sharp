using System;
using System.IO;
using System.Text;
using g3;
using geometry3Sharp.Tests;
using gs;
using Xunit;

namespace geometry3Sharp.CadIO.Tests
{
    public class IfcPolygonalReaderTests
    {
        private const string Header =
            "ISO-10303-21;\n" +
            "HEADER;\n" +
            "/* multi-line comment with 'quote' and ); */\n" +
            "FILE_SCHEMA(('IFC4'));\n" +
            "ENDSEC;\n" +
            "DATA;\n";

        private const string Footer =
            "ENDSEC;\n" +
            "END-ISO-10303-21;\n";

        [Fact]
        public void TriangulatedFaceSet_ClosedBox_PassesNotCleanReasonAndMatchesVolume()
        {
            string ifc = Header +
                "#10=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.),(0.,0.,1.),(1.,0.,1.),(1.,1.,1.),(0.,1.,1.)));\n" +
                "#20=IFCTRIANGULATEDFACESET(#10,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),$);\n" +
                Footer;

            IfcReadResult r1 = IfcPolygonalReader.ReadString(ifc);
            IfcReadResult r2 = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r1.Ok, r1.Error);
            Assert.True(r2.Ok, r2.Error);
            Assert.Contains("IFC4", r1.Model.Schemas);

            IfcMeshElement elem = Assert.Single(r1.Model.Elements);
            Assert.Equal("IFCTRIANGULATEDFACESET", elem.IfcType);
            Assert.Equal(20, elem.EntityId);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(elem.Mesh));
            Assert.Equal(8, elem.Mesh.VertexCount);
            Assert.Equal(12, elem.Mesh.TriangleCount);
            Vector2d va = MeshMeasurements.VolumeArea(elem.Mesh, elem.Mesh.TriangleIndices(), elem.Mesh.GetVertex);
            Assert.True(Math.Abs(va.x - 1.0) < 1e-12);
            Assert.True(Math.Abs(va.y - 6.0) < 1e-12);

            // Determinism: repeated reads give bit-identical vertices and triangles.
            DMesh3 m2 = r2.Model.Elements[0].Mesh;
            foreach (int vid in elem.Mesh.VertexIndices())
                Assert.Equal(elem.Mesh.GetVertex(vid), m2.GetVertex(vid));
            foreach (int tid in elem.Mesh.TriangleIndices())
                Assert.Equal(elem.Mesh.GetTriangle(tid), m2.GetTriangle(tid));
        }

        [Fact]
        public void TriangulatedFaceSet_WithPnIndex_RemapsIndicesCorrectly()
        {
            // Reverse point order in point list and map back via PnIndex (8..1).
            string ifc = Header +
                "#10=IFCCARTESIANPOINTLIST3D(((0.,1.,1.),(1.,1.,1.),(1.,0.,1.),(0.,0.,1.),(0.,1.,0.),(1.,1.,0.),(1.,0.,0.),(0.,0.,0.)));\n" +
                "#20=IFCTRIANGULATEDFACESET(#10,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),(8,7,6,5,4,3,2,1));\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Vector2d va = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex);
            Assert.True(Math.Abs(va.x - 1.0) < 1e-12);
        }

        [Fact]
        public void PolygonalFaceSet_WithVoidLoop_TriangulatesOuterMinusHoleAccurately()
        {
            string ifc = Header +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(10.,0.,0.),(10.,10.,0.),(0.,10.,0.),(3.,3.,0.),(3.,7.,0.),(7.,7.,0.),(7.,3.,0.)));\n" +
                "#2=IFCINDEXEDPOLYGONALFACEWITHVOIDS((1,2,3,4),((5,6,7,8)));\n" +
                "#4=IFCCARTESIANPOINTLIST3D(((0.,0.,5.),(2.,0.,5.),(2.,2.,5.),(0.,2.,5.)));\n" +
                "#5=IFCINDEXEDPOLYGONALFACE((1,2,3,4));\n" +
                "#10=IFCPOLYGONALFACESET(#1,.F.,(#2),$);\n" +
                "#11=IFCPOLYGONALFACESET(#4,.F.,(#5),$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.Equal(2, r.Model.Elements.Count);

            DMesh3 withVoid = r.Model.Elements[0].Mesh;
            Assert.True(withVoid.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(withVoid.TriangleCount >= 8);
            int boundaryEdges = 0;
            foreach (int eid in withVoid.EdgeIndices()) {
                if (withVoid.IsBoundaryEdge(eid)) ++boundaryEdges;
            }
            Assert.Equal(8, boundaryEdges);
            double area = 0.0;
            foreach (int tid in withVoid.TriangleIndices()) {
                Index3i t = withVoid.GetTriangle(tid);
                Vector3d a = withVoid.GetVertex(t.a);
                Vector3d b = withVoid.GetVertex(t.b);
                Vector3d c = withVoid.GetVertex(t.c);
                Assert.True(a.IsFinite && b.IsFinite && c.IsFinite);
                Vector3d cross = (b - a).Cross(c - a);
                Assert.True(cross.z > 0.0, "Triangle should face +Z.");
                area += 0.5 * cross.Length;
                Vector3d centroid = (a + b + c) / 3.0;
                bool inHole = centroid.x > 3.0 && centroid.x < 7.0 && centroid.y > 3.0 && centroid.y < 7.0;
                Assert.False(inHole, "No triangle centroid may lie inside the void loop.");
            }
            Assert.True(Math.Abs(area - 84.0) < 1e-12, "Expected area 84, got " + area);

            DMesh3 quad = r.Model.Elements[1].Mesh;
            Assert.Equal(2, quad.TriangleCount);
            double qArea = MeshMeasurements.VolumeArea(quad, quad.TriangleIndices(), quad.GetVertex).y;
            Assert.True(Math.Abs(qArea - 4.0) < 1e-12);
        }

        [Fact]
        public void FacetedBrep_ClosedBoxWithReversedOrientationFlag_PassesNotCleanReason()
        {
            string ifc = Header +
                "#1=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#2=IFCCARTESIANPOINT((1.,0.,0.));\n" +
                "#3=IFCCARTESIANPOINT((1.,1.,0.));\n" +
                "#4=IFCCARTESIANPOINT((0.,1.,0.));\n" +
                "#5=IFCCARTESIANPOINT((0.,0.,1.));\n" +
                "#6=IFCCARTESIANPOINT((1.,0.,1.));\n" +
                "#7=IFCCARTESIANPOINT((1.,1.,1.));\n" +
                "#8=IFCCARTESIANPOINT((0.,1.,1.));\n" +
                // Separate duplicate point entity at (0,0,0) to verify exact coordinate welding across entities.
                "#9=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                // Bottom face given reversed with Orientation = .F. -> flips to (1,4,3,2) outward -Z.
                "#10=IFCPOLYLOOP((#9,#2,#3,#4));\n" +
                "#11=IFCPOLYLOOP((#5,#6,#7,#8));\n" +
                "#12=IFCPOLYLOOP((#1,#2,#6,#5));\n" +
                "#13=IFCPOLYLOOP((#4,#8,#7,#3));\n" +
                "#14=IFCPOLYLOOP((#1,#5,#8,#4));\n" +
                "#15=IFCPOLYLOOP((#2,#3,#7,#6));\n" +
                "#20=IFCFACEOUTERBOUND(#10,.F.);\n" +
                "#21=IFCFACEOUTERBOUND(#11,.T.);\n" +
                "#22=IFCFACEOUTERBOUND(#12,.T.);\n" +
                "#23=IFCFACEOUTERBOUND(#13,.T.);\n" +
                "#24=IFCFACEOUTERBOUND(#14,.T.);\n" +
                "#25=IFCFACEOUTERBOUND(#15,.T.);\n" +
                "#30=IFCFACE((#20));\n" +
                "#31=IFCFACE((#21));\n" +
                "#32=IFCFACE((#22));\n" +
                "#33=IFCFACE((#23));\n" +
                "#34=IFCFACE((#24));\n" +
                "#35=IFCFACE((#25));\n" +
                "#40=IFCCLOSEDSHELL((#30,#31,#32,#33,#34,#35));\n" +
                "#50=IFCFACETEDBREP(#40);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(8, m.VertexCount);
            Assert.Equal(12, m.TriangleCount);
            Vector2d va = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex);
            Assert.True(Math.Abs(va.x - 1.0) < 1e-12);
            Assert.True(Math.Abs(va.y - 6.0) < 1e-12);
        }

        [Fact]
        public void ChainedLocalPlacementAndProductMetadata_AppliesHierarchicalTransform()
        {
            // Parent at (10, 0, 0) rotated 90 deg around Z; child at (2, 0, 5) relative -> world (10, 2, 5).
            string ifc = Header +
                "#1=IFCCARTESIANPOINT((10.,0.,0.));\n" +
                "#2=IFCDIRECTION((0.,0.,1.));\n" +
                "#3=IFCDIRECTION((0.,1.,0.));\n" +
                "#4=IFCAXIS2PLACEMENT3D(#1,#2,#3);\n" +
                "#5=IFCLOCALPLACEMENT($,#4);\n" +
                "#6=IFCCARTESIANPOINT((2.,0.,5.));\n" +
                "#7=IFCAXIS2PLACEMENT3D(#6,$,$);\n" +
                "#8=IFCLOCALPLACEMENT(#5,#7);\n" +
                "#10=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.),(0.,0.,1.),(1.,0.,1.),(1.,1.,1.),(0.,1.,1.)));\n" +
                "#11=IFCTRIANGULATEDFACESET(#10,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),$);\n" +
                "#12=IFCSHAPEREPRESENTATION($,'Body','Tessellation',(#11));\n" +
                "#13=IFCPRODUCTDEFINITIONSHAPE($,$,(#12));\n" +
                "#14=IFCWALL('guid-1',$,'Wall ''A'' /*note*/',$,$,#8,#13,$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            IfcMeshElement elem = Assert.Single(r.Model.Elements);
            Assert.Equal("IFCWALL", elem.IfcType);
            Assert.Equal(14, elem.EntityId);
            Assert.Equal(11, elem.GeometryEntityId);
            Assert.Equal("Wall 'A' /*note*/", elem.Name);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(elem.Mesh));

            AxisAlignedBox3d bounds = elem.Mesh.CachedBounds;
            // Local [0,1]^3 shifted by (2,0,5) -> [2,3]x[0,1]x[5,6], rotated 90 deg CCW -> [-1,0]x[2,3]x[5,6], shifted by (10,0,0) -> [9,10]x[2,3]x[5,6].
            Assert.True((bounds.Min - new Vector3d(9, 2, 5)).Length < 1e-12);
            Assert.True((bounds.Max - new Vector3d(10, 3, 6)).Length < 1e-12);
        }

        [Fact]
        public void MapConversion_ParsesUtmTransformAndSupportsApplyWithOriginOffset()
        {
            string ifc = Header +
                "#1=IFCPROJECTEDCRS('EPSG:25832',$,$,$,$,$,$);\n" +
                "#2=IFCMAPCONVERSION($,#1,632000.25,5712000.5,112.75,0.,1.,2.0);\n" +
                "#10=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#11=IFCTRIANGULATEDFACESET(#10,$,.F.,((1,2,3)),$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.NotNull(r.Model.MapConversion);
            IfcMapConversion mc = r.Model.MapConversion;
            Assert.Equal("EPSG:25832", mc.TargetCrsName);
            Assert.Equal(new Vector3d(632000.25, 5712000.5, 112.75), mc.OriginOffset);
            Assert.Equal(2.0, mc.Scale);

            Vector3d local = new Vector3d(3.5, -1.25, 4.0);
            Vector3d mapped = mc.ToMap(local);
            Vector3d back = mc.ToLocal(mapped);
            Assert.True((back - local).Length < 1e-12);

            // Apply map conversion relative to OriginOffset (UTM anchor) to retain precision.
            IfcReadResult applied = IfcPolygonalReader.ReadString(ifc, new IfcReadOptions {
                ApplyMapConversion = true,
                OriginOffset = new Vector3d(632000.0, 5712000.0, 112.0)
            });
            Assert.True(applied.Ok, applied.Error);
            DMesh3 m = Assert.Single(applied.Model.Elements).Mesh;
            Assert.True((m.GetVertex(0) - new Vector3d(0.25, 0.5, 0.75)).Length < 1e-12);
            // (1,0,0) rotated 90 deg CCW and scaled 2 -> (0, 2, 0)
            Assert.True((m.GetVertex(1) - new Vector3d(0.25, 2.5, 0.75)).Length < 1e-12);
            // (0,1,0) rotated 90 deg CCW and scaled 2 -> (-2, 0, 0)
            Assert.True((m.GetVertex(2) - new Vector3d(-1.75, 0.5, 0.75)).Length < 1e-12);
        }

        [Fact]
        public void TypedMeasureAndDerivedValues_ParseCleanlyAndLeaveStreamOpen()
        {
            string ifc = Header +
                "#10=IFCCARTESIANPOINTLIST3D(((IFCLENGTHMEASURE(0.),IFCLENGTHMEASURE(0.),IFCLENGTHMEASURE(0.)),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#11=IFCTRIANGULATEDFACESET(#10,*,$,((1,2,3)),$);\n" +
                Footer;

            byte[] bytes = Encoding.UTF8.GetBytes(ifc);
            using (var ms = new MemoryStream(bytes)) {
                IfcReadResult r = IfcPolygonalReader.Read(ms);
                Assert.True(r.Ok, r.Error);
                Assert.True(ms.CanRead);
                DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
                Assert.Equal(1, m.TriangleCount);
            }
        }

        [Fact]
        public void SimilarityAll_TriangulatedBox_IsInvariantAndExactAtPow2Scales()
        {
            Vector3d[] basePts = {
                new Vector3d(0,0,0), new Vector3d(1,0,0), new Vector3d(1,1,0), new Vector3d(0,1,0),
                new Vector3d(0,0,1), new Vector3d(1,0,1), new Vector3d(1,1,1), new Vector3d(0,1,1)
            };

            foreach (Similarity sim in Similarity.All()) {
                var sb = new StringBuilder();
                sb.Append(Header);
                sb.Append("#10=IFCCARTESIANPOINTLIST3D((");
                for (int i = 0; i < basePts.Length; ++i) {
                    if (i > 0) sb.Append(',');
                    Vector3d p = sim.Apply(basePts[i]);
                    sb.Append('(')
                      .Append(MeshIOUtil.FormatDouble(p.x)).Append(',')
                      .Append(MeshIOUtil.FormatDouble(p.y)).Append(',')
                      .Append(MeshIOUtil.FormatDouble(p.z)).Append(')');
                }
                sb.Append("));\n");
                sb.Append("#20=IFCTRIANGULATEDFACESET(#10,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),$);\n");
                sb.Append(Footer);

                IfcReadResult r = IfcPolygonalReader.ReadString(sb.ToString());
                Assert.True(r.Ok, sim.Name + ": " + r.Error);
                DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                double expectedVol = Math.Pow(sim.Scale, 3);
                double actualVol = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
                double relTol = sim.IsExact ? 1e-14 : Math.Max(1e-9, sim.Resolution(1.0) * 100.0);
                Assert.True(Math.Abs(actualVol - expectedVol) <= expectedVol * relTol,
                    sim.Name + ": vol=" + actualVol + " expected=" + expectedVol);
            }
        }

        [Fact]
        public void FacetedBrep_PickLargestAreaLoop_ExtremeScales_OuterBeatsInnerHole()
        {
            foreach (int exp in new[] { 540, -540 }) {
                double s = Math.Pow(2.0, exp);
                string s0 = MeshIOUtil.FormatDouble(0.0);
                string s10 = MeshIOUtil.FormatDouble(10.0 * s);
                string s3 = MeshIOUtil.FormatDouble(3.0 * s);
                string s7 = MeshIOUtil.FormatDouble(7.0 * s);

                // Inner hole listed BEFORE outer loop, both as plain IFCFACEBOUND (no IFCFACEOUTERBOUND).
                string ifc = Header +
                    "#1=IFCCARTESIANPOINT((" + s3 + "," + s3 + "," + s0 + "));\n" +
                    "#2=IFCCARTESIANPOINT((" + s3 + "," + s7 + "," + s0 + "));\n" +
                    "#3=IFCCARTESIANPOINT((" + s7 + "," + s7 + "," + s0 + "));\n" +
                    "#4=IFCCARTESIANPOINT((" + s7 + "," + s3 + "," + s0 + "));\n" +
                    "#5=IFCCARTESIANPOINT((" + s0 + "," + s0 + "," + s0 + "));\n" +
                    "#6=IFCCARTESIANPOINT((" + s10 + "," + s0 + "," + s0 + "));\n" +
                    "#7=IFCCARTESIANPOINT((" + s10 + "," + s10 + "," + s0 + "));\n" +
                    "#8=IFCCARTESIANPOINT((" + s0 + "," + s10 + "," + s0 + "));\n" +
                    "#10=IFCPOLYLOOP((#1,#2,#3,#4));\n" +
                    "#11=IFCPOLYLOOP((#5,#6,#7,#8));\n" +
                    "#12=IFCFACEBOUND(#10,.T.);\n" +
                    "#13=IFCFACEBOUND(#11,.T.);\n" +
                    "#14=IFCFACE((#12,#13));\n" +
                    "#15=IFCCLOSEDSHELL((#14));\n" +
                    "#16=IFCFACETEDBREP(#15);\n" +
                    Footer;

                IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
                Assert.True(r.Ok, "exp=" + exp + ": " + r.Error);
                DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
                Assert.Equal(8, m.VertexCount);
                Assert.True(m.TriangleCount >= 8, "exp=" + exp + ": expected outer minus hole triangulation, got " + m.TriangleCount);
                int bnd = 0;
                foreach (int eid in m.EdgeIndices()) {
                    if (m.IsBoundaryEdge(eid)) ++bnd;
                }
                Assert.Equal(8, bnd);
            }
        }

        [Fact]
        public void Axis2Placement3D_CollinearAxisAndRefDir_ProducesOrthonormalFrame()
        {
            string ifc = Header +
                "#1=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#2=IFCDIRECTION((1.,2.,3.));\n" +
                "#3=IFCDIRECTION((3.,6.,9.));\n" +
                "#4=IFCAXIS2PLACEMENT3D(#1,#2,#3);\n" +
                "#5=IFCLOCALPLACEMENT($,#4);\n" +
                "#10=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n" +
                "#11=IFCTRIANGULATEDFACESET(#10,$,.F.,((1,2,3)),$);\n" +
                "#12=IFCSHAPEREPRESENTATION($,'Body','Tessellation',(#11));\n" +
                "#13=IFCPRODUCTDEFINITIONSHAPE($,$,(#12));\n" +
                "#14=IFCWALL('g',$,'Collinear',$,$,#5,#13,$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
            Vector3d ex = m.GetVertex(1) - m.GetVertex(0);
            Vector3d ey = m.GetVertex(2) - m.GetVertex(0);
            Assert.True(Math.Abs(ex.Length - 1.0) < 1e-12);
            Assert.True(Math.Abs(ey.Length - 1.0) < 1e-12);
            Assert.True(Math.Abs(ex.Dot(ey)) < 1e-12);
            // Fallback for z=(1,2,3)/sqrt(14) uses AxisX projected orthogonal to z.
            Vector3d z = new Vector3d(1, 2, 3).Normalized;
            Assert.True(Math.Abs(ex.Dot(z)) < 1e-12);
            Vector3d expectedEx = (Vector3d.AxisX - Vector3d.AxisX.Dot(z) * z).Normalized;
            Assert.True((ex - expectedEx).Length < 1e-12);
        }

        [Fact]
        public void PolygonalFaceSet_SkippedDegenerateFace_LeavesNoOrphanVertices()
        {
            string ifc = Header +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(2.,0.,0.),(2.,2.,0.),(0.,2.,0.),(10.,0.,0.),(11.,0.,0.),(12.,0.,0.)));\n" +
                "#2=IFCINDEXEDPOLYGONALFACE((1,2,3,4));\n" +
                "#4=IFCINDEXEDPOLYGONALFACE((5,6,7,6));\n" + // collinear quad -> fails TryTriangulatePlanarFace
                "#10=IFCPOLYGONALFACESET(#1,.F.,(#2,#4),$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.NotEmpty(r.Warnings);
            DMesh3 m = Assert.Single(r.Model.Elements).Mesh;
            Assert.Equal(4, m.VertexCount);
            Assert.Equal(2, m.TriangleCount);
        }

        [Fact]
        public void MapConversion_MultipleEntities_DeterministicFirstWinsWithWarning_AndCtorValidatesScale()
        {
            string ifc = Header +
                "#5=IFCMAPCONVERSION($,$,500.,600.,70.,3.,4.,1.0);\n" +
                "#2=IFCMAPCONVERSION($,$,100.,200.,30.,3.,4.,1.0);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.NotNull(r.Model.MapConversion);
            Assert.Equal(new Vector3d(100.0, 200.0, 30.0), r.Model.MapConversion.OriginOffset);
            Assert.Contains(r.Warnings, w => w.Contains("Multiple IFCMAPCONVERSION"));

            // Non-unit direction (3,4) -> (cos, sin) = (0.6, 0.8)
            Vector3d mapped = r.Model.MapConversion.ToMap(new Vector3d(10, 0, 5));
            Assert.True((mapped - new Vector3d(106.0, 208.0, 35.0)).Length < 1e-12);

            Assert.Throws<ArgumentOutOfRangeException>(() => new IfcMapConversion("EPSG:25832", 0, 0, 0, 1, 0, 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => new IfcMapConversion("EPSG:25832", 0, 0, 0, 1, 0, -2.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => new IfcMapConversion("EPSG:25832", 0, 0, 0, 1, 0, double.NaN));
        }

        [Fact]
        public void Ifc_SkippedUnsupportedShapes_CountedAndNamedInWarnings()
        {
            string ifc = Header +
                "#1=IFCPOLYLINE((#2,#3));\n" +
                "#2=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#3=IFCCARTESIANPOINT((1.,0.,0.));\n" +
                "#4=IFCEXTRUDEDAREASOLID($,$,$,10.);\n" +
                "#5=IFCEXTRUDEDAREASOLID($,$,$,20.);\n" +
                "#6=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#4,#5);\n" +
                "#7=IFCREVOLVEDAREASOLID($,$,$,1.5);\n" +
                "#8=IFCSWEPTDISKSOLID($,0.5,$,0.,1.);\n" +
                "#10=IFCSHAPEREPRESENTATION($,'Axis','Curve2D',(#1));\n" +
                "#11=IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#4,#6));\n" +
                "#12=IFCPRODUCTDEFINITIONSHAPE($,$,(#10,#11));\n" +
                "#13=IFCWALL('guid-skip',$,'SkippedWall',$,$,$,#12,$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.Empty(r.Model.Elements);
            Assert.Contains(r.Warnings, w => w.Contains("IFCEXTRUDEDAREASOLID") && w.Contains("2"));
            Assert.Contains(r.Warnings, w => w.Contains("IFCBOOLEANCLIPPINGRESULT") && w.Contains("1"));
            Assert.Contains(r.Warnings, w => w.Contains("IFCPOLYLINE") && w.Contains("1"));
            Assert.Contains(r.Warnings, w => w.Contains("IFCREVOLVEDAREASOLID") && w.Contains("1"));
            Assert.Contains(r.Warnings, w => w.Contains("IFCSWEPTDISKSOLID") && w.Contains("1"));
        }

        [Fact]
        public void Ifc_MappedItemAndSurfaceModels_ExtractPlacedMeshesAndGuardCycles()
        {
            // Unit box mapped via non-trivial MappingOrigin (1,0,0) and mirrored non-uniform target transform.
            string ifc = Header +
                "#1=IFCCARTESIANPOINTLIST3D(((1.,0.,0.),(2.,0.,0.),(2.,1.,0.),(1.,1.,0.),(1.,0.,1.),(2.,0.,1.),(2.,1.,1.),(1.,1.,1.)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),$);\n" +
                "#3=IFCSHAPEREPRESENTATION($,'Body','Tessellation',(#2));\n" +
                "#4=IFCCARTESIANPOINT((1.,0.,0.));\n" +
                "#5=IFCAXIS2PLACEMENT3D(#4,$,$);\n" +
                "#6=IFCREPRESENTATIONMAP(#5,#3);\n" +
                "#7=IFCCARTESIANPOINT((10.,20.,30.));\n" +
                "#8=IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM($,$,#7,-2.,$,3.,4.);\n" +
                "#9=IFCMAPPEDITEM(#6,#8);\n" +
                "#10=IFCSHAPEREPRESENTATION($,'Body','MappedRepresentation',(#9));\n" +
                "#11=IFCPRODUCTDEFINITIONSHAPE($,$,(#10));\n" +
                "#12=IFCSANITARYTERMINAL('guid-basin',$,'Basin',$,$,$,#11,$,$);\n" +
                // Open shell surface model (single quad, area = 6).
                "#20=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#21=IFCCARTESIANPOINT((2.,0.,0.));\n" +
                "#22=IFCCARTESIANPOINT((2.,3.,0.));\n" +
                "#23=IFCCARTESIANPOINT((0.,3.,0.));\n" +
                "#24=IFCPOLYLOOP((#20,#21,#22,#23));\n" +
                "#25=IFCFACEOUTERBOUND(#24,.T.);\n" +
                "#26=IFCFACE((#25));\n" +
                "#27=IFCOPENSHELL((#26));\n" +
                "#28=IFCSHELLBASEDSURFACEMODEL((#27));\n" +
                "#29=IFCCONNECTEDFACESET((#26));\n" +
                "#30=IFCFACEBASEDSURFACEMODEL((#29));\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.Equal(3, r.Model.Elements.Count);

            // Mapped item: mirrored box (-2 * 3 * 4 = 24 positive volume after winding flip).
            IfcMeshElement basin = r.Model.Elements[0];
            Assert.Equal("IFCSANITARYTERMINAL", basin.IfcType);
            Assert.Equal("Basin", basin.Name);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(basin.Mesh));
            Vector2d va = MeshMeasurements.VolumeArea(basin.Mesh, basin.Mesh.TriangleIndices(), basin.Mesh.GetVertex);
            Assert.True(Math.Abs(va.x - 24.0) < 1e-12, "Expected mirrored mapped volume +24, got " + va.x);
            Assert.True((basin.Mesh.CachedBounds.Min - new Vector3d(8.0, 20.0, 30.0)).Length < 1e-12);
            Assert.True((basin.Mesh.CachedBounds.Max - new Vector3d(10.0, 23.0, 34.0)).Length < 1e-12);

            // ShellBasedSurfaceModel and FaceBasedSurfaceModel.
            Assert.Equal("IFCSHELLBASEDSURFACEMODEL", r.Model.Elements[1].IfcType);
            Assert.Equal(2, r.Model.Elements[1].Mesh.TriangleCount);
            Assert.True(Math.Abs(MeshMeasurements.VolumeArea(r.Model.Elements[1].Mesh, r.Model.Elements[1].Mesh.TriangleIndices(), r.Model.Elements[1].Mesh.GetVertex).y - 6.0) < 1e-12);

            Assert.Equal("IFCFACEBASEDSURFACEMODEL", r.Model.Elements[2].IfcType);
            Assert.Equal(2, r.Model.Elements[2].Mesh.TriangleCount);

            // Cyclic IFCREPRESENTATIONMAP must return CyclicPlacement.
            string cycleIfc = Header +
                "#1=IFCMAPPEDITEM(#2,$);\n" +
                "#2=IFCREPRESENTATIONMAP($,#3);\n" +
                "#3=IFCSHAPEREPRESENTATION($,'Body','MappedRepresentation',(#1));\n" +
                "#4=IFCPRODUCTDEFINITIONSHAPE($,$,(#3));\n" +
                "#5=IFCWALL('g',$,'Cyclic',$,$,$,#4,$);\n" +
                Footer;
            Assert.Equal(IfcStatus.CyclicPlacement, IfcPolygonalReader.ReadString(cycleIfc).Status);
        }

        [Fact]
        public void MappedItem_Depth32BinaryDag_EmptyOrSkippedLeaf_ReturnsLimitExceeded()
        {
            foreach (bool withSkippedLeaf in new[] { false, true }) {
                var sb = new System.Text.StringBuilder();
                sb.Append(Header);
                int leafRepId = 900;
                if (withSkippedLeaf) {
                    sb.Append("#901=IFCEXTRUDEDAREASOLID($,$,$,1.);\n");
                    sb.Append('#').Append(leafRepId).Append("=IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#901));\n");
                } else {
                    sb.Append('#').Append(leafRepId).Append("=IFCSHAPEREPRESENTATION($,'Body','MappedRepresentation',());\n");
                }

                int nextRepId = leafRepId;
                for (int level = 31; level >= 0; --level) {
                    int mapId = 100 + level * 4;
                    int m1 = mapId + 1;
                    int m2 = mapId + 2;
                    int repId = mapId + 3;
                    sb.Append('#').Append(mapId).Append("=IFCREPRESENTATIONMAP($,#").Append(nextRepId).Append(");\n");
                    sb.Append('#').Append(m1).Append("=IFCMAPPEDITEM(#").Append(mapId).Append(",$);\n");
                    sb.Append('#').Append(m2).Append("=IFCMAPPEDITEM(#").Append(mapId).Append(",$);\n");
                    sb.Append('#').Append(repId).Append("=IFCSHAPEREPRESENTATION($,'Body','MappedRepresentation',(#").Append(m1).Append(",#").Append(m2).Append("));\n");
                    nextRepId = repId;
                }
                sb.Append("#1=IFCPRODUCTDEFINITIONSHAPE($,$,(#").Append(nextRepId).Append("));\n");
                sb.Append("#2=IFCWALL('g',$,'Dag',$,$,$,#1,$);\n");
                sb.Append(Footer);

                IfcReadResult r = IfcPolygonalReader.ReadString(
                    sb.ToString(),
                    new IfcReadOptions { MaxEntities = 200, MaxNestingDepth = 64 });
                Assert.Equal(IfcStatus.LimitExceeded, r.Status);
            }
        }

        [Fact]
        public void MappedItem_MixedExponentMirroredNonUniformScale_FlipsWindingCorrectly()
        {
            // Scale = (-1e100, 1e-100, 1e-100) on pre-scaled unit box yields finite [-1,0]x[0,1]x[0,1] with positive volume +1.
            string ifc = Header +
                "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.E-100,0.,0.),(1.E-100,1.E100,0.),(0.,1.E100,0.)," +
                "(0.,0.,1.E100),(1.E-100,0.,1.E100),(1.E-100,1.E100,1.E100),(0.,1.E100,1.E100)));\n" +
                "#2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5)," +
                "(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),$);\n" +
                "#3=IFCSHAPEREPRESENTATION($,'Body','Tessellation',(#2));\n" +
                "#4=IFCREPRESENTATIONMAP($,#3);\n" +
                "#5=IFCDIRECTION((1.,0.,0.));\n" +
                "#6=IFCDIRECTION((0.,1.,0.));\n" +
                "#7=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#8=IFCDIRECTION((0.,0.,1.));\n" +
                "#9=IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM(#5,#6,#7,-1.E100,#8,1.E-100,1.E-100);\n" +
                "#10=IFCMAPPEDITEM(#4,#9);\n" +
                "#11=IFCSHAPEREPRESENTATION($,'Body','MappedRepresentation',(#10));\n" +
                "#12=IFCPRODUCTDEFINITIONSHAPE($,$,(#11));\n" +
                "#13=IFCWALL('g',$,'ExtremeMirror',$,$,$,#12,$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            IfcMeshElement elem = Assert.Single(r.Model.Elements);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(elem.Mesh));
            Vector2d va = MeshMeasurements.VolumeArea(elem.Mesh, elem.Mesh.TriangleIndices(), elem.Mesh.GetVertex);
            Assert.True(Math.Abs(va.x - 1.0) < 1e-12, "Expected volume +1, got " + va.x);
            Assert.True((elem.Mesh.CachedBounds.Min - new Vector3d(-1.0, 0.0, 0.0)).Length < 1e-12);
            Assert.True((elem.Mesh.CachedBounds.Max - new Vector3d(0.0, 1.0, 1.0)).Length < 1e-12);
        }

        [Fact]
        public void ShellBasedSurfaceModel_SkipsConnectedFaceSetWithWarning_AndOverflowLoopSelection()
        {
            string ifc = Header +
                "#1=IFCCARTESIANPOINT((0.,0.,0.));\n" +
                "#2=IFCCARTESIANPOINT((1.,0.,0.));\n" +
                "#3=IFCCARTESIANPOINT((0.,1.,0.));\n" +
                "#4=IFCPOLYLOOP((#1,#2,#3));\n" +
                "#5=IFCFACEOUTERBOUND(#4,.T.);\n" +
                "#6=IFCFACE((#5));\n" +
                "#7=IFCCONNECTEDFACESET((#6));\n" +
                "#8=IFCSHELLBASEDSURFACEMODEL((#7));\n" +
                // Face with no IFCFACEOUTERBOUND: small triangle vs overflowing quad (-1e308 to +1e308).
                "#10=IFCCARTESIANPOINT((-1.E308,-1.E308,0.));\n" +
                "#11=IFCCARTESIANPOINT((1.E308,-1.E308,0.));\n" +
                "#12=IFCCARTESIANPOINT((1.E308,1.E308,0.));\n" +
                "#13=IFCCARTESIANPOINT((-1.E308,1.E308,0.));\n" +
                "#14=IFCPOLYLOOP((#10,#11,#12,#13));\n" +
                "#15=IFCFACEBOUND(#14,.T.);\n" +
                "#16=IFCFACEBOUND(#4,.T.);\n" +
                "#17=IFCFACE((#16,#15));\n" +
                "#18=IFCCONNECTEDFACESET((#17));\n" +
                "#19=IFCFACEBASEDSURFACEMODEL((#18));\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.Contains(r.Warnings, w => w.Contains("IFCCONNECTEDFACESET") && w.Contains("IFCSHELLBASEDSURFACEMODEL"));
            // Shell-based model skipped its only IFCCONNECTEDFACESET, leaving 0 triangles on #8.
            IfcMeshElement shellElem = null;
            IfcMeshElement faceElem = null;
            for (int i = 0; i < r.Model.Elements.Count; ++i) {
                if (r.Model.Elements[i].EntityId == 8) shellElem = r.Model.Elements[i];
                if (r.Model.Elements[i].EntityId == 19) faceElem = r.Model.Elements[i];
            }
            Assert.NotNull(shellElem);
            Assert.Equal(0, shellElem.Mesh.TriangleCount);
            // Face-based model accepted IFCCONNECTEDFACESET without aborting on overflowing loop differences.
            Assert.NotNull(faceElem);
        }

        [Fact]
        public void SkippedRepItems_MoreThan256DistinctTypes_CapsIntoOtherBucket()
        {
            var sb = new System.Text.StringBuilder();
            sb.Append(Header);
            var refs = new System.Text.StringBuilder();
            for (int i = 1; i <= 265; ++i) {
                if (i > 1) refs.Append(',');
                sb.Append('#').Append(i).Append("=IFCCUSTOMSKIP").Append(i).Append("($);\n");
                refs.Append('#').Append(i);
            }
            sb.Append("#500=IFCSHAPEREPRESENTATION($,'Body','Misc',(").Append(refs).Append("));\n");
            sb.Append("#501=IFCPRODUCTDEFINITIONSHAPE($,$,(#500));\n");
            sb.Append("#502=IFCWALL('g',$,'ManySkipped',$,$,$,#501,$);\n");
            sb.Append(Footer);

            IfcReadResult r = IfcPolygonalReader.ReadString(sb.ToString(), new IfcReadOptions { MaxWarnings = 500 });
            Assert.True(r.Ok, r.Error);
            Assert.True(r.Warnings.Count <= 256, "Expected <= 256 distinct skipped warnings, got " + r.Warnings.Count);
            Assert.Contains(r.Warnings, w => w.Contains("'<other>'"));
        }
    }
}
