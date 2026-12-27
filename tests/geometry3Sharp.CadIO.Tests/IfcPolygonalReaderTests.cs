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
                "#3=IFCINDEXEDPOLYGONALFACE((1,2,3));\n" + // test plain face too on a shifted plane below
                "#4=IFCCARTESIANPOINTLIST3D(((0.,0.,5.),(2.,0.,5.),(2.,2.,5.),(0.,2.,5.)));\n" +
                "#5=IFCINDEXEDPOLYGONALFACE((1,2,3,4));\n" +
                "#10=IFCPOLYGONALFACESET(#1,.F.,(#2),$);\n" +
                "#11=IFCPOLYGONALFACESET(#4,.F.,(#5),$);\n" +
                Footer;

            IfcReadResult r = IfcPolygonalReader.ReadString(ifc);
            Assert.True(r.Ok, r.Error);
            Assert.Equal(2, r.Model.Elements.Count);

            DMesh3 withVoid = r.Model.Elements[0].Mesh;
            Assert.True(withVoid.TriangleCount >= 8);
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
    }
}
