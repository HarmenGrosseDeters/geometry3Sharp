using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3849, second round: faults planted in the SVG and STL writers that no test noticed
    public class WriterGapTests
    {
        // every kind of object, each at coordinates of its own, written and read back as XML
        [Fact]
        public void Svg_EveryKindOfObjectIsInTheFileWithItsCoordinates()
        {
            var writer = new SVGWriter { FlipY = false };
            var polyline = new PolyLine2d();
            foreach (var p in new[] { new Vector2d(1, 2), new Vector2d(3, 4), new Vector2d(5, 2) }) polyline.AppendVertex(p);
            writer.AddPolyline(polyline);
            var styled = new PolyLine2d();
            foreach (var p in new[] { new Vector2d(7, 8), new Vector2d(9, 10) }) styled.AppendVertex(p);
            writer.AddPolyline(styled, SVGWriter.Style.Outline("red", 2));
            var graph = new DGraph2();
            graph.AppendEdge(graph.AppendVertex(new Vector2d(11, 12)), graph.AppendVertex(new Vector2d(13, 17)));
            writer.AddGraph(graph);
            var complex = new PlanarComplex();
            complex.Add(new Segment2d(new Vector2d(21, 22), new Vector2d(23, 27)));
            complex.Add(new Circle2d(new Vector2d(31, 32), 4));
            complex.Add(new Polygon2DCurve { Polygon = new Polygon2d(new[] { new Vector2d(41, 42), new Vector2d(45, 42), new Vector2d(45, 47) }) });
            writer.AddComplex(complex);

            string path = Path.GetTempFileName();
            XDocument doc;
            try {
                Assert.Equal(IOCode.Ok, writer.Write(path).code);
                doc = XDocument.Load(path);         // (throws on a file that is not well formed)
            } finally { File.Delete(path); }

            List<XElement> Of(string name) => doc.Root.Elements().Where(e => e.Name.LocalName == name).ToList();
            double Number(XElement e, string name) => double.Parse(e.Attribute(name).Value, CultureInfo.InvariantCulture);
            var lines = Of("line").Select(e => (Number(e, "x1"), Number(e, "y1"), Number(e, "x2"), Number(e, "y2"))).ToList();
            Assert.Equal(new[] { (11.0, 12.0, 13.0, 17.0), (21.0, 22.0, 23.0, 27.0) }, lines);
            XElement circle = Assert.Single(Of("circle"));
            Assert.Equal((31.0, 32.0, 4.0), (Number(circle, "cx"), Number(circle, "cy"), Number(circle, "r")));
            string Points(string name) => string.Join(" ", Assert.Single(Of(name)).Attribute("points").Value.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries));
            Assert.Equal(new[] { "1,2 3,4 5,2", "7,8 9,10" },
                Of("polyline").Select(e => string.Join(" ", e.Attribute("points").Value.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))));
            Assert.Equal("41,42 45,42 45,47", Points("polygon"));
        }

        // an ASCII STL file is "solid name", the facets, "endsolid name"
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AsciiStl_EverySolidIsOpenedAndClosed(bool combine)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteBinary = false;
            options.bCombineMeshes = combine;
            var text = new StringWriter();
            Assert.Equal(IOCode.Ok, new STLWriter().Write(text, new List<WriteMesh> { new WriteMesh(box), new WriteMesh(box) }, options).code);
            string[] lines = text.ToString().Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            Assert.StartsWith("solid ", lines[0]);
            Assert.StartsWith("endsolid", lines[lines.Length - 1]);
            int solids = combine ? 1 : 2;
            Assert.Equal(solids, lines.Count(l => l.StartsWith("solid ")));
            Assert.Equal(solids, lines.Count(l => l.StartsWith("endsolid")));
            Assert.Equal(24, lines.Count(l => l.StartsWith("facet normal ")));
        }
    }
}
