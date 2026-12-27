using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using g3;

// Smoke test for the packed geometry3Sharp.CadIO NuGet package: verifies contents, dependencies, DXF round-trip, and IFC reading.
static class Program
{
    static int Main(string[] args)
    {
        int failures = 0;
        Action<bool, string> check = (ok, what) => {
            Console.WriteLine((ok ? "ok    " : "FAIL  ") + what);
            if (!ok) failures++;
        };

        if (args.Length > 0) {
            using (ZipArchive zip = ZipFile.OpenRead(args[0])) {
                string[] entries = zip.Entries.Select(e => e.FullName).ToArray();
                foreach (string expected in new[] {
                        "lib/net10.0/geometry3Sharp.CadIO.dll", "lib/net10.0/geometry3Sharp.CadIO.xml",
                        "lib/netstandard2.0/geometry3Sharp.CadIO.dll", "lib/netstandard2.0/geometry3Sharp.CadIO.xml",
                        "README.md", "LICENSE" })
                    check(entries.Contains(expected), "package contains " + expected);
                ZipArchiveEntry nuspec = zip.Entries.First(e => e.FullName.EndsWith(".nuspec"));
                string spec = new StreamReader(nuspec.Open()).ReadToEnd();
                check(spec.Contains("id=\"geometry3Sharp.Robust\""), "depends on geometry3Sharp.Robust");
            }
        }

        string asm = typeof(DxfReader).Assembly.Location;
        Console.WriteLine("geometry3Sharp.CadIO from " + asm);
        check(File.Exists(Path.ChangeExtension(asm, ".xml")), "XML documentation next to the assembly");

        var doc = new DxfDocument();
        var lw = new DxfLwPolyline { IsClosed = true };
        lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 0)));
        lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(4, 0)));
        lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(4, 3)));
        lw.Vertices.Add(new DxfLwPolylineVertex(new Vector2d(0, 3)));
        doc.Entities.Add(lw);

        string dxfText = DxfWriter.WriteToString(doc);
        DxfReadResult dxfRead = DxfReader.ReadString(dxfText);
        DxfConvertResult conv = dxfRead.Ok && dxfRead.Document != null
            ? DxfGeometryConverter.Convert(dxfRead.Document)
            : null;
        check(conv != null && conv.Ok && conv.Polygons.Count == 1 && Math.Abs(conv.Polygons[0].Area - 12.0) < 1e-12,
            "DXF polygon round-trip area=12");

        string ifc =
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n" +
            "#10=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.),(0.,0.,1.),(1.,0.,1.),(1.,1.,1.),(0.,1.,1.)));\n" +
            "#20=IFCTRIANGULATEDFACESET(#10,$,.T.,((1,4,3),(1,3,2),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(4,8,7),(4,7,3),(1,5,8),(1,8,4),(2,3,7),(2,7,6)),$);\n" +
            "ENDSEC;\nEND-ISO-10303-21;\n";
        IfcReadResult ifcRead = IfcPolygonalReader.ReadString(ifc);
        bool ifcBoxOk = ifcRead.Ok && ifcRead.Model != null && ifcRead.Model.Elements.Count == 1;
        if (ifcBoxOk) {
            DMesh3 m = ifcRead.Model.Elements[0].Mesh;
            double vol = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            ifcBoxOk = m.TriangleCount == 12 && m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly) && Math.Abs(vol - 1.0) < 1e-12;
        }
        check(ifcBoxOk, "IFC triangulated box closed, valid, oriented, volume=1");

        return failures == 0 ? 0 : 1;
    }
}
