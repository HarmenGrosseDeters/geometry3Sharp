using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using g3;
using Godot;

// Smoke check of the packed geometry3Sharp.Godot .nupkg: contents, dependencies, XML doc, and headless round-trip.
static class Program
{
    static int Main(string[] args)
    {
        int failures = 0;
        Action<bool, string> check = (ok, what) =>
        {
            Console.WriteLine((ok ? "ok    " : "FAIL  ") + what);
            if (!ok) failures++;
        };

        if (args.Length > 0)
        {
            using (ZipArchive zip = ZipFile.OpenRead(args[0]))
            {
                string[] entries = zip.Entries.Select(e => e.FullName).ToArray();
                foreach (string expected in new[]
                {
                    "lib/net10.0/geometry3Sharp.Godot.dll",
                    "lib/net10.0/geometry3Sharp.Godot.xml",
                    "README.md",
                    "LICENSE",
                    "THIRD-PARTY-NOTICES.txt"
                })
                {
                    check(entries.Contains(expected), "package contains " + expected);
                }

                ZipArchiveEntry nuspec = zip.Entries.First(e => e.FullName.EndsWith(".nuspec"));
                string spec = new StreamReader(nuspec.Open()).ReadToEnd();
                check(spec.Contains("id=\"geometry3Sharp.Robust\""), "depends on geometry3Sharp.Robust");
                check(spec.Contains("id=\"GodotSharp\""), "depends on GodotSharp");
            }
        }

        string asm = typeof(GodotMeshData).Assembly.Location;
        Console.WriteLine("geometry3Sharp.Godot from " + asm);
        check(File.Exists(Path.ChangeExtension(asm, ".xml")), "XML documentation next to the assembly");

        var offset = new Vector3d(500_000.0, 5_600_000.0, 100.0);
        var mesh = new DMesh3();
        int v0 = mesh.AppendVertex(offset + new Vector3d(0, 0, 0));
        int v1 = mesh.AppendVertex(offset + new Vector3d(1, 0, 0));
        int v2 = mesh.AppendVertex(offset + new Vector3d(0, 1, 0));
        int v3 = mesh.AppendVertex(offset + new Vector3d(0, 0, 1));
        mesh.AppendTriangle(v0, v2, v1);
        mesh.AppendTriangle(v0, v1, v3);
        mesh.AppendTriangle(v1, v2, v3);
        mesh.AppendTriangle(v2, v0, v3);

        GodotMeshData exported = mesh.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset });
        DMesh3 imported = exported.ToDMesh3(new GodotMeshImportOptions { OriginOffset = offset });
        double vol = MeshMeasurements.VolumeArea(imported, imported.TriangleIndices(), vid => imported.GetVertex(vid) - offset).x;
        check(imported.TriangleCount == 4 && Math.Abs(vol - (1.0 / 6.0)) < 1e-12, "DMesh3 round-trip volume=" + vol);

        Vector3[] soup = GodotCollisionData.ToConcaveTriangleSoup(mesh, flipWinding: true, originOffset: offset);
        check(soup.Length == 12, "concave triangle soup length=" + soup.Length);

        Vector2[] poly = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1), new Vector2d(0, 1) }).ToGodot(flipY: true);
        check(poly.Length == 4 && poly[2] == new Vector2(2, -1), "polygon flipY conversion");

        return failures == 0 ? 0 : 1;
    }
}
