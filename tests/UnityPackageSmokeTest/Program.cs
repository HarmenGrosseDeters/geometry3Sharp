using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using g3;

// Round-trip a procedural mesh and handedness conversion through the packaged geometry3Sharp.Unity library,
// and check the package contents.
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
                        "lib/net10.0/geometry3Sharp.Unity.dll", "lib/net10.0/geometry3Sharp.Unity.xml",
                        "lib/netstandard2.0/geometry3Sharp.Unity.dll", "lib/netstandard2.0/geometry3Sharp.Unity.xml",
                        "README.md", "LICENSE", "package.json" })
                    check(entries.Contains(expected), "package contains " + expected);

                ZipArchiveEntry manifest = zip.GetEntry("package.json");
                string manifestText = "";
                if (manifest != null)
                {
                    using (Stream ms = manifest.Open())
                    using (var mr = new StreamReader(ms))
                        manifestText = mr.ReadToEnd();
                }
                check(manifestText.Contains("com.geometry3sharp.robust.unity"), "package.json has UPM package name");
                string legacyToken = "gradient" + "space";
                check(manifestText.IndexOf(legacyToken, StringComparison.OrdinalIgnoreCase) < 0, "package.json has no legacy company reference");

                ZipArchiveEntry nuspec = zip.Entries.First(e => e.FullName.EndsWith(".nuspec"));
                string spec;
                using (Stream ns = nuspec.Open())
                using (var nr = new StreamReader(ns))
                    spec = nr.ReadToEnd();
                check(spec.Contains("id=\"geometry3Sharp.Robust\""), "depends on geometry3Sharp.Robust");
                check(!spec.Contains("id=\"UnityEngine"), "no proprietary UnityEngine package dependency");
                check(spec.Contains("<license type=\"expression\">BSL-1.0</license>"), "license expression BSL-1.0");
            }
        }

        string asm = typeof(UnityMeshData).Assembly.Location;
        Console.WriteLine("geometry3Sharp.Unity from " + asm);
        check(File.Exists(Path.ChangeExtension(asm, ".xml")), "XML documentation next to the assembly");

        DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 6 }.Generate().MakeDMesh();
        Vector2d origVA = MeshMeasurements.VolumeArea(sphere, sphere.TriangleIndices(), sphere.GetVertex);

        UnityMeshData meshData = UnityMeshData.FromDMesh3(sphere);
        DMesh3 roundTrip = meshData.ToDMesh3();
        Vector2d rtVA = MeshMeasurements.VolumeArea(roundTrip, roundTrip.TriangleIndices(), roundTrip.GetVertex);

        check(meshData.IndexFormat == UnityIndexFormat.UInt16, "UInt16 index format for sphere");
        check(roundTrip.CheckValidity(false, FailMode.ReturnOnly) && roundTrip.IsClosed(), "round-trip mesh valid and closed");
        check(Math.Abs(origVA.x - rtVA.x) < 1e-4, "round-trip preserves signed volume");

        var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0);
        var v = new Vector3d(1.5, -2.5, 4.0);
        Vector3d lhs = UnityHandedness.ConvertPosition(q * v);
        Vector3d rhs = UnityHandedness.ConvertQuaternion(q) * UnityHandedness.ConvertPosition(v);
        check(lhs.Distance(rhs) < 1e-14, "quaternion conjugation identity");

        return failures == 0 ? 0 : 1;
    }
}
