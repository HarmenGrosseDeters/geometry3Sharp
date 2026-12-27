using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using g3;
using g3.SharpGLTF;

// Checks the packed geometry3Sharp.SharpGLTF NuGet package contents, dependencies, XML docs, and a round-trip.
static class Program
{
    static readonly byte[] RedPng1x1 =
    {
        0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A,
        0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
        0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
        0x08, 0x06, 0x00, 0x00, 0x00, 0x1F, 0x15, 0xC4,
        0x89, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x44, 0x41,
        0x54, 0x78, 0x9C, 0x63, 0xF8, 0xCF, 0xC0, 0xF0,
        0x1F, 0x00, 0x05, 0x00, 0x01, 0xFF, 0x89, 0x99,
        0x3D, 0x1D, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45,
        0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82
    };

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
            using ZipArchive zip = ZipFile.OpenRead(args[0]);
            string[] entries = zip.Entries.Select(e => e.FullName).ToArray();
            foreach (string expected in new[]
            {
                "lib/net10.0/geometry3Sharp.SharpGLTF.dll", "lib/net10.0/geometry3Sharp.SharpGLTF.xml",
                "lib/netstandard2.0/geometry3Sharp.SharpGLTF.dll", "lib/netstandard2.0/geometry3Sharp.SharpGLTF.xml",
                "README.md", "LICENSE", "THIRD-PARTY-NOTICES.txt"
            })
                check(entries.Contains(expected), "package contains " + expected);

            ZipArchiveEntry nuspec = zip.Entries.First(e => e.FullName.EndsWith(".nuspec", StringComparison.OrdinalIgnoreCase));
            using StreamReader sr = new StreamReader(nuspec.Open());
            string spec = sr.ReadToEnd();
            check(spec.Contains("id=\"geometry3Sharp.Robust\""), "depends on geometry3Sharp.Robust");
            check(spec.Contains("id=\"SharpGLTF.Core\""), "depends on SharpGLTF.Core");
        }

        string asm = typeof(GltfSceneBridge).Assembly.Location;
        Console.WriteLine("geometry3Sharp.SharpGLTF from " + asm);
        check(File.Exists(Path.ChangeExtension(asm, ".xml")), "XML documentation next to the assembly");

        DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
        GltfTextureAsset tex = new GltfTextureAsset("albedo.png", "image/png", RedPng1x1);
        PbrMaterial mat = new PbrMaterial { name = "smoke", MetallicFactor = 0.6f, RoughnessFactor = 0.4f, BaseColorTextureUri = "embedded:0" };
        GltfMeshScene scene = new GltfMeshScene(
            new[] { new GltfSceneNode("box", Frame3d.Identity, box, mat) },
            Vector3d.Zero,
            new[] { mat },
            new[] { tex });

        using MemoryStream ms = new MemoryStream();
        GltfSceneBridge.WriteGlbToStream(scene, ms);
        ms.Position = 0;
        GltfMeshScene loaded = GltfSceneBridge.LoadFromStream(ms);
        check(loaded.Nodes.Count == 1 && loaded.Nodes[0].Mesh.TriangleCount == box.TriangleCount, "GLB round-trip triangle count");
        check(loaded.Materials.Count == 1 && Math.Abs(loaded.Materials[0].MetallicFactor - 0.6f) < 1e-5f, "GLB round-trip PBR material");
        check(loaded.Textures.Count == 1 && loaded.Textures[0].GetBytes().SequenceEqual(RedPng1x1), "GLB round-trip embedded PNG texture");

        return failures == 0 ? 0 : 1;
    }
}
