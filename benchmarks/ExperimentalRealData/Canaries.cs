using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;

static partial class Program
{
    /// <summary>Known cases: procedural inputs whose right answer is certain; plant corrupts the result before the judge.</summary>
    static Verdict RunCanary(string feature, int plant)
    {
        switch (feature) {
            case "tiles": return Tiles(CanaryGrid(), plant);
            case "pad": return Pads(CanaryGrid(8), "canary", plant);
            case "overhang": return Overhang(CanaryHanging(), plant);
            case "layout": return Layout(CanarySphere(), plant);
            case "loop": return Loop(CanarySphere(), plant);
            case "catmull": return Catmull(CanarySphere(), plant);
            case "godot": return GodotData(CanarySphere(), plant);
            case "nesting": return Nesting(new[] { CanarySphere(), CanarySphere(), CanarySphere(), CanarySphere() }.ToList(), plant);
            case "tangents": return Tangents(new Glb(CanaryGlb()), plant);
            case "materials": {
                string path = Path.GetTempFileName();
                try { File.WriteAllBytes(path, CanaryGlb()); return Materials(path, plant); }
                finally { File.Delete(path); }
            }
            default: throw new ArgumentException(feature);
        }
    }

    /// <summary>A textured quad, u along +x and v downwards, as the library's writer writes it (read back by the harness's own reader).</summary>
    static byte[] CanaryGlb()
    {
        var m = new DMesh3(MeshComponents.VertexNormals | MeshComponents.VertexUVs);
        int Add(double x, double y) { var v = new NewVertexInfo(new Vector3d(x, y, 0), Vector3f.AxisZ) { bHaveUV = true, uv = new Vector2f((float)x, (float)(1 - y)) }; return m.AppendVertex(v); }
        int a = Add(0, 0), b = Add(1, 0), c = Add(1, 1), d = Add(0, 1);
        m.AppendTriangle(a, b, c);
        m.AppendTriangle(a, c, d);
        var mat = new PbrMaterial { name = "canary", BaseColorImage = new PbrImageData(new byte[] { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A }, "image/png", "c"), RoughnessFactor = 0.25f };
        var options = WriteOptions.Defaults;
        options.bWriteMaterials = true;
        options.bPerVertexNormals = options.bPerVertexUVs = true;
        var ms = new MemoryStream();
        var r = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { new WriteMesh(m, "q") { Materials = new List<GenericMaterial> { mat } } }, options);
        if (r.code != IOCode.Ok) throw new Exception("canary glb: " + r.message);
        return ms.ToArray();
    }
}
