// Usage (docs/design/TET_CDT_DESIGN.md section 9, step 0; README.md):
//   TetCdtCensus header                       the CSV header
//   TetCdtCensus row <mesh> [id]              one CSV row (status OK, SKIP_BIG, LOAD_FAIL); G3_CENSUS_MAX_TRIS (default 300000)
//   TetCdtCensus selftest                     the canaries; exit code 0 only if all hold
using System;
using System.Globalization;
using g3;

static class Program
{
    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        System.Threading.Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;
        string mode = args.Length > 0 ? args[0] : "";
        if (mode == "header") { Console.WriteLine(CensusRow.Header); return 0; }
        if (mode == "selftest") return SelfTest.Run();
        if (mode == "row" && args.Length >= 2) return Row(args[1], args.Length > 2 ? args[2] : System.IO.Path.GetFileNameWithoutExtension(args[1]));
        Console.Error.WriteLine("usage: TetCdtCensus header | row <mesh> [id] | selftest");
        return 2;
    }

    static int Row(string path, string id)
    {
        int maxTris = int.TryParse(Environment.GetEnvironmentVariable("G3_CENSUS_MAX_TRIS"), out int m) ? m : 300000;
        DMesh3 mesh;
        try { mesh = StandardMeshReader.ReadMesh(path); }
        catch (Exception) { mesh = null; }
        if (mesh == null || mesh.TriangleCount == 0) { Console.WriteLine(new CensusRow().ToCsv(id, "LOAD_FAIL")); return 0; }
        if (mesh.TriangleCount > maxTris) {
            var big = new CensusRow { Tris = mesh.TriangleCount, Verts = mesh.VertexCount };
            Console.WriteLine(big.ToCsv(id, "SKIP_BIG"));
            return 0;
        }
        Console.WriteLine(CensusCore.Measure(mesh).ToCsv(id, "OK"));
        return 0;
    }
}
