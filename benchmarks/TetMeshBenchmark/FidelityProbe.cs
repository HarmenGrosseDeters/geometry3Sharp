using System;
using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

// #2736 / #2964: how far does MeshTetrahedralization stay from a real input, and at what cost?
//   fidelity <mesh> <id> <relativeAlpha>[d<x>] <relativeOffset>: one row per process (the caller applies the time cap); d<x> sets
//   MaxSurfaceDeviation = diagonal / x (the wrap refined only where the input is far from it)
//   fidelityheader: the CSV header
// Distances are over the whole surfaces (certified upper bound of MeshDeviation, tolerance 1e-4 of the diagonal), both ways, relative to the
// input's bounding box diagonal; drift is TetMeshFidelity.VolumeDrift (NaN: the input is not closed and consistently oriented).
static class FidelityProbe
{
    public const string Header = "id,ra,ro,status,input_tris,tets,time_s,fidelity_s,drift,out_vtx_rel,in_vtx_rel,out_surf_rel,in_surf_rel,mindih_worst,mindih_p1,target_met";

    public static int Run(string[] args)
    {
        var inv = CultureInfo.InvariantCulture;
        string file = args[1], id = args[2];
        string[] alpha = args[3].Split('d');
        double ra = double.Parse(alpha[0], inv), ro = double.Parse(args[4], inv);
        string F(double x) => x.ToString("G6", inv);
        DMesh3 input = StandardMeshReader.ReadMesh(file);
        var sw = Stopwatch.StartNew();
        var tm = new MeshTetrahedralization(input) { RelativeAlpha = ra, RelativeOffset = ro };
        if (alpha.Length > 1) tm.MaxSurfaceDeviation = input.CachedBounds.DiagonalLength / double.Parse(alpha[1], inv);
        tm.Compute();
        double secs = sw.Elapsed.TotalSeconds;
        string head = string.Join(",", id, args[3], F(ro), tm.Status, input.TriangleCount);
        if (tm.Result == null) { Console.WriteLine(head + ",0," + F(secs) + ",,,,,,,,,"); return 0; }
        // the row without the surface distances first: if they run into the time cap, the run itself is still on record
        Console.WriteLine(string.Join(",", head, tm.Result.Tets.Count, F(secs), "", F(tm.Fidelity.VolumeDrift), "", "", "", "",
            F(tm.Targets?.WorstMinDihedral ?? double.NaN), "", tm.Targets?.MinDihedralMet.ToString() ?? ""));
        Console.Out.Flush();
        sw.Restart();
        DMesh3 boundary = tm.Result.ToSurfaceMesh();
        double diag = input.CachedBounds.DiagonalLength;
        double Surface(DMesh3 a, DMesh3 b)
        {
            var d = new MeshDeviation(a, b) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = 1e-4 * diag };
            return d.Compute() ? d.HausdorffUpperBound / diag : double.NaN;
        }
        var fid = tm.Fidelity;
        double outSurf = Surface(boundary, input), inSurf = Surface(input, boundary);
        var q = TetMeshQuality.Measure(tm.Result);
        Console.WriteLine(string.Join(",", head, tm.Result.Tets.Count, F(secs), F(sw.Elapsed.TotalSeconds), F(fid.VolumeDrift),
            F(fid.MaxBoundaryVertexToInput / diag), F(fid.MaxInputVertexToBoundary / diag), F(outSurf), F(inSurf),
            F(q.MinDihedral.Worst), F(q.MinDihedral.Worst1Percent), tm.Targets?.MinDihedralMet.ToString() ?? ""));
        return 0;
    }
}
