using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

/// <summary>
/// #2964: does the default MeshTetrahedralization follow its input, what would tell the caller, and what does it cost. One row per mesh:
/// thickness (2 V / A over the diagonal), volume drift against the signed volume, the estimate by area times distance, the vertex distances, times.
/// </summary>
static class HonestProbe
{
    public const string Header = "id,status,input_tris,closed,thickness,tets,time_s,measure_s,drift,shell,winding,winding_s,out_vtx_rel,in_vtx_rel,components,volume_error,surface_distance_rel,topology,judge_s,retries,wrap_tris,missing";

    public static int Run(string[] args)
    {
        var inv = CultureInfo.InvariantCulture; string F(double x) => x.ToString("G5", inv);
        DMesh3 input; string id = args.Length > 2 ? args[2] : args[1];
        if (args[1] == "slab") input = Box(3000, 3000, 35);
        else if (args[1] == "cube") input = Box(1, 1, 1);
        else if (args[1] == "sphere") { var s = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 12 }; s.Generate(); input = s.MakeDMesh(); MergeOf(input); }
        else { input = StandardMeshReader.ReadMergedMesh(args[1]); MergeOf(input); }
        double diag = input.CachedBounds.DiagonalLength;
        var sw = Stopwatch.StartNew();
        bool asShipped = args.Length > 3 && args[3] == "default";        // the library as it is, with its volume limit and finer tries
        var tm = new MeshTetrahedralization(input); if (!asShipped) { tm.MaxVolumeError = 0; tm.RequireSameTopology = false; }
        if (args.Length > 4) { tm.RelativeAlpha = double.Parse(args[3], inv); tm.RelativeOffset = double.Parse(args[4], inv); }
        tm.Compute();
        double secs = sw.Elapsed.TotalSeconds;
        Vector2d va = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex);
        string head = string.Join(",", id, tm.Status, input.TriangleCount, input.IsClosed(), F(2 * Math.Abs(va.x) / va.y / diag));
        if (tm.Result == null) { Console.WriteLine(head + ",0," + F(secs) + ",,,,,,"); return 0; }
        sw.Restart();
        TetMeshFidelity f = TetMeshFidelity.Measure(tm.Result, input);
        double measure = sw.Elapsed.TotalSeconds;
        // the volume between the surfaces, about: every boundary triangle times the mean distance of its corners and its middle to the input
        DMesh3 b = tm.Result.ToSurfaceMesh(); var tree = new DMeshAABBTree3(input, true); double shell = 0, tets = 0;
        double Dist(Vector3d p) { tree.FindNearestTriangleByClosestPoint(p, out double d); return d; }
        var dv = new double[b.MaxVertexID]; foreach (int v in b.VertexIndices()) dv[v] = Dist(b.GetVertex(v));
        foreach (int t in b.TriangleIndices()) { Index3i i = b.GetTriangle(t); shell += b.GetTriArea(t) * (dv[i.a] + dv[i.b] + dv[i.c] + 3 * Dist(b.GetTriCentroid(t))) / 6; }
        foreach (Index4i t in tm.Result.Tets) { Vector3d a = tm.Result.Vertices[t.a]; tets += Math.Abs((tm.Result.Vertices[t.b] - a).Dot((tm.Result.Vertices[t.c] - a).Cross(tm.Result.Vertices[t.d] - a))) / 6; }
        sw.Restart(); double outside = 0;
        tree.FastWindingNumber(tm.Result.Vertices[0]);
        const int N = 4000; int next = 0, hits = 0; double sum = 0;
        foreach (Index4i t in tm.Result.Tets) {
            Vector3d p0 = tm.Result.Vertices[t.a], p1 = tm.Result.Vertices[t.b], p2 = tm.Result.Vertices[t.c], p3 = tm.Result.Vertices[t.d];
            sum += Math.Abs((p1 - p0).Dot((p2 - p0).Cross(p3 - p0))) / 6;
            for (; next < N && (next + 0.5) * tets <= sum * N; ++next) {
                double x = Frac(0.5 + 0.8191725133961645 * next), y = Frac(0.5 + 0.6710436067037893 * next), z = Frac(0.5 + 0.5497004779019703 * next);
                double lo = Math.Min(x, Math.Min(y, z)), hi = Math.Max(x, Math.Max(y, z)), mid = Math.Max(Math.Min(x, y), Math.Min(Math.Max(x, y), z));
                Vector3d q = p0 * lo + p1 * (mid - lo) + p2 * (hi - mid) + p3 * (1 - hi);
                if (Math.Abs(tree.FastWindingNumber(q)) < 0.5) ++hits;
            }
        }
        outside = tets * hits / N;
        double wind = sw.Elapsed.TotalSeconds;
        string Judged()
        {
            sw.Restart(); if (double.IsNaN(f.VolumeError)) f.Judge(tm.Result, input);
            return "," + F(f.VolumeError) + "," + F(f.SurfaceDistance / diag) + "," + f.Topology + "," + F(sw.Elapsed.TotalSeconds) + "," + (tm.Counts.TryGetValue("fidelity_retries", out long n) ? n : 0) + "," + (tm.Wrap?.Result?.TriangleCount ?? 0) + "," + F(f.MissingVolume);
        }
        Console.WriteLine(string.Join(",", head, tm.Result.Tets.Count, F(secs), F(measure), F(f.VolumeDrift), F(shell / Math.Max(tets - shell, 1e-3 * tets)) + "," + F(outside / Math.Max(tets - outside, 1e-3 * tets)) + "," + F(wind),
            F(f.MaxBoundaryVertexToInput / diag), F(f.MaxInputVertexToBoundary / diag), MeshConnectedComponents.Separate(input).Length) + Judged());
        return 0;
    }
    static double Frac(double x) { return x - Math.Floor(x); }
    static void MergeOf(DMesh3 m) { new MergeCoincidentEdges(m).Apply(); }
    static DMesh3 Box(double x, double y, double z) { return new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(x, y, z)) }.Generate().MakeDMesh(); }
}
