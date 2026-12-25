using System;
using System.Diagnostics;
using System.Linq;
using g3;

// R5 (docs/internal/perf/BOOLEAN_PHASE_BOUNDS.md section 4): the volume sum of MeshRoundingRepair (VolumeBefore, VolumeAfter: one sum
// each per Apply) as fixed blocks of VolumeBlock triangles summed in parallel and added in block order (signed_volume), against
// the serial sum of MeshMeasurements.VolumeArea (the code before R5), in one process, alternating, on blobs of n triangles.
//   dotnet run --project benchmarks/BooleanComparison -c Release -- volume-ab [edgeVertices,...] [reps]
static class VolumeAB
{
    public static int Run(string[] args)
    {
        int[] evs = args.Length > 0 ? args[0].Split(',').Select(int.Parse).ToArray() : new[] { 130, 290, 500 };
        int reps = args.Length > 1 ? int.Parse(args[1]) : 5;
        Console.WriteLine($"| triangles | blocks | serial VolumeArea ms (min of {reps}) | block sum ms (min of {reps}) | relative difference of the two values |");
        Console.WriteLine("|---:|---:|---:|---:|---:|");
        foreach (int ev in evs) {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = ev, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1 + 0.25 * Math.Sin(5 * p.x + 0.3) * Math.Sin(6 * p.y + 0.7) * Math.Sin(7 * p.z + 1.1);
                m.SetVertex(v, new Vector3d(3, -2, 1) + p * s);
            }
            var repair = new MeshRoundingRepair(m);
            Vector3d c = m.GetBounds().Center;
            // (one call of each first: the times are of compiled code)
            MeshMeasurements.VolumeArea(m, m.TriangleIndices(), (vid) => m.GetVertex(vid) - c);
            repair.signed_volume(c);
            double serial = 0, block = 0;
            long bestSerial = long.MaxValue, bestBlock = long.MaxValue;
            for (int r = 0; r < reps; ++r) {
                var sw = Stopwatch.StartNew();
                serial = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), (vid) => m.GetVertex(vid) - c).x;
                bestSerial = Math.Min(bestSerial, sw.ElapsedMilliseconds);
                sw.Restart();
                block = repair.signed_volume(c);
                bestBlock = Math.Min(bestBlock, sw.ElapsedMilliseconds);
            }
            int blocks = (m.MaxTriangleID + MeshRoundingRepair.VolumeBlock - 1) / MeshRoundingRepair.VolumeBlock;
            Console.WriteLine($"| {m.TriangleCount} | {blocks} | {bestSerial} | {bestBlock} | {Math.Abs(block - serial) / Math.Abs(serial):E1} |");
        }
        return 0;
    }
}
