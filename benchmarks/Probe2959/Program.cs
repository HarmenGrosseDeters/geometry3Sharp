// Probe for #2959 (never merged): H2 (frames) and H4 (time) on real NRW ground points. Prints numbers only, no geometry.
using System;
using System.Linq;
using g3;
using LigniteDesktop;

var w0 = new ScanVolume.Window(324300, 5642300, 256, 4);
double R = 0.4 * w0.Size, exact = w0.Size * w0.Size * 10 + Math.PI / 2 * R * R * 40;
var heap = ScanVolume.SimulateScan((x, y) => 100 + 40 * Math.Max(0, 1 - ((x - 324428) * (x - 324428) + (y - 5642428) * (y - 5642428)) / (R * R)), w0, 0, 7);
var c = ScanVolume.WrapVolume(heap, w0, 90);
Console.WriteLine($"canary heap ok={c.Ok} tris={c.Mesh.TriangleCount} rel_to_exact={(c.Volume - exact) / exact:G3}");
if (!c.Ok || Math.Abs(c.Volume - exact) / exact > 0.005) { Console.WriteLine("RUN INVALID"); return 1; }

foreach (string spec in args) {
    var p = spec.Split(':');                       // file:x0:y0:size:cell
    var scan = ScanVolume.ReadXyzF64(p[0]);
    double x0 = double.Parse(p[1]), y0 = double.Parse(p[2]), size = double.Parse(p[3]), cell = double.Parse(p[4]);
    double datum = Math.Floor(scan.Min(q => q.z)) - 10;
    var rnd = new Random(2959);
    double v0 = 0, worst = 0;
    for (int k = 0; k <= 10; k++) {
        var t = k == 0 ? Vector3d.Zero : new Vector3d(1000 * rnd.NextDouble() - 500, 1000 * rnd.NextDouble() - 500, 100 * rnd.NextDouble() - 50);
        if (k == 10) t = new Vector3d(-x0 - size / 2, -y0 - size / 2, 0);   // window centre at the origin
        var r = ScanVolume.WrapVolume(scan.Select(q => q + t).ToList(), new ScanVolume.Window(x0 + t.x, y0 + t.y, size, cell), datum + t.z);
        if (k == 0) v0 = r.Volume;
        double d = Math.Abs(r.Volume - v0) / v0; worst = Math.Max(worst, d);
        Console.WriteLine($"row| size={size} cell={cell} k={k} points={r.InputPoints} status={r.Status} clean={r.NotClean == ""} tris={r.Mesh?.TriangleCount} wrap_s={r.Seconds:F1} vs_grid={r.RelativeError:G3} vs_utm={d:G3}");
    }
    Console.WriteLine($"row| size={size} cell={cell} worst_frame_diff={worst:G3}");
}
return 0;
