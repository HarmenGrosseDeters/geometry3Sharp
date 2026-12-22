// Library side of the Co3Ne comparison (issue #887): C1, the alpha wrap, and hole filling + repair of an external mesh.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

static class Program
{
    static int Main(string[] args)
    {
        if (args.Length != 3) { Console.Error.WriteLine("usage: c1|wrap|co3ne|co3ne-serial|fill|repair|check|why|selfint|scan <in> <out.obj>"); return 2; }
        string mode = args[0], status;
        DMesh3 result;
        if (mode == "check") {          // the library's own verdict on a mesh
            DMesh3 m = StandardMeshReader.ReadMesh(args[1]);
            Console.WriteLine(MeshRobustRepair.NotCleanReason(m) is { Length: > 0 } why ? why : "clean");
            return 0;
        }
        if (mode == "selfint") {
            Console.WriteLine(MeshRepairMetrics.SelfIntersections(StandardMeshReader.ReadMesh(args[1])));
            return 0;
        }
        if (mode == "why") {
            var pts = File.ReadLines(args[1]).Skip(1).Select(l => l.Split(' ').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray())
                .Select(v => new Vector3d(v[0], v[1], v[2])).ToList();
            var normals = new PointCloudNormals(pts);
            normals.Compute();
            Console.WriteLine(FormattableString.Invariant($"{normals.Status} confident={normals.ConfidentFraction:0.000} escalations={normals.Escalations} {normals.Error}"));
            return 0;
        }
        if (mode == "scan") {      // PointCloudNormals with scanner positions ('-': without); the normals go to <in>.normals
            List<Vector3d> Read(string f) => File.ReadLines(f).Skip(1).Select(l => l.Split(' ').Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray())
                .Select(v => new Vector3d(v[0], v[1], v[2])).ToList();
            var normals = new PointCloudNormals(Read(args[1])) { ScannerPositions = args[2] == "-" ? null : Read(args[2]) };
            var clock = Stopwatch.StartNew();
            normals.Compute();
            if (normals.Normals != null)
                File.WriteAllLines(args[1] + ".normals", normals.Normals.Select(n => FormattableString.Invariant($"{n.x:R} {n.y:R} {n.z:R}")));
            Console.WriteLine(FormattableString.Invariant(
                $"{normals.Status} blocked={(double)normals.BlockedCount / normals.Normals.Length:0.000} confident={normals.ConfidentFraction:0.000} s={clock.Elapsed.TotalSeconds:0.0}"));
            return 0;
        }
        var timer = new Stopwatch();
        if (mode == "fill" || mode == "repair") {
            DMesh3 mesh = StandardMeshReader.ReadMesh(args[1]);
            timer.Start();
            result = Repair(mesh, mode == "repair", out status);
        } else {
            List<Vector3d> points = File.ReadLines(args[1]).Skip(1)
                .Select(l => l.Split(' ').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray())
                .Select(v => new Vector3d(v[0], v[1], v[2])).ToList();
            timer.Start();
            if (mode == "c1") {
                var surface = new PointCloudSurface(points);
                surface.Compute();
                status = surface.Status + " " + string.Join(" ", surface.PhaseMilliseconds.Select(p => p.Key + "=" + p.Value)) + $" nodes={surface.GridNodes}"; result = surface.Result;
            } else if (mode == "co3ne" || mode == "co3ne-serial") {
                result = Co3Ne.Reconstruct(points, 10, mode == "co3ne");
                timer.Stop();
                status = "ok";
            } else {
                var wrap = new MeshAlphaWrap(points);
                wrap.Compute();
                status = wrap.Status.ToString(); result = wrap.Result;
            }
        }
        long ms = timer.ElapsedMilliseconds;
        if (result != null) StandardMeshWriter.WriteMesh(args[2], result, WriteOptions.Defaults);
        Console.WriteLine($"{status};{ms}");
        return 0;
    }

    // fill: MeshAutoRepair (welds coincident edges, drops non-manifold parts, fills holes with Liepa). On an open terrain sheet it
    // closes the outline with a second layer over the whole area: a filled open surface is not the measured one.
    // repair: fill, then MeshRobustRepair if the mesh is still not clean; that step solidifies, so it loses data on open sheets.
    static DMesh3 Repair(DMesh3 mesh, bool robustToo, out string status)
    {
        var repair = new MeshAutoRepair(mesh) { HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa };
        bool ok = repair.Apply();
        status = $"auto {ok}";
        if (!robustToo || MeshRobustRepair.NotCleanReason(mesh) is not { Length: > 0 }) return mesh;
        // second step, on the now closed mesh: resolve what is left (mostly self-intersections)
        var robust = new MeshRobustRepair(new DMesh3(mesh));
        bool done = robust.Apply();
        string after = MeshRobustRepair.NotCleanReason(robust.Mesh);
        status += $" robust {done} {(string.IsNullOrEmpty(after) ? "clean" : after)} {(robust.FallbackReason.Length > 0 ? "[fallback]" : "")}";
        return robust.Mesh;
    }
}
