// Probe for #2655 (never merged): default ArapMeshDeformer against Options.QuasiNewtonHistory = 5 on the same model and motions.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

partial class Program
{
    static void ArapDefaultProbe(DMesh3 mesh, double diag, ulong seed)
    {
        row["arap_probe"] = "qn_default";
        double me = 0; int ne = 0;
        foreach (int e in mesh.EdgeIndices()) { Index2i ev = mesh.GetEdgeV(e); me += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)); ++ne; }
        me /= Math.Max(1, ne);
        bool inputSi = MeshRepairMetrics.HasSelfIntersections(mesh);
        row["input_si"] = inputSi;
        var rng = new Rng(seed);
        var sets = PickHandles(mesh, rng, 6);
        Vector3d c = mesh.GetBounds().Center;
        Matrix3d R = new Quaterniond(rng.Unit(), 20 + 40 * rng.Uniform()).ToRotationMatrix();
        Vector3d tr = rng.Unit() * (0.3 * diag);
        Vector3d dir = rng.Unit();
        var motions = new List<(string name, Dictionary<int, Vector3d> h)>();
        motions.Add(("rigid", sets.SelectMany(x => x).ToDictionary(v => v, v => R * (mesh.GetVertex(v) - c) + c + tr)));
        foreach (var (name, amount) in new[] { ("bend10", 0.1), ("bend30", 0.3) }) {
            var h = new Dictionary<int, Vector3d>();
            foreach (var set in sets) for (int i = 0; i < set.Count; ++i) h[set[i]] = mesh.GetVertex(set[i]) + (i < set.Count / 2 ? Vector3d.Zero : dir * (amount * diag));
            motions.Add((name, h));
        }
        {   // the -x end band stays, the +x end band turns by 90 degrees about the x axis through its centre
            var box = mesh.GetBounds(); double band = 0.12 * box.Width; var rc = new Vector3d(box.Max.x, box.Center.y, box.Center.z);
            var h = new Dictionary<int, Vector3d>();
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (v.x <= box.Min.x + band) h[vid] = v;
                else if (v.x >= box.Max.x - band) { var d = v - rc; h[vid] = rc + new Vector3d(d.x, -d.z, d.y); }
            }
            motions.Add(("twist90", h));
        }
        // warm-up, so that the first arm does not pay for the JIT
        new ArapMeshDeformer(mesh).Compute(motions[0].h); { var w = new ArapMeshDeformer(mesh); w.Options.QuasiNewtonHistory = 5; w.Compute(motions[1].h); }
        bool newFirst = (seed & 1) != 0;
        foreach (var (name, h) in motions) {
            var res = new ArapMeshDeformer.ResultInfo[2];
            foreach (int arm in newFirst ? new[] { 1, 0 } : new[] { 0, 1 }) {
                string t = name + (arm == 0 ? "_old_" : "_new_");
                var d = new ArapMeshDeformer(mesh); if (arm == 1) d.Options.QuasiNewtonHistory = 5;
                var sw = Stopwatch.StartNew(); var r = d.Compute(h); row[t + "ms"] = sw.Elapsed.TotalMilliseconds;
                res[arm] = r;
                row[t + "status"] = r.Status.ToString(); row[t + "it"] = r.Iterations; row[t + "energy"] = r.Energy;
                if (r.Mesh == null) continue;
                double herr = 0; foreach (var kv in h) herr = Math.Max(herr, r.Mesh.GetVertex(kv.Key).Distance(kv.Value));
                row[t + "handle_err"] = herr / diag;
                int flips = 0; foreach (int tid in mesh.TriangleIndices()) if (mesh.GetTriNormal(tid).Dot(r.Mesh.GetTriNormal(tid)) < 0) ++flips;
                row[t + "flips"] = flips / (double)mesh.TriangleCount;
                row[t + "si"] = MeshRepairMetrics.HasSelfIntersections(r.Mesh);
                if (name == "rigid") {
                    double err = 0; foreach (int v in mesh.VertexIndices()) err = Math.Max(err, r.Mesh.GetVertex(v).Distance(R * (mesh.GetVertex(v) - c) + c + tr));
                    row[t + "rigid_err"] = err / diag;
                    if (!(err / diag < 1e-9)) Defect("rigid_canary" + (arm == 0 ? "_old" : "_new"), err / diag);
                }
                if (r.Status != ArapMeshDeformer.Status.Success) Defect((arm == 0 ? "old_" : "new_") + r.Status, 1);
            }
            if (res[0].Mesh != null && res[1].Mesh != null) {
                var dev = mesh.VertexIndices().Select(v => res[0].Mesh.GetVertex(v).Distance(res[1].Mesh.GetVertex(v)) / me).OrderBy(x => x).ToList();
                row[name + "_old_new_p50"] = dev[dev.Count / 2]; row[name + "_old_new_p99"] = dev[(int)(dev.Count * 0.99)]; row[name + "_old_new_max"] = dev[dev.Count - 1];
            }
        }
    }
}
