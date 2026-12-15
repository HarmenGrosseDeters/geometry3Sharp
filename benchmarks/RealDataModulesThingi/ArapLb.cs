using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4, round 11 (#2655): preconditioned L-BFGS vs the Anderson energy-stop default on the slow set (pre-registration: #2655 comment 7734760394; frozen set: comment 7739560701).
// Per motion: reference E*/pose = Anderson depth 5, no stop, up to 20000 iterations (capped at ~100 s of wall time, cap recorded). Variants (all with the energy stop tol 1e-6, window 5, cap 200 unless noted):
// inc = Anderson 5 (the incumbent), plain = depth 0, lb{m}h{halvings} = L-BFGS history m in {3,5,10} x halvings {0,4}, b50 = Anderson 5 at 50 iterations without stop.
// Recorded per variant: energy, iterations, ms, status, pose deviation from the reference pose (max, p99, median in mean edges) and the exact intersection verdict.
static partial class Program
{
    static readonly HashSet<string> LbSlowSet = new HashSet<string> {
        "110044:demo_bend100",
        "110044:demo_bend45",
        "110044:demo_twist100",
        "113863:mod_bend",
        "118301:demo_bend100",
        "136638:demo_twist100",
        "1620054:demo_twist100",
        "162861:mod_bend",
        "200963:demo_twist100",
        "229599:demo_bend100",
        "229599:demo_bend45",
        "229599:demo_twist100",
        "229599:mod_bend",
        "239191:mod_bend",
        "301915:demo_bend100",
        "301915:demo_bend45",
        "301915:demo_stretch45",
        "301915:demo_twist100",
        "301915:mod_bend",
        "40993:demo_bend100",
        "40993:demo_bend45",
        "41985:demo_twist100",
        "442384:mod_bend",
        "462549:mod_bend",
        "482916:demo_bend100",
        "482916:demo_bend45",
        "49208:demo_bend45",
        "49208:demo_twist100",
        "49208:mod_bend",
        "51009:demo_bend100",
        "51009:demo_bend45",
        "51009:demo_twist100",
        "51009:mod_bend",
        "51011:demo_bend100",
        "51011:demo_bend45",
        "51011:demo_stretch45",
        "51011:demo_twist100",
        "51011:mod_bend",
        "56524:mod_bend",
        "611676:mod_bend",
        "621686:mod_bend",
        "636813:demo_bend100",
        "636813:demo_bend45",
        "636813:mod_bend",
        "650184:demo_bend100",
        "650184:demo_bend45",
        "65604:mod_bend",
        "697218:demo_bend100",
        "69986:demo_twist100",
        "736023:demo_bend100",
        "736023:demo_bend45",
        "777037:mod_bend",
        "816584:demo_bend100",
        "85430:demo_twist100",
        "94146:demo_bend45",
        "99866:mod_bend"
    };

    static void ArapLb(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["lb_probe"] = "round11";
        string id = (string)row["id"];
        bool inputClean = !MeshRepairMetrics.HasSelfIntersections(mesh); row["input_clean"] = inputClean;
        if (!inputClean) { skipped = true; return; }
        double meanEdge = 0; int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; }
        meanEdge /= Math.Max(1, ec);
        var rng = new Rng(seed);
        var handleSets = PickHandles(mesh, rng, 6);
        var motions = new List<(string name, Dictionary<int, Vector3d> h)>();
        {   // the module's bend: half of the 6 handles of each part stay, the others move by a seeded vector of 0.1 of the diagonal
            var h = new Dictionary<int, Vector3d>(); Vector3d disp = rng.Unit() * (0.1 * diag);
            foreach (var set in handleSets) for (int i = 0; i < set.Count; ++i) { Vector3d p = mesh.GetVertex(set[i]); h[set[i]] = i < set.Count / 2 ? p : p + disp; }
            motions.Add(("mod_bend", h));
        }
        {   // DeformDemo: the -x end band stays, the +x end band moves
            var box = mesh.GetBounds(); double span = Math.Max(box.Width, 1e-12), band = 0.12 * span;
            Vector3d rightCenter = new Vector3d(box.Max.x, box.Center.y, box.Center.z);
            foreach (var (name, motion, amount) in new[] { ("demo_bend45", "bend", 0.45), ("demo_bend100", "bend", 1.0), ("demo_twist100", "twist", 1.0), ("demo_stretch45", "stretch", 0.45) }) {
                var h = new Dictionary<int, Vector3d>(); Vector2d rot = new Vector2d(Math.Cos(2 * Math.PI * amount * 0.25), Math.Sin(2 * Math.PI * amount * 0.25));   // (DeformDemo: Shapes.Circle(Amount * 0.25), a turn fraction; 90 degrees at Amount 1)
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    if (v.x <= box.Min.x + band) h[vid] = v;
                    else if (v.x >= box.Max.x - band) {
                        if (motion == "twist") { Vector3d d = v - rightCenter; h[vid] = rightCenter + new Vector3d(d.x, d.y * rot.x - d.z * rot.y, d.y * rot.y + d.z * rot.x); }
                        else if (motion == "stretch") h[vid] = v + new Vector3d(amount * 0.45 * span, 0, 0);
                        else h[vid] = v + new Vector3d(-0.12 * amount * amount * span, 0, amount * 0.45 * span);
                    }
                }
                motions.Add((name, h));
            }
        }



        foreach (var (name, h) in motions) {
            string t = name + "_";
            bool slow = LbSlowSet.Contains(id + ":" + name); row[t + "frozen_slow"] = slow;
            if (total.Elapsed.TotalSeconds > 480) { row[t + "skip"] = "time"; continue; }
            Func<int, int, int, int, double, (ArapMeshDeformer.ResultInfo r, long ms)> Run = (depth, its, lb, halv, tol) => {
                var d = new ArapMeshDeformer(mesh); d.Options.AccelerationDepth = depth; d.Options.MaxIterations = its; d.Options.LbfgsHistory = lb; d.Options.LbfgsHalvings = halv;
                if (tol > 0) { d.Options.EnergyTolerance = tol; d.Options.EnergyWindow = 5; }
                var sw = Stopwatch.StartNew(); var r = d.Compute(h); return (r, sw.ElapsedMilliseconds);
            };
            var inc = Run(5, 200, 0, 0, 1e-6);
            if (inc.r.Mesh == null) { row[t + "inc_status"] = inc.r.Status.ToString(); continue; }
            double msPerIter = Math.Max(0.05, inc.ms / (double)Math.Max(1, inc.r.Iterations));
            int refIters = (int)Math.Min(slow ? 20000 : 3000, Math.Max(200, 100000 / msPerIter));
            var rr = Run(5, refIters, 0, 0, 0); if (rr.r.Mesh == null) { row[t + "ref_status"] = rr.r.Status.ToString(); continue; }
            row[t + "ref_iters"] = refIters; row[t + "ref_status"] = rr.r.Status.ToString(); row[t + "ref_energy"] = rr.r.Energy; row[t + "ref_ms"] = rr.ms;
            row[t + "ref_clean"] = !MeshRepairMetrics.HasSelfIntersections(rr.r.Mesh);
            var variants = new List<(string key, int depth, int its, int lb, int halv, double tol)> { ("inc", 5, 200, 0, 0, 1e-6), ("plain", 0, 200, 0, 0, 1e-6), ("b50", 5, 50, 0, 0, 0) };
            foreach (int m in new[] { 3, 5, 10 }) foreach (int hv in new[] { 0, 4 }) variants.Add(($"lb{m}h{hv}", 5, 200, m, hv, 1e-6));
            foreach (var v in variants) {
                if (total.Elapsed.TotalSeconds > 560) break;
                var x = v.key == "inc" ? inc : Run(v.depth, v.its, v.lb, v.halv, v.tol);
                string k = t + v.key + "_"; row[k + "status"] = x.r.Status.ToString();
                if (x.r.Mesh == null) continue;
                var dev = new List<double>(); foreach (int vid in mesh.VertexIndices()) dev.Add((x.r.Mesh.GetVertex(vid) - rr.r.Mesh.GetVertex(vid)).Length / meanEdge);
                dev.Sort(); row[k + "ms"] = x.ms; row[k + "iters"] = x.r.Iterations; row[k + "energy"] = x.r.Energy;
                row[k + "dev_max"] = dev[dev.Count - 1]; row[k + "dev_p99"] = dev[(int)(0.99 * (dev.Count - 1))]; row[k + "dev_med"] = dev[dev.Count / 2];
                row[k + "clean"] = !MeshRepairMetrics.HasSelfIntersections(x.r.Mesh);
            }
        }
    }
}
