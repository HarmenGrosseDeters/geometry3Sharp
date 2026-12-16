using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4, round 12 (#2655): time to target of preconditioned L-BFGS (m=5, 4 halvings) vs Anderson 5, per iteration energy traces.
// Per slow-set motion: reference E* = Anderson 5 with 20000 iterations (capped ~100 s); then 3 repeats of both arms (order alternating) with EnergyTolerance 0, MaxIterations 200, tracing (energy, timestamp) per iteration.
// Recorded per arm: iterations and ms (median of repeats) to reach gap 1e-2, 1e-3, 1e-4 against E* (-1 = not reached within 200 iterations), final gap.
static partial class Program
{
    static readonly HashSet<string> LbSlowSet3 = new HashSet<string> {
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

    static void ArapLb3(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["lb_probe"] = "round14";   // round 13: Anderson only, 2000 iterations, 1 repeat (how long does the incumbent need?)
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
            if (!LbSlowSet3.Contains(id + ":" + name) && Environment.GetEnvironmentVariable("ARAP_LB3_ALL") != "1") continue;
            if (total.Elapsed.TotalSeconds > 760) { row[t + "skip"] = "time"; continue; }
            int cap = Environment.GetEnvironmentVariable("ARAP_LB3_ALL") == "1" ? 60 : 2000;
            var dr = new ArapMeshDeformer(mesh); dr.Options.EnergyTolerance = 0; dr.Options.MaxIterations = 200;
            var sw0 = Stopwatch.StartNew(); var probe = dr.Compute(h); double msPerIter = Math.Max(0.05, sw0.ElapsedMilliseconds / (double)Math.Max(1, probe.Iterations));
            int refIters = (int)Math.Min(20000, Math.Max(200, 40000 / msPerIter));
            var dref = new ArapMeshDeformer(mesh); dref.Options.EnergyTolerance = 0; dref.Options.MaxIterations = refIters;
            var rr = dref.Compute(h); if (rr.Mesh == null) continue;
            row[t + "ref_energy"] = rr.Energy; row[t + "ref_iters"] = refIters; row[t + "ref_status"] = rr.Status.ToString(); row[t + "cap"] = cap;
            int repsDone = 0;
            for (int rep = 0; rep < 3; ++rep) {
                if (rep > 0 && total.Elapsed.TotalSeconds > 560) break;
                foreach (var arm in (rep % 2 == 0 ? new[] { "inc", "lb" } : new[] { "lb", "inc" })) {
                    var d = new ArapMeshDeformer(mesh); d.Options.EnergyTolerance = 0; d.Options.MaxIterations = cap;
                    if (arm == "lb") { d.Options.LbfgsHistory = 5; d.Options.LbfgsHalvings = 4; }
                    var trace = new List<(double energy, long ticks)>(); ArapMeshDeformer.LabTrace = trace; ArapMeshDeformer.LabCounters = new int[4];
                    long start = Stopwatch.GetTimestamp(); var r = d.Compute(h); ArapMeshDeformer.LabTrace = null; var cnt = ArapMeshDeformer.LabCounters; ArapMeshDeformer.LabCounters = null;
                    var idx = new List<int>(); for (int i = 0; i < trace.Count; i += 10) idx.Add(i); if (trace.Count > 0 && idx[idx.Count - 1] != trace.Count - 1) idx.Add(trace.Count - 1);
                    row[t + arm + "_ms_r" + rep] = idx.Select(i => Math.Round((trace[i].ticks - start) * 1000.0 / Stopwatch.Frequency, 2)).ToArray();
                    if (rep == 0) { row[t + arm + "_it"] = idx.ToArray(); row[t + arm + "_e"] = idx.Select(i => trace[i].energy).ToArray(); row[t + arm + "_min_e"] = trace.Min(x => x.energy); row[t + arm + "_final_e"] = r.Energy; row[t + arm + "_status"] = r.Status.ToString(); row[t + arm + "_iters"] = r.Iterations; if (arm == "lb") row[t + "lb_counters"] = cnt; }
                }
                repsDone = rep + 1;
            }
            row[t + "reps"] = repsDone;
        }
    }
}
