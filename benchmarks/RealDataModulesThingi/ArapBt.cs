using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Research track 4 (branch measurement of #2727): ArapMeshDeformer.CheckSelfIntersections and BacktrackToClean on the motions of the #2708 measurement
// (module bend, DeformDemo bend 0.45 / 1.0, twist, stretch), plus a drag: the same motion in K = 8 equal steps with warm starts, checked after every step.
// Every Clean verdict is verified by an independent MeshRepairMetrics.HasSelfIntersections of the returned mesh.
static partial class Program
{
    const int DragSteps = 8;

    static void ArapBt(DMesh3 mesh, double diag, ulong seed)
    {
        var total = Stopwatch.StartNew();
        row["bt_canary"] = BtCanary();
        bool inputClean = !MeshRepairMetrics.HasSelfIntersections(mesh); row["input_clean"] = inputClean;
        if (!inputClean) { skipped = true; return; }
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
            if (total.Elapsed.TotalSeconds > 650) { row[t + "skip"] = "time"; continue; }
            var sw = Stopwatch.StartNew();
            var plain = new ArapMeshDeformer(mesh).Compute(h); row[t + "ms_plain"] = sw.ElapsedMilliseconds; row[t + "status"] = plain.Status.ToString();
            if (plain.Mesh == null) continue;
            var dc = new ArapMeshDeformer(mesh); dc.Options.CheckSelfIntersections = true;
            sw.Restart(); var rc = dc.Compute(h); row[t + "ms_check"] = sw.ElapsedMilliseconds; row[t + "verdict"] = rc.SelfIntersections.ToString();
            row[t + "vfy_si"] = MeshRepairMetrics.HasSelfIntersections(rc.Mesh);
            row[t + "same_bits"] = SameBits(plain.Mesh, rc.Mesh);
            if (rc.SelfIntersections == ArapMeshDeformer.SelfIntersectionStatus.Intersects) {
                var db = new ArapMeshDeformer(mesh); db.Options.BacktrackToClean = true;
                sw.Restart(); var rb = db.Compute(h); row[t + "bt_ms"] = sw.ElapsedMilliseconds;
                row[t + "bt_status"] = rb.Status.ToString(); row[t + "bt_verdict"] = rb.SelfIntersections.ToString(); row[t + "bt_fraction"] = rb.HandleFraction;
                row[t + "bt_vfy_si"] = rb.Mesh != null && MeshRepairMetrics.HasSelfIntersections(rb.Mesh);
            }
            if (total.Elapsed.TotalSeconds > 650) { row[t + "drag"] = "not run (time)"; continue; }
            // drag: K equal steps (the displacement of every handle from its rest position times k / K), warm start from the previous result, check after every step
            var dd = new ArapMeshDeformer(mesh); dd.Options.CheckSelfIntersections = true;
            var prep = dd.Prepare(h.Keys); Dictionary<int, Vector3d> prev = null; int clean = 0; string last = "";
            sw.Restart();
            for (int k = 1; k <= DragSteps; ++k) {
                var target = new Dictionary<int, Vector3d>(h.Count);
                foreach (var kv in h) { Vector3d r = mesh.GetVertex(kv.Key); target[kv.Key] = r + ((double)k / DragSteps) * (kv.Value - r); }
                var rs = dd.Solve(prep, target, prev);
                last = rs.Status.ToString();
                if (rs.Mesh == null || rs.SelfIntersections != ArapMeshDeformer.SelfIntersectionStatus.Clean) break;
                ++clean; prev = new Dictionary<int, Vector3d>(); foreach (int v in rs.Mesh.VertexIndices()) prev[v] = rs.Mesh.GetVertex(v);
            }
            row[t + "drag_ms"] = sw.ElapsedMilliseconds; row[t + "drag_clean_steps"] = clean; row[t + "drag_last_status"] = last;
        }
    }

    static bool SameBits(DMesh3 a, DMesh3 b)
    {
        if (a.MaxVertexID != b.MaxVertexID) return false;
        foreach (int v in a.VertexIndices()) {
            Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
            if (BitConverter.DoubleToInt64Bits(p.x) != BitConverter.DoubleToInt64Bits(q.x) || BitConverter.DoubleToInt64Bits(p.y) != BitConverter.DoubleToInt64Bits(q.y) || BitConverter.DoubleToInt64Bits(p.z) != BitConverter.DoubleToInt64Bits(q.z)) return false;
        }
        return true;
    }

    // canary: two cubes, the first translated through the second. The check must say Intersects, the independent check must agree, the mesh must equal the
    // unchecked one, backtracking must reach exactly 42/64 (the fraction pinned by the unit test), and a small shift must be Clean.
    static string BtCanary()
    {
        DMesh3 Cubes(out double gap)
        {
            var g = new GridBox3Generator { EdgeVertices = 4 }; g.Generate(); DMesh3 a = g.MakeDMesh();
            var g2 = new GridBox3Generator { EdgeVertices = 4 }; g2.Generate(); DMesh3 b = g2.MakeDMesh();
            double width = a.GetBounds().Width; MeshTransforms.Translate(b, new Vector3d(2 * width, 0, 0));
            gap = b.GetBounds().Min.x - a.GetBounds().Max.x; MeshEditor.Append(a, b); return a;
        }
        Dictionary<int, Vector3d> Hs(DMesh3 m, double s) { int na = m.VertexCount / 2; var h = new Dictionary<int, Vector3d>(); for (int v = 0; v < na; ++v) h[v] = m.GetVertex(v) + new Vector3d(s, 0, 0); foreach (int v in m.VertexIndices().Where(v => v >= na).Take(8)) h[v] = m.GetVertex(v); return h; }
        var cubes = Cubes(out double gap);
        var plain = new ArapMeshDeformer(cubes).Compute(Hs(cubes, 1.5 * gap));
        var d = new ArapMeshDeformer(cubes); d.Options.CheckSelfIntersections = true; var rc = d.Compute(Hs(cubes, 1.5 * gap));
        var db = new ArapMeshDeformer(cubes); db.Options.BacktrackToClean = true; var rb = db.Compute(Hs(cubes, 1.5 * gap));
        var small = new ArapMeshDeformer(cubes); small.Options.CheckSelfIntersections = true; var rs = small.Compute(Hs(cubes, 0.3 * gap));
        bool ok = rc.SelfIntersections == ArapMeshDeformer.SelfIntersectionStatus.Intersects && MeshRepairMetrics.HasSelfIntersections(rc.Mesh) && SameBits(plain.Mesh, rc.Mesh)
            && rb.HandleFraction == 42.0 / 64 && !MeshRepairMetrics.HasSelfIntersections(rb.Mesh) && rs.SelfIntersections == ArapMeshDeformer.SelfIntersectionStatus.Clean;
        string res = ok ? "ok" : $"FAILED check={rc.SelfIntersections} fraction={rb.HandleFraction} small={rs.SelfIntersections}";
        if (!ok) Defect("bt_canary_failed", 1);
        return res;
    }
}
