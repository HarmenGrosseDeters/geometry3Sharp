using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace RoundingLeftoversG8
{
    /// <summary>Step 1 of the real-leftover study (#3913): what blocks the cure, per cluster of defects.</summary>
    public static partial class HybridCurePrototype
    {
        public static int RunCensus(string[] args)
        {
            string specs = null, dir = null, only = null;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specs = args[++i];
                else if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--only") only = args[++i];
            }
            foreach (var (_, spec) in PrototypeBenchmarks.LoadSpecs(specs, null, only)) {
                var o = Generators.Execute(spec, thingiDir: dir);
                if (o.Repair == null) { Console.WriteLine($"{spec.Id} NO_REPAIR {o.Note}"); continue; }
                Census(spec.Id, o);
            }
            return 0;
        }

        /// <summary>The boolean again with one limit of the library lifted (or one existing switch on).</summary>
        public static int RunLibraryLifts(string[] args)
        {
            string specs = null, dir = null, only = null, lift = "none", save = null; double sec = 100;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specs = args[++i];
                else if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--only") only = args[++i];
                else if (args[i] == "--lift") lift = args[++i];
                else if (args[i] == "--save") save = args[++i];
                else if (args[i] == "--sec") sec = double.Parse(args[++i]);
            }
            Generators.RealTimeoutSeconds = sec;
            foreach (string l in lift.Split(',')) {
                Generators.BeforeCompute = b => {
                    if (l == "retry3") b.RoundingRetryOrders = 3;
                    else if (l == "work20") { b.RoundingMaxPairTests *= 20; b.RoundingPairTestsDefectScale *= 20; }
                    else if (l == "work100") { b.RoundingMaxPairTests *= 100; b.RoundingPairTestsDefectScale *= 100; }
                    else if (l == "bound10") b.RoundingMaxDisplacement *= 10;
                    else if (l == "bound100") b.RoundingMaxDisplacement *= 100;
                    else if (l == "noconflict") b.RoundingConflictSearch = false;
                };
                foreach (var (_, spec) in PrototypeBenchmarks.LoadSpecs(specs, null, only)) {
                    var o = Generators.Execute(spec, thingiDir: dir, computeRaw: save != null);
                    if (l == "again" && o.Repair != null) {
                        // what a user can do today: the self-union of the marked result, once or twice more
                        DMesh3 m = o.BoolOp.Result; var line = new List<string>();
                        for (int k = 0; k < 2; ++k) {
                            var b = new ExactMeshBoolean(new DMesh3(m), new DMesh3(), ExactMeshBoolean.Operations.Union) { RoundingConflictSearch = true, AllowOpenMeshes = true, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
                            var sw = System.Diagnostics.Stopwatch.StartNew(); b.Compute(); var r = b.Rounding;
                            line.Add(r == null ? b.Status.ToString() : $"clean={r.IsClean} I={r.RemainingIntersections} D={r.RemainingDegenerate} FC={r.RemainingFalseContacts} T={r.Mesh.TriangleCount} drift/bound={r.MaxDrift / r.MaxLength:G3} {sw.Elapsed.TotalSeconds:F1}s");
                            var again = r == null ? null : RepairSnapshot.Extract(r).PointIdF;
                            if (r != null && save != null) SaveForAudit(System.IO.Path.Combine(save, $"{spec.Id}_again{k + 1}.txt"), RepairSnapshot.Extract(o.Repair), r.Mesh, o.RawBeforeRepair, v => 1000000000 + again(v));
                            if (r == null || r.IsClean) break;
                            m = b.Result;
                        }
                        Console.WriteLine($"{spec.Id} again: before D={o.Degenerate} I={o.Intersections} FC={o.FalseContacts} T={o.FullTriangles} | " + string.Join(" | ", line)); Console.Out.Flush();
                        continue;
                    }
                    Console.WriteLine($"{spec.Id} {l}: clean={o.IsClean} defects={o.HasGeometricDefect} I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} rem={o.Repair?.RemovedResolvable} limit={o.EvalLimitReached} drift/bound={o.MaxDrift / o.MaxLength:G3} T={o.FullTriangles} {o.BooleanWithRepairMs / 1000:F1}s {o.Note}");
                    Console.Out.Flush();
                }
            }
            return 0;
        }

        /// <summary>The frozen prototype with one of its limits lifted; every cluster is tried, also after one that failed.</summary>
        public static int RunPrototypeLifts(string[] args)
        {
            string specs = null, dir = null, only = null, lift = "none", save = null; bool verbose = false; int first = 0, last = int.MaxValue;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specs = args[++i];
                else if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--only") only = args[++i];
                else if (args[i] == "--lift") lift = args[++i];
                else if (args[i] == "--save") save = args[++i];
                else if (args[i] == "--verbose") verbose = true;
                else if (args[i] == "--clusters") { var r = args[++i].Split(':'); first = int.Parse(r[0]); last = int.Parse(r[1]); }
            }
            foreach (var (_, spec) in PrototypeBenchmarks.LoadSpecs(specs, null, only)) {
                var o = Generators.Execute(spec, thingiDir: dir, computeRaw: save != null);
                foreach (string l in lift.Split(',')) {
                    var rows = new List<ClusterReport>();
                    var lim = new PrototypeLimits { KeepGoing = true, FirstCluster = first, LastCluster = last, OnCluster = r => { rows.Add(r); if (rows.Count <= 60 && verbose) Console.Error.WriteLine($"  {spec.Id} {l} #{rows.Count} {r.Outcome} {r.Triangles}t {r.Locked}lk {r.Evals}ev"); } };
                    // what the frozen prototype counts per mesh is counted per cluster here, so that a cluster does not starve the next
                    lim.Stage2MaxTotalEvalsPerMesh = int.MaxValue / 4;
                    RepairSnapshot.DistanceFactor = 1; ExactVerifier.OpenBoundaryFreedom = 0;
                    foreach (string x in l.Split('+')) {
                        if (x == "lock") { lim.LiftBoundaryLock = true; lim.AllowContactSeparation = false; ExactVerifier.OpenBoundaryFreedom = 1; }
                        else if (x == "size") { lim.Stage2MaxClusterActiveTris = 100000; lim.Stage2MaxClusters = 100000; }
                        else if (x == "order") lim.IgnoreContactOrderOfOpenSheets = true;
                        else if (x == "dist10") RepairSnapshot.DistanceFactor = 10;
                        else if (x == "dist100") RepairSnapshot.DistanceFactor = 100;
                        else if (x == "search") {
                            lim.Stage2MaxSweepEvalsPerTier *= 10; lim.Stage2MaxTier1aEvals *= 10; lim.Stage2MaxTier1bEvals *= 10; lim.Stage2MaxTier2Evals *= 10;
                            lim.Stage2MaxHomotopySolveEvals *= 10; lim.Stage2MaxHomotopyShrinkEvals *= 10; lim.Stage1MaxTotalSteps *= 10; lim.Stage1MaxCandidateChecks *= 10; lim.Stage1MaxMoveLookaheadChecks *= 10;
                        }
                    }
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    var res = new PrototypeRunResult();
                    var snap = RepairSnapshot.Extract(o.Repair);
                    var moves = RunStage2VertexMoves(new DMesh3(snap.OrigMesh, false), snap, null, null, null, lim, res, lim.Stage2MaxTotalEvalsPerMesh, out bool all);
                    string check = "";
                    if (all) { var v = ExactVerifier.VerifyCureOnFullMesh(o, new CureEdit { MovedVertices = moves }, true); check = (v.Clean ? "CLEAN" : v.FailureReason) + $" largest move {v.MaxVertexDisplacement / snap.MaxLengthC.Max():G3} limits, drift {v.MaxD1Ratio:G3}, open curve {v.BoundaryCurveDrift / snap.MaxLengthC.Max():G3}, seams {(SeamsMatched(snap, moves) ? "matched" : "TORN")}";
                        if (save != null) { var after = new DMesh3(snap.OrigMesh, false); foreach (var kv in moves) after.SetVertex(kv.Key, kv.Value); SaveForAudit(System.IO.Path.Combine(save, spec.Id + "_" + l + ".txt"), snap, after, o.RawBeforeRepair); } }
                    Console.WriteLine($"{spec.Id} {l}: cured {rows.Count(r => r.Outcome == "cured")} of {rows.Count}{(rows.Count == 0 ? " (more groups than the limit)" : "")} | {string.Join(", ", rows.GroupBy(r => r.Outcome).Select(g => $"{g.Key} {g.Count()} [{string.Join(" ", g.Take(12).Select(r => $"{r.Triangles}t/{r.Locked}lk/{r.Evals}ev"))}]"))} | {sw.Elapsed.TotalSeconds:F0}s {check}");
                    Console.Out.Flush();
                }
            }
            return 0;
        }

        /// <summary>One cluster in full: its triangles by exact point, and the corners in units of the distance limit.</summary>
        public static int RunDump(string[] args)
        {
            string specs = null, dir = null, only = null; int which = 0;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specs = args[++i];
                else if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--only") only = args[++i];
                else if (args[i] == "--cluster") which = int.Parse(args[++i]);
            }
            foreach (var (_, spec) in PrototypeBenchmarks.LoadSpecs(specs, null, only)) {
                var o = Generators.Execute(spec, thingiDir: dir);
                var snap = RepairSnapshot.Extract(o.Repair); DMesh3 m = snap.OrigMesh; double ml = snap.MaxLengthC.Max();
                var scan = ScanDefects(m, snap, null);
                var cl = DefectClusters(m, scan, ml, 2.0)[which];
                var pts = new HashSet<Vector3d>(cl.SelectMany(t => { var tv = m.GetTriangle(t); return new[] { tv.a, tv.b, tv.c }; }).Select(v => ExactVerifier.NormPos(m.GetVertex(v))));
                var tris = m.TriangleIndices().Where(t => { var tv = m.GetTriangle(t); return pts.Contains(ExactVerifier.NormPos(m.GetVertex(tv.a))) || pts.Contains(ExactVerifier.NormPos(m.GetVertex(tv.b))) || pts.Contains(ExactVerifier.NormPos(m.GetVertex(tv.c))); }).ToList();
                var name = new Dictionary<int, string>(); var o0 = pts.First();
                string N(int v) { int p = snap.PointIdF(v); if (!name.ContainsKey(p)) name[p] = "P" + name.Count; return name[p] + "." + v; }
                foreach (int t in tris) {
                    var tv = m.GetTriangle(t); var te = m.GetTriEdges(t); double ar = m.GetTriArea(t) / snap.AreaEpsC.Max();
                    Console.WriteLine($"t{t}{(cl.Contains(t) ? "*" : " ")} {N(tv.a)} {N(tv.b)} {N(tv.c)} area/eps {ar:G3} open {string.Join("", Enumerable.Range(0, 3).Select(k => m.IsBoundaryEdge(te[k]) ? "1" : "0"))}{(scan.Degenerates.Contains(t) ? " DEG" : "")}{(scan.Intersections.Any(p => p.a == t || p.b == t) ? " CROSS " + string.Join(",", scan.Intersections.Where(p => p.a == t || p.b == t).Select(p => p.a == t ? p.b : p.a)) : "")}");
                }
                foreach (int v in tris.SelectMany(t => { var tv = m.GetTriangle(t); return new[] { tv.a, tv.b, tv.c }; }).Distinct().OrderBy(v => name[snap.PointIdF(v)])) {
                    var d = (m.GetVertex(v) - o0) / ml; Console.WriteLine($"{N(v)} ({d.x:G6} {d.y:G6} {d.z:G6}){(scan.FalseContactVerts.Contains(v) ? " FALSE CONTACT" : "")}{(m.IsBoundaryVertex(v) ? " open" : "")}{(snap.FixedVertexF(v) ? " input corner" : "")}");
                }
            }
            return 0;
        }

        /// <summary>Every exact point that was at one position still is: no seam between the sheets of the mesh opens.</summary>
        static bool SeamsMatched(RepairSnapshot snap, Dictionary<int, Vector3d> moves)
        {
            var at = new Dictionary<int, (Vector3d Before, Vector3d After)>();
            foreach (int v in snap.OrigMesh.VertexIndices()) {
                if (snap.OrigMesh.GetVtxEdgeCount(v) == 0) continue;
                Vector3d b = snap.OrigMesh.GetVertex(v), a = moves.TryGetValue(v, out var q) ? q : b;
                if (!at.TryAdd(snap.PointIdF(v), (b, a)) && at[snap.PointIdF(v)].Before == b && at[snap.PointIdF(v)].After != a) return false;
            }
            return true;
        }

        /// <summary>The mesh before and after and the unrepaired rounded result, with all bits, for the separate audit (a temporary folder, never committed).</summary>
        internal static void SaveForAudit(string path, RepairSnapshot snap, DMesh3 after, DMesh3 raw, Func<int, int> afterId = null)
        {
            string H(Vector3d p) => $"{BitConverter.DoubleToInt64Bits(p.x):x} {BitConverter.DoubleToInt64Bits(p.y):x} {BitConverter.DoubleToInt64Bits(p.z):x}";
            using var w = new System.IO.StreamWriter(path);
            w.WriteLine($"limit {snap.MaxLengthC.Max():R} area {snap.AreaEpsC.Max():R}");
            void Mesh(string tag, DMesh3 m, Func<int, int> id) {
                foreach (int v in m.VertexIndices()) if (m.GetVtxEdgeCount(v) > 0) w.WriteLine($"{tag}v {v} {id(v)} {H(m.GetVertex(v))}");
                foreach (int t in m.TriangleIndices()) { var tv = m.GetTriangle(t); w.WriteLine($"{tag}t {tv.a} {tv.b} {tv.c}"); }
            }
            Mesh("b", snap.OrigMesh, snap.PointIdF); Mesh("a", after, afterId ?? snap.PointIdF); if (raw != null) Mesh("r", raw, _ => -1);
        }

        static void Census(string id, RunOutcome o)
        {
            var snap = RepairSnapshot.Extract(o.Repair);
            DMesh3 m = snap.OrigMesh;
            var scan = ScanDefects(m, snap, null);
            var locked = new HashSet<int>(snap.InputBoundary.Keys);
            foreach (int e in m.BoundaryEdgeIndices()) { var ev = m.GetEdgeV(e); locked.Add(ev.a); locked.Add(ev.b); }
            var posV = new Dictionary<Vector3d, List<int>>();
            foreach (int v in m.VertexIndices()) {
                if (m.GetVtxEdgeCount(v) == 0) continue;
                var k = ExactVerifier.NormPos(m.GetVertex(v));
                if (!posV.TryGetValue(k, out var l)) posV[k] = l = new List<int>(1);
                l.Add(v);
            }
            double ml = snap.MaxLengthC.Max(), diag = MeshRepairMetrics.TriangleBounds(m).DiagonalLength;
            var clusters = DefectClusters(m, scan, ml, 2.0);
            Console.WriteLine($"== {id} T={m.TriangleCount} closed={m.IsClosed()} bndEdges={m.BoundaryEdgeIndices().Count()} I={scan.Intersections.Count} D={scan.Degenerates.Count} FC={scan.FalseContactGroups} CC={scan.CrossedContactEdgeCount} ml={ml:G3} ml/diag={ml / diag:G3} clusters={clusters.Count} limit={o.EvalLimitReached} areaEps/ml^2={snap.AreaEpsC.Max() / (ml * ml):G3}");
            // the open edges by what they are in the exact result: a rim (one triangle), or a seam that the mesh stores once per sheet
            var use = new Dictionary<(int, int), int>();
            (int, int) Key(int p, int q) { p = snap.PointIdF(p); q = snap.PointIdF(q); return p < q ? (p, q) : (q, p); }
            foreach (int t in m.TriangleIndices()) { var tv = m.GetTriangle(t); for (int k = 0; k < 3; ++k) { var key = Key(tv[k], tv[(k + 1) % 3]); use.TryGetValue(key, out int n); use[key] = n + 1; } }
            int Sheets(int e) { var ev = m.GetEdgeV(e); return use[Key(ev.a, ev.b)]; }
            var bnd = m.BoundaryEdgeIndices().ToList();
            Console.WriteLine($"  open edges: rim {bnd.Count(e => Sheets(e) == 1)}, seam {bnd.Count(e => Sheets(e) > 1)} ({string.Join(" ", bnd.GroupBy(Sheets).OrderBy(g => g.Key).Select(g => $"{g.Key} sheets: {g.Count()}"))})");
            var rimPoint = new HashSet<int>(bnd.Where(e => Sheets(e) == 1).SelectMany(e => { var ev = m.GetEdgeV(e); return new[] { snap.PointIdF(ev.a), snap.PointIdF(ev.b) }; }));
            int ci = 0;
            foreach (var cl in clusters.Take(60)) {
                var set = new HashSet<int>(cl);
                int I = scan.Intersections.Count(p => set.Contains(p.a)), D = cl.Count(scan.Degenerates.Contains);
                var vs = new HashSet<int>(cl.SelectMany(t => { var tv = m.GetTriangle(t); return new[] { tv.a, tv.b, tv.c }; }));
                foreach (int v in vs.ToArray()) foreach (int u in posV[ExactVerifier.NormPos(m.GetVertex(v))]) vs.Add(u);
                int rim = vs.Count(v => rimPoint.Contains(snap.PointIdF(v))), lk = vs.Count(locked.Contains), fx = vs.Count(v => snap.FixedVertexF != null && snap.FixedVertexF(v));
                int fc = vs.Where(scan.FalseContactVerts.Contains).Select(v => ExactVerifier.NormPos(m.GetVertex(v))).Distinct().Count();
                int contact = vs.Count(v => posV[ExactVerifier.NormPos(m.GetVertex(v))].Count > 1);
                double room = double.MaxValue, roomMax = 0;
                foreach (int t in cl) {
                    var tv = m.GetTriangle(t);
                    double b = snap.RefCarry[t] + Math.Max(m.GetVertex(tv.a).Distance(snap.RefAnchor[3 * t]), Math.Max(m.GetVertex(tv.b).Distance(snap.RefAnchor[3 * t + 1]), m.GetVertex(tv.c).Distance(snap.RefAnchor[3 * t + 2])));
                    double r = 1 - b / ml; room = Math.Min(room, r); roomMax = Math.Max(roomMax, r);
                }
                var box = AxisAlignedBox3d.Empty; foreach (int v in vs) box.Contain(m.GetVertex(v));
                var star = new HashSet<int>(); foreach (int v in vs) foreach (int t in m.VtxTrianglesItr(v)) star.Add(t);
                // how the small triangles look: shortest edge and height in units of ml
                string tri = string.Join(" ", cl.Where(scan.Degenerates.Contains).Take(4).Select(t => {
                    var tv = m.GetTriangle(t); Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                    var el = new[] { a.Distance(b), b.Distance(c), c.Distance(a) }.OrderBy(x => x).ToArray(); double ar = 0.5 * (b - a).Cross(c - a).Length;
                    int bnd = 0; for (int k = 0; k < 3; ++k) if (m.IsBoundaryEdge(m.GetTriEdges(t)[k])) bnd++;
                    return $"[e {el[0] / ml:G2} {el[1] / ml:G2} {el[2] / ml:G2} A/eps {ar / snap.AreaEpsC[snap.ComponentOf[tv.a]]:G2} be{bnd} lk{new[] { tv.a, tv.b, tv.c }.Count(locked.Contains)}]";
                }));
                Console.WriteLine($"  c{ci++} n={cl.Count} I={I} D={D} FC={fc} verts={vs.Count} locked={lk} onRim={rim} fixed={fx} contact={contact} star={star.Count} size/ml={box.DiagonalLength / ml:G3} room={room:F3}..{roomMax:F3} {tri}");
            }
            if (clusters.Count > 60) Console.WriteLine($"  ... {clusters.Count - 60} more");
        }

        /// <summary>The defect triangles in groups: shared corner position, a crossing, or boxes nearer than reach * ml.</summary>
        static List<List<int>> DefectClusters(DMesh3 m, DefectScan scan, double ml, double reach)
        {
            var all = new HashSet<int>(scan.Degenerates);
            foreach (var p in scan.Intersections) { all.Add(p.a); all.Add(p.b); }
            foreach (int t in scan.CrossedContactTris) all.Add(t);
            foreach (int v in scan.FalseContactVerts) foreach (int t in m.VtxTrianglesItr(v)) all.Add(t);
            var list = all.OrderBy(t => t).ToList();
            var idx = new Dictionary<int, int>(); for (int i = 0; i < list.Count; ++i) idx[list[i]] = i;
            var par = Enumerable.Range(0, list.Count).ToArray();
            int Find(int x) { while (par[x] != x) x = par[x] = par[par[x]]; return x; }
            void Join(int a, int b) { par[Find(a)] = Find(b); }
            var at = new Dictionary<Vector3d, int>();
            for (int i = 0; i < list.Count; ++i) {
                var tv = m.GetTriangle(list[i]);
                for (int k = 0; k < 3; ++k) { var q = ExactVerifier.NormPos(m.GetVertex(tv[k])); if (at.TryGetValue(q, out int j)) Join(i, j); else at[q] = i; }
            }
            foreach (var p in scan.Intersections) Join(idx[p.a], idx[p.b]);
            if (reach > 0) {
                var bx = list.Select(t => { var b = m.GetTriBounds(t); b.Expand(reach * ml); return b; }).ToArray();
                for (int i = 0; i < list.Count; ++i) for (int j = i + 1; j < list.Count; ++j) if (ExactVerifier.BoxesTouch(bx[i], bx[j])) Join(i, j);
            }
            return Enumerable.Range(0, list.Count).GroupBy(Find).Select(g => g.Select(i => list[i]).ToList()).OrderByDescending(g => g.Count).ThenBy(g => g[0]).ToList();
        }
    }
}
