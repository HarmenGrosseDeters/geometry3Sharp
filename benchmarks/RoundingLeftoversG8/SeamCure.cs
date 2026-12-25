using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace RoundingLeftoversG8
{
    public sealed class SeamCureResult
    {
        public bool Cured;
        public string Why = "", Stage = "", Refused = "";
        public DMesh3 Mesh;
        public RepairSnapshot Before, After;
        public int Contractions, Passes, Pinches, Holes, Crumbs, LeftAfterEdits, Moved, MoveEvals;
        public List<(Triangle3d Start, double Carry, double Limit)> Lost = new List<(Triangle3d, double, double)>();
        public double EditMs, MoveMs, GateMs, DriftRatio;
        public double TotalMs => EditMs + MoveMs + GateMs;
        static double Area(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y;
        public string Describe() => $"{Stage} contract {Contractions} pass {Passes} pinch {Pinches} holes {Holes} crumbs {Crumbs} left {LeftAfterEdits} moved {Moved} evals {MoveEvals} drift {DriftRatio:G3} area {Area(Before.OrigMesh):G9}->{(Mesh == null ? 0 : Area(Mesh)):G9} | edits {EditMs:F0} moves {MoveMs:F0} gate {GateMs:F0} ms | hash {HybridCurePrototype.Hash(this)} {Why} {Refused}";
    }

    /// <summary>The cure for real rounding leftovers (#3913): SeamEdits first, then the prototype's search with vertex moves for what is left, with all
    /// copies of a point moving together and no point held because it is at an open edge; last an exact check of the whole mesh. If it fails, the
    /// result of the library stays as it is.</summary>
    public static partial class HybridCurePrototype
    {
        /// <summary>Diagnostics: print every group of the vertex search and go on after one that fails.</summary>
        public static bool Verbose;

        public static PrototypeLimits SeamMoveLimits() => new PrototypeLimits {
            LiftBoundaryLock = true, AllowContactSeparation = false, IgnoreContactOrderOfOpenSheets = true, Stage2MaxClusterActiveTris = 1500, Stage2MaxClusters = 200 };

        public static SeamCureResult SeamCure(MeshRoundingRepair repair, bool edits = true, bool moves = true, int levels = 3)
        {
            var res = new SeamCureResult { Before = RepairSnapshot.Extract(repair) }; var sw = Stopwatch.StartNew();
            RepairSnapshot snap = res.Before; bool copied = false;
            if (edits) {
                var scan = ScanDefects(snap.OrigMesh, snap, null); var tris = new HashSet<int>(scan.Degenerates);
                foreach (var p in scan.Intersections) { tris.Add(p.a); tris.Add(p.b); }
                foreach (int v in scan.FalseContactVerts) foreach (int t in snap.OrigMesh.VtxTrianglesItr(v)) tris.Add(t);
                var e = new SeamEdits(snap, tris) { Levels = levels }; e.Run(); if (Verbose) foreach (string l in e.Describe()) Console.WriteLine("  left " + l);
                snap = e.Result(out copied); res.Lost = e.Lost;
                res.Contractions = e.Contractions; res.Passes = e.Passes; res.Pinches = e.Pinches; res.Holes = e.Holes; res.Crumbs = e.Crumbs;
                res.Refused = string.Join(" ", e.Refused.OrderByDescending(x => x.Value).Select(x => $"[{x.Key} {x.Value}]")); res.Stage = "edits";
            }
            res.EditMs = sw.Elapsed.TotalMilliseconds; sw.Restart();
            DMesh3 mesh = snap.OrigMesh; var left = ScanDefects(mesh, snap, null);
            res.LeftAfterEdits = left.Degenerates.Count + left.Intersections.Count + left.FalseContactGroups + left.CrossedContactEdgeCount;
            if (moves && res.LeftAfterEdits > 0) {
                var stats = new PrototypeRunResult(); var lim = SeamMoveLimits(); if (Verbose) { lim.KeepGoing = true; lim.OnCluster = c => Console.WriteLine($"  group {c.Outcome} {c.Triangles} triangles, {c.ActiveTriangles} active, {c.Evals} evals, {sw.ElapsedMilliseconds} ms"); }
                mesh = new DMesh3(mesh, false);
                var moved = RunStage2VertexMoves(mesh, snap, null, null, null, lim, stats, lim.Stage2MaxTotalEvalsPerMesh, out bool all);
                res.Moved = moved.Count; res.MoveEvals = stats.Stage2TotalEvals; res.Stage += edits ? "+moves" : "moves";
                if (!all) { res.MoveMs = sw.Elapsed.TotalMilliseconds; res.Why = "defects left"; return res; }
            }
            res.MoveMs = sw.Elapsed.TotalMilliseconds; sw.Restart();
            res.Mesh = mesh; res.After = snap; res.Why = Gate(res); res.Cured = res.Why == ""; res.GateMs = sw.Elapsed.TotalMilliseconds;
            return res;
        }

        /// <summary>"" if the mesh is clean on all exact tests, no farther than the unchanged limit, and glued as before.</summary>
        static string Gate(SeamCureResult r)
        {
            DMesh3 m = r.Mesh; RepairSnapshot s = r.After; var why = new List<string>();
            var scan = ScanDefects(m, s, null);
            if (scan.Intersections.Count + scan.Degenerates.Count + scan.FalseContactGroups + scan.CrossedContactEdgeCount > 0)
                why.Add($"I={scan.Intersections.Count} D={scan.Degenerates.Count} FC={scan.FalseContactGroups} CC={scan.CrossedContactEdgeCount}");
            double Bound(Index3i v, Vector3d a, Vector3d b, Vector3d c, double carry) => (carry + Math.Max(m.GetVertex(v.a).Distance(a), Math.Max(m.GetVertex(v.b).Distance(b), m.GetVertex(v.c).Distance(c)))) / s.MaxLengthC[s.ComponentOf[v.a]];
            foreach (int t in m.TriangleIndices()) r.DriftRatio = Math.Max(r.DriftRatio, Bound(m.GetTriangle(t), s.RefAnchor[3 * t], s.RefAnchor[3 * t + 1], s.RefAnchor[3 * t + 2], s.RefCarry[t]));
            foreach (var g in s.Ghosts) r.DriftRatio = Math.Max(r.DriftRatio, Bound(g.At, g.A0, g.A1, g.A2, g.Carry));
            if (!(r.DriftRatio <= 1)) why.Add($"distance {r.DriftRatio:G3}");
            if (r.Lost.Count > 0) {
                var tree = new DMeshAABBTree3(m, true); int bare = r.Lost.Count(x => !Within(m, tree, x.Start, x.Limit - x.Carry));
                if (bare > 0) why.Add($"{bare} removed crumbs farther than the limit");
            }
            var at = new Dictionary<int, Vector3d>();
            foreach (int v in m.VertexIndices()) if (m.GetVtxEdgeCount(v) > 0 && !at.TryAdd(s.PointIdF(v), m.GetVertex(v)) && at[s.PointIdF(v)] != m.GetVertex(v)) { why.Add("seam open"); break; }
            var (e0, c0) = Glued(r.Before); var (e1, c1) = Glued(s);
            if ((e0 != e1 || c0 != c1) && (r.Crumbs + r.Holes == 0 || r.Before.OrigMesh.IsClosed())) why.Add($"Euler/parts {e0}/{c0} -> {e1}/{c1}");
            if (r.Before.OrigMesh.IsClosed() && !m.IsClosed()) why.Add("opened");
            if (!m.CheckValidity(true, FailMode.ReturnOnly)) why.Add("invalid mesh");
            if (why.Count == 0) {
                var again = new MeshRoundingRepair(new DMesh3(m, false)) { SharedPositionsTouch = true, MaxPasses = 0, RemoveTinyComponents = false, JointSearch = false, ConflictSearch = false }; again.Apply();
                if (again.RemainingIntersections + again.RemainingDegenerate > 0) why.Add($"library check I={again.RemainingIntersections} D={again.RemainingDegenerate}");
                if (m.IsClosed() && m.TriangleCount <= 60000) {
                    var su = new ExactMeshBoolean(new DMesh3(m, true), new DMesh3(), ExactMeshBoolean.Operations.Union) { SafeRounding = false };
                    double v0 = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
                    if (!su.Compute() || !(Math.Abs(MeshMeasurements.VolumeArea(su.Result, su.Result.TriangleIndices(), su.Result.GetVertex).x - v0) <= 1e-9 * Math.Abs(v0))) why.Add("self-union differs");
                }
            }
            return string.Join("; ", why);
        }

        /// <summary>Is every point of the triangle within d of the mesh? Certified: a piece whose corners are all within d of one triangle is (a triangle is
        /// convex); a piece that is not is split at its longest edge, at most 4000 times.</summary>
        static bool Within(DMesh3 m, DMeshAABBTree3 tree, Triangle3d t, double d)
        {
            if (!(d > 0)) return false;
            var stack = new Stack<Triangle3d>(); stack.Push(t);
            for (int n = 0; stack.Count > 0; ++n) {
                if (n > 4000) return false;
                Triangle3d p = stack.Pop(); var box = new AxisAlignedBox3d(p.V0); box.Contain(p.V1); box.Contain(p.V2); box.Expand(d);
                Vector3d mid = (p.V0 + p.V1 + p.V2) / 3; bool one = false, near = false;
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (b, _) => !one && ExactVerifier.BoxesTouch(b, box),
                    NextTriangleF = i => {
                        if (one) return;
                        var g = new Triangle3d(); m.GetTriVertices(i, ref g.V0, ref g.V1, ref g.V2);
                        bool Near(Vector3d q) => Math.Sqrt(new DistPoint3Triangle3(q, g).GetSquared()) <= d;
                        near |= Near(mid); one = Near(p.V0) && Near(p.V1) && Near(p.V2);
                    }
                });
                if (one) continue;
                if (!near) return false;
                double a = p.V0.Distance(p.V1), b1 = p.V1.Distance(p.V2), c = p.V2.Distance(p.V0);
                Triangle3d q0 = a >= b1 && a >= c ? p : b1 >= c ? new Triangle3d(p.V1, p.V2, p.V0) : new Triangle3d(p.V2, p.V0, p.V1);
                Vector3d h = 0.5 * (q0.V0 + q0.V1); stack.Push(new Triangle3d(q0.V0, h, q0.V2)); stack.Push(new Triangle3d(h, q0.V1, q0.V2));
            }
            return true;
        }

        /// <summary>Euler number and parts of the complex glued by exact point (copies of a point that the library left at two positions are two points).</summary>
        static (int Euler, int Parts) Glued(RepairSnapshot s)
        {
            DMesh3 m = s.OrigMesh; var ids = new Dictionary<(int, Vector3d), int>();
            int Id(int v) { var key = (s.PointIdF(v), ExactVerifier.NormPos(m.GetVertex(v))); if (!ids.TryGetValue(key, out int g)) ids[key] = g = ids.Count; return g; }
            var e = new HashSet<(int, int)>(); var par = new Dictionary<int, int>(); int f = 0;
            int Find(int x) { while (par[x] != x) x = par[x] = par[par[x]]; return x; }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t); f++;
                for (int k = 0; k < 3; ++k) {
                    int a = Id(tv[k]), b = Id(tv[(k + 1) % 3]); par.TryAdd(a, a); par.TryAdd(b, b);
                    e.Add(a < b ? (a, b) : (b, a)); par[Find(a)] = Find(b);
                }
            }
            return (par.Count - e.Count + f, par.Keys.Count(x => Find(x) == x));
        }

        /// <summary>Of the cured mesh at the scale of the model: equal for every power-of-two scale and every repeat.</summary>
        internal static string Hash(SeamCureResult r)
        {
            if (r.Mesh == null) return "-";
            ulong h = 14695981039346656037UL; void Mix(ulong x) { h ^= x; h *= 1099511628211UL; h ^= h >> 29; }
            foreach (int t in r.Mesh.TriangleIndices()) { Index3i tv = r.Mesh.GetTriangle(t); for (int k = 0; k < 3; ++k) { Vector3d p = ExactVerifier.NormPos(r.Mesh.GetVertex(tv[k]) / Generators.InputScale); Mix((ulong)BitConverter.DoubleToInt64Bits(p.x)); Mix((ulong)BitConverter.DoubleToInt64Bits(p.y)); Mix((ulong)BitConverter.DoubleToInt64Bits(p.z)); } }
            return h.ToString("x");
        }

        /// <summary>seam-cure --specs f --thingi-dir d [--only id] [--save dir] [--no-edits] [--no-moves]</summary>
        public static int RunSeamCure(string[] args)
        {
            string specs = null, dir = null, only = null, save = null; bool edits = true, moves = true; int levels = 3;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specs = args[++i];
                else if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--only") only = args[++i];
                else if (args[i] == "--save") save = args[++i];
                else if (args[i] == "--no-edits") edits = false;
                else if (args[i] == "--no-moves") moves = false;
                else if (args[i] == "--levels") levels = int.Parse(args[++i]);
                else if (args[i] == "--verbose") Verbose = true;
                else if (args[i] == "--scale-exp") Generators.InputScale = Math.Pow(2, int.Parse(args[++i]));
            }
            foreach (var (_, spec) in PrototypeBenchmarks.LoadSpecs(specs, null, only)) {
                var o = Generators.Execute(spec, thingiDir: dir, computeRaw: save != null);
                if (o.Repair == null) { Console.WriteLine($"{spec.Id} NO_REPAIR {o.Note}"); continue; }
                var r = SeamCure(o.Repair, edits, moves, levels);
                if (save != null && r.Cured) SaveForAudit(System.IO.Path.Combine(save, spec.Id + ".txt"), r.Before, r.Mesh, o.RawBeforeRepair, v => 1000000000 + r.After.PointIdF(v));
                Console.WriteLine($"{spec.Id}: {(r.Cured ? "CURED" : "no")} I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} closed={o.Repair.Mesh.IsClosed()} T={o.FullTriangles} | {r.Describe()}, boolean {o.BooleanWithRepairMs:F0} ms ");
                Console.Out.Flush();
            }
            return 0;
        }
    }
}
