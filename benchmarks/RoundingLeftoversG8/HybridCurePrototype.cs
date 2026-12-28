using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace RoundingLeftoversG8
{
    /// <summary>
    /// Deterministic count limits (ZERO wall-clock termination anywhere in the solver).
    /// </summary>
    public sealed class PrototypeLimits
    {
        // Stage 1: edge split with flip or collapse (+ optional tiny 1-vertex move)
        public int Stage1MaxTotalSteps = 128;
        public int Stage1MaxDegPasses = 6;
        public int Stage1MaxBlockers = 4;
        public int Stage1MaxCandidateChecks = 5000;
        public int Stage1MaxMoveLookaheadChecks = 350;

        // Stage 2: vertex moves (ONLY where Stage 1 fails)
        public int Stage2MaxClusters = 64;
        public int Stage2MaxTotalEvalsPerMesh = 80000;
        public int Stage2MaxClusterActiveTris = 350;
        public int Stage2MaxSweepEvalsPerTier = 800;
        public int Stage2MaxContactSepAttemptsPerScale = 60;
        public int Stage2MaxTier1aEvals = 1500;
        public int Stage2MaxTier1bEvals = 3500;
        public int Stage2MaxTier2Evals = 12000;
        public int Stage2MaxHomotopySolveEvals = 4000;
        public int Stage2MaxHomotopyShrinkEvals = 3500;
        public double[] Stage2HomotopyScales = new[] { 10.0 };
        public bool AllowContactSeparation = true;
        public int RngSeed = 42;

        // Diagnostics of step 1 on real leftovers (all off in the prototype): lift one limit, and go on after a cluster that fails
        public bool LiftBoundaryLock = false;
        public bool KeepGoing = false;
        public bool IgnoreContactOrderOfOpenSheets = false;
        public int FirstCluster = 0, LastCluster = int.MaxValue;
        public Action<ClusterReport> OnCluster = null;

        public string Describe()
        {
            return $"S1(steps={Stage1MaxTotalSteps},passes={Stage1MaxDegPasses},blockers={Stage1MaxBlockers},checks={Stage1MaxCandidateChecks},lookahead={Stage1MaxMoveLookaheadChecks}); " +
                   $"S2(clusters={Stage2MaxClusters},totalEvals={Stage2MaxTotalEvalsPerMesh},sweep={Stage2MaxSweepEvalsPerTier},ccSep={Stage2MaxContactSepAttemptsPerScale},t1a={Stage2MaxTier1aEvals},t1b={Stage2MaxTier1bEvals},t2={Stage2MaxTier2Evals},hSolve={Stage2MaxHomotopySolveEvals},hShrink={Stage2MaxHomotopyShrinkEvals},hScales=[{string.Join(",", Stage2HomotopyScales)}],contactSep={AllowContactSeparation},seed={RngSeed})";
        }
    }

    public sealed class ClusterReport
    {
        public int Triangles, ActiveTriangles, Locked, Evals;
        public string Outcome = "";
        public bool Homotopy;
    }

    public sealed class PrototypeRunResult
    {
        public string CaseId = "";
        public bool AlreadyClean;
        public bool Cured;
        public string WinningStage = "none"; // "already_clean", "stage1_topo", "stage1+stage2", "stage2_moves", "uncured"
        public CureEdit Edit = new CureEdit();
        public FullVerifyResult Verify;
        public double CureMs;
        public double VerifyMs;
        public int Stage1Steps;
        public int Stage1CandidateChecks;
        public int Stage1UnblockCollapses, Stage1UnblockFlips, Stage1PlainCollapses, Stage1PlainFlips, Stage1FlipMoveCombos;
        public int Stage2ClustersAttempted;
        public int Stage2ClustersCured;
        public int Stage2TotalEvals;
        public bool Stage2UsedHomotopy;
        public int OrigI, OrigD, OrigFC, OrigCC;
    }

    /// <summary>
    /// Step 4 Hybrid Cure Prototype (B-first + A fallback; no ambient tetrahedra C):
    ///   0. Early exit if already clean (bit-for-bit identical output).
    ///   1. Stage 1: edge flip / collapse, unblock-split + collapse / flip, and flip/collapse + tiny 1-vertex move.
    ///   2. Stage 2 (ONLY where Stage 1 fails): per-cluster multi-vertex D1 ball-intersection vertex moves
    ///      (fine geometry-aligned sweep, crossed-contact separation, Tutte/fan seeds, defect-focused 1-ring search,
    ///      and expanded-ball homotopy shrink back into 1.0x K_v).
    ///   3. Mandatory full-mesh gate via ExactVerifier.VerifyCureOnFullMesh (zero false cleans).
    /// All work limits are strictly by operation count (never by wall clock), and all geometry directions and
    /// step sizes are intrinsic to the local mesh frame and relative to MaxLength (scale- and rotation-invariant).
    /// </summary>
    public static partial class HybridCurePrototype
    {
        static readonly double[] RelativeSweepScales = { 1e-10, 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 5e-2, 0.2, 0.6 };
        static readonly double[] RelativeLookaheadScales = { 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 0.1, 0.5 };
        static readonly double[] RelativeSepScales = { 1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1e-1, 0.45 };

        public static PrototypeRunResult Cure(RunOutcome outcome, PrototypeLimits limits = null, bool runSelfUnion = true)
        {
            limits ??= new PrototypeLimits();
            var res = new PrototypeRunResult { CaseId = outcome.Spec?.Id ?? "" };
            var swCure = Stopwatch.StartNew();

            var snap = RepairSnapshot.Extract(outcome.Repair);
            DMesh3 orig = snap.OrigMesh;

            // 0. Exact initial defect check -> bit-for-bit no-op if already clean!
            var initDef = ScanDefects(orig, snap, null);
            res.OrigI = initDef.Intersections.Count;
            res.OrigD = initDef.Degenerates.Count;
            res.OrigFC = initDef.FalseContactVerts.Count > 0 ? initDef.FalseContactGroups : 0;
            res.OrigCC = initDef.CrossedContactEdgeCount;

            if (res.OrigI == 0 && res.OrigD == 0 && res.OrigFC == 0 && res.OrigCC == 0) {
                swCure.Stop();
                res.CureMs = swCure.Elapsed.TotalMilliseconds;
                res.AlreadyClean = true;
                res.Cured = true;
                res.WinningStage = "already_clean";
                res.Edit = new CureEdit { CaseId = res.CaseId, Method = "already_clean" };
                var swV0 = Stopwatch.StartNew();
                res.Verify = ExactVerifier.VerifyCureOnFullMesh(outcome, res.Edit, runSelfUnion: runSelfUnion);
                swV0.Stop();
                res.VerifyMs = swV0.Elapsed.TotalMilliseconds;
                res.Cured = res.Verify.Clean;
                return res;
            }

            // 1. Stage 1 (Simplest door first): edge split with flip or collapse (+ tiny 1-vertex move lookahead)
            CureEdit s1Edit = null;
            DMesh3 s1Mesh = null;
            Dictionary<int, double> s1TriCarry = null;
            Dictionary<int, (Vector3d a0, Vector3d a1, Vector3d a2)> s1TriAnchor = null;
            HashSet<int> s1AddedVerts = null;
            bool s1MadeProgress = false;

            if (res.OrigD > 0) {
                var s1Out = RunStage1Topo(orig, snap, limits, res);
                s1Edit = s1Out.Edit;
                s1Mesh = s1Out.WorkMesh;
                s1TriCarry = s1Out.TriCarry;
                s1TriAnchor = s1Out.TriAnchor;
                s1AddedVerts = s1Out.AddedVerts;
                s1MadeProgress = s1Out.StepsApplied > 0 && !s1Edit.IsEmpty;

                if (s1MadeProgress) {
                    var afterS1 = ScanDefects(s1Mesh, snap, s1AddedVerts);
                    if (afterS1.Intersections.Count == 0 && afterS1.Degenerates.Count == 0
                        && afterS1.FalseContactGroups == 0 && afterS1.CrossedContactEdgeCount == 0) {
                        swCure.Stop();
                        res.CureMs = swCure.Elapsed.TotalMilliseconds;
                        var swV1 = Stopwatch.StartNew();
                        var vr1 = ExactVerifier.VerifyCureOnFullMesh(outcome, s1Edit, runSelfUnion: runSelfUnion);
                        swV1.Stop();
                        res.VerifyMs = swV1.Elapsed.TotalMilliseconds;
                        res.Verify = vr1;
                        if (vr1.Clean) {
                            res.Cured = true;
                            res.WinningStage = "stage1_topo";
                            res.Edit = s1Edit;
                            return res;
                        }
                        swCure.Start();
                    }
                }
            }

            // 2. Stage 2 (Only where Stage 1 failed): vertex moves inside exact D1 balls K_v
            //    2a. If Stage 1 surgically reduced degenerates cleanly (<= 40 removed tris, without increasing I/FC/CC and within D1),
            //        first try Stage 2 on the Stage-1-edited mesh (keeping Stage-1 new Steiner vertices frozen).
            if (s1MadeProgress && s1Edit.RemovedTids.Count <= 40 && res.Stage2TotalEvals < limits.Stage2MaxTotalEvalsPerMesh) {
                var afterS1 = ScanDefects(s1Mesh, snap, s1AddedVerts);
                bool s1Helped = afterS1.Degenerates.Count < res.OrigD
                    && afterS1.Intersections.Count <= res.OrigI
                    && afterS1.FalseContactGroups <= res.OrigFC
                    && afterS1.CrossedContactEdgeCount <= res.OrigCC;
                if (s1Helped) {
                    var s1Gate = ExactVerifier.VerifyCureOnFullMesh(outcome, s1Edit, runSelfUnion: false);
                    if (s1Gate.DriftOk && s1Gate.GhostsOk && s1Gate.BoundaryMatchOk && s1Gate.OpenBoundaryOk) {
                        var s12Moves = RunStage2VertexMoves(s1Mesh, snap, s1TriAnchor, s1TriCarry, s1AddedVerts, limits, res, evalBudget: limits.Stage2MaxTotalEvalsPerMesh / 2, out bool allClustersOk12);
                        if (allClustersOk12 && s12Moves.Count > 0) {
                            swCure.Stop();
                            res.CureMs = swCure.Elapsed.TotalMilliseconds;
                            var combined = CloneEdit(s1Edit);
                            combined.Method = "stage1+stage2";
                            foreach (var kv in s12Moves) combined.MovedVertices[kv.Key] = kv.Value;
                            var swV12 = Stopwatch.StartNew();
                            var vr12 = ExactVerifier.VerifyCureOnFullMesh(outcome, combined, runSelfUnion: runSelfUnion);
                            swV12.Stop();
                            res.VerifyMs = swV12.Elapsed.TotalMilliseconds;
                            if (vr12.Clean) {
                                res.Cured = true;
                                res.WinningStage = "stage1+stage2";
                                res.Edit = combined;
                                res.Verify = vr12;
                                return res;
                            }
                            swCure.Start();
                        }
                    }
                }
            }

            //    2b. Clean Stage 2 vertex moves directly on orig (full unconsumed D1 room K_v)
            int remBudget = Math.Max(1, limits.Stage2MaxTotalEvalsPerMesh - res.Stage2TotalEvals);
            var origWork = new DMesh3(orig, false);
            var s2Moves = RunStage2VertexMoves(origWork, snap, null, null, null, limits, res, evalBudget: remBudget, out _);
            swCure.Stop();
            res.CureMs = swCure.Elapsed.TotalMilliseconds;

            var s2Edit = new CureEdit {
                CaseId = res.CaseId,
                Method = "stage2_moves",
                MovedVertices = s2Moves
            };
            var swV = Stopwatch.StartNew();
            var vr2 = ExactVerifier.VerifyCureOnFullMesh(outcome, s2Edit, runSelfUnion: runSelfUnion);
            swV.Stop();
            res.VerifyMs = swV.Elapsed.TotalMilliseconds;
            res.Verify = vr2;

            if (vr2.Clean) {
                res.Cured = true;
                res.WinningStage = "stage2_moves";
                res.Edit = s2Edit;
            } else {
                res.Cured = false;
                res.WinningStage = "uncured";
                res.Edit = new CureEdit { CaseId = res.CaseId, Method = "uncured" };
            }
            return res;
        }

        static CureEdit CloneEdit(CureEdit e)
        {
            return new CureEdit {
                CaseId = e.CaseId,
                Method = e.Method,
                RemovedTids = new List<int>(e.RemovedTids),
                AddedVertices = new List<(int, Vector3d)>(e.AddedVertices),
                AddedTriangles = new List<Index3i>(e.AddedTriangles),
                MovedVertices = new Dictionary<int, Vector3d>(e.MovedVertices)
            };
        }

        // =========================================================================
        // EXACT DEFECT SCANNING (closed-box BVH + exact area + FC + CC)
        // =========================================================================

        sealed class DefectScan
        {
            public List<Index2i> Intersections = new List<Index2i>();
            public HashSet<int> Degenerates = new HashSet<int>();
            public HashSet<int> FalseContactVerts = new HashSet<int>();
            public int FalseContactGroups;
            public HashSet<int> CrossedContactTris = new HashSet<int>();
            public int CrossedContactEdgeCount;
            public List<List<int>> CrossedContactEdgeTriLists = new List<List<int>>();
        }

        static int[] BuildCompMap(DMesh3 mesh, RepairSnapshot snap, HashSet<int> addedVids)
        {
            int maxV = mesh.MaxVertexID;
            var comp = new int[maxV];
            for (int v = 0; v < maxV; ++v)
                comp[v] = (v < snap.ComponentOf.Length && (addedVids == null || !addedVids.Contains(v))) ? snap.ComponentOf[v] : -1;
            if (addedVids != null && addedVids.Count > 0) {
                bool changed = true;
                while (changed) {
                    changed = false;
                    foreach (int v in addedVids) {
                        if (!mesh.IsVertex(v) || comp[v] >= 0) continue;
                        foreach (int u in mesh.VtxVerticesItr(v))
                            if (comp[u] >= 0) { comp[v] = comp[u]; changed = true; break; }
                    }
                }
            }
            return comp;
        }

        static HashSet<int> FindOpenComponentTris(DMesh3 mesh)
        {
            var openTris = new HashSet<int>();
            if (mesh.IsClosed()) return openTris;
            var visited = new HashSet<int>();
            foreach (int t0 in mesh.TriangleIndices()) {
                if (!visited.Add(t0)) continue;
                var q = new Queue<int>(); q.Enqueue(t0);
                var tris = new List<int>();
                bool hasBnd = false;
                while (q.Count > 0) {
                    int t = q.Dequeue();
                    tris.Add(t);
                    Index3i te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int e = te[k];
                        if (mesh.IsBoundaryEdge(e)) hasBnd = true;
                        Index2i et = mesh.GetEdgeT(e);
                        int o = et.a == t ? et.b : et.a;
                        if (o != DMesh3.InvalidID && visited.Add(o)) q.Enqueue(o);
                    }
                }
                if (hasBnd) foreach (int t in tris) openTris.Add(t);
            }
            return openTris;
        }

        static DefectScan ScanDefects(DMesh3 mesh, RepairSnapshot snap, HashSet<int> addedVids)
        {
            var scan = new DefectScan();
            scan.Intersections = ExactVerifier.FindExactIntersections(mesh);

            int[] comp = BuildCompMap(mesh, snap, addedVids);
            double diag = mesh.TriangleCount > 0 ? MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength : 0;
            double globalEps = 1e-12 * diag * diag;

            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                double area = 0.5 * (b - a).Cross(c - a).Length;
                int ci = comp[tv.a];
                double aEps = (ci >= 0 && ci < snap.AreaEpsC.Length) ? snap.AreaEpsC[ci] : globalEps;
                var T3 = new Triangle3d(a, b, c);
                if (!(area >= aEps) || ExactTriangleIntersection.IsDegenerate(ref T3))
                    scan.Degenerates.Add(t);
            }

            // False contacts
            var byPos = new Dictionary<Vector3d, List<int>>();
            foreach (int v in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(v) == 0) continue;
                var k = ExactVerifier.NormPos(mesh.GetVertex(v));
                if (!byPos.TryGetValue(k, out var l)) byPos[k] = l = new List<int>(1);
                l.Add(v);
            }
            foreach (var kv in byPos) {
                var lst = kv.Value;
                if (lst.Count < 2) continue;
                bool differ = false;
                int firstPid = -1;
                foreach (int v in lst) {
                    if (addedVids != null && addedVids.Contains(v)) { differ = true; break; }
                    int pid = snap.PointIdF != null ? snap.PointIdF(v) : -1;
                    if (pid < 0) continue;
                    if (firstPid < 0) firstPid = pid;
                    else if (pid != firstPid) { differ = true; break; }
                }
                if (differ) {
                    scan.FalseContactGroups++;
                    foreach (int v in lst) scan.FalseContactVerts.Add(v);
                }
            }

            // Crossed contact edges (closed components only, matching MeshRoundingRepair & ExactVerifier)
            var openTris = FindOpenComponentTris(mesh);
            FindCrossedContactEdgeTris(mesh, openTris, scan.CrossedContactTris, scan.CrossedContactEdgeTriLists);
            scan.CrossedContactEdgeCount = scan.CrossedContactEdgeTriLists.Count;
            return scan;
        }

        static void FindCrossedContactEdgeTris(DMesh3 mesh, HashSet<int> openTris, HashSet<int> outTris, List<List<int>> outEdgeLists)
        {
            var edges = new Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    Vector3d a = ExactVerifier.NormPos(mesh.GetVertex(f[j]));
                    Vector3d b = ExactVerifier.NormPos(mesh.GetVertex(f[(j + 1) % 3]));
                    if (a == b) continue;
                    int dir = LessPos(a, b) ? 1 : -1;
                    var key = dir > 0 ? (a, b) : (b, a);
                    if (!edges.TryGetValue(key, out var list)) edges[key] = list = new List<(int, Vector3d, int)>(4);
                    list.Add((dir, ExactVerifier.NormPos(mesh.GetVertex(f[(j + 2) % 3])), t));
                }
            }
            foreach (var kv in edges) {
                var list = kv.Value;
                if (list.Count <= 2) continue;
                int sum = 0;
                bool hasOpen = false, hasFlat = false;
                Vector3d a = kv.Key.Item1, b = kv.Key.Item2;
                foreach (var it in list) {
                    sum += it.Dir;
                    if (openTris != null && openTris.Contains(it.Tid)) hasOpen = true;
                    if (IsCollinearExact(a, b, it.Far)) hasFlat = true;
                }
                if (sum != 0 || hasFlat || hasOpen) continue;
                if (!AlternatesExact(a, b, list)) {
                    var tl = new List<int>(list.Count);
                    foreach (var it in list) { tl.Add(it.Tid); outTris.Add(it.Tid); }
                    outEdgeLists.Add(tl);
                }
            }
        }

        static bool LessPos(Vector3d a, Vector3d b) => a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;
        static Vector2d DropAxis(Vector3d v, int k) => k == 0 ? new Vector2d(v.y, v.z) : k == 1 ? new Vector2d(v.z, v.x) : new Vector2d(v.x, v.y);
        static bool IsCollinearExact(Vector3d a, Vector3d b, Vector3d p)
        {
            for (int k = 0; k < 3; ++k)
                if (ExactPredicates.Orient2d(DropAxis(a, k), DropAxis(b, k), DropAxis(p, k)) != 0) return false;
            return true;
        }
        static bool SameSideExact(Vector3d a, Vector3d b, Vector3d p, Vector3d q)
        {
            for (int k = 0; k < 3; ++k) {
                int s = Math.Sign(ExactPredicates.Orient2d(DropAxis(a, k), DropAxis(b, k), DropAxis(p, k)));
                int t = Math.Sign(ExactPredicates.Orient2d(DropAxis(a, k), DropAxis(b, k), DropAxis(q, k)));
                if (s != 0 && t != 0) return s == t;
            }
            return true;
        }
        static bool AlternatesExact(Vector3d a, Vector3d b, List<(int Dir, Vector3d Far, int Tid)> around)
        {
            Vector3d first = around[0].Far;
            int Part(Vector3d p) {
                int side = Math.Sign(ExactPredicates.Orient3d(a, b, first, p));
                return side != 0 ? (side > 0 ? 1 : 3) : SameSideExact(a, b, first, p) ? 0 : 2;
            }
            int Compare(Vector3d p, Vector3d q) {
                int x = Part(p), y = Part(q);
                return x != y ? x.CompareTo(y) : (x & 1) == 0 ? 0 : -Math.Sign(ExactPredicates.Orient3d(a, b, p, q));
            }
            var sorted = around.ToList();
            sorted.Sort((p, q) => Compare(p.Far, q.Far));
            int w = 0, lo = int.MaxValue, hi = int.MinValue;
            for (int i = 0; i < sorted.Count; ) {
                int j = i;
                for (; j < sorted.Count && Compare(sorted[i].Far, sorted[j].Far) == 0; ++j) w += sorted[j].Dir;
                if (w < lo) lo = w;
                if (w > hi) hi = w;
                i = j;
            }
            return hi - lo <= 1;
        }

        // =========================================================================
        // INTRINSIC ROTATION- & SCALE-INVARIANT LOCAL FRAME UTILITIES
        // =========================================================================

        /// <summary>v / |v| without the absolute floor of Vector3d.Normalized (normals of small triangles are shorter than it).</summary>
        static Vector3d Unit(Vector3d v) { double l = v.Length; return l > 0 ? v / l : Vector3d.Zero; }

        static void BuildLocalFrame(Vector3d primary, Vector3d secondaryHint, out Vector3d e1, out Vector3d e2, out Vector3d e3)
        {
            e1 = primary.Length > 0 ? Unit(primary) : Vector3d.AxisX;
            Vector3d perp = secondaryHint - secondaryHint.Dot(e1) * e1;
            if (perp.Length > 1e-12 * secondaryHint.Length) {
                e2 = Unit(perp);
            } else {
                // Deterministic orthogonal fallback only when completely collinear
                Vector3d fb = Math.Abs(e1.x) < 0.8 ? Vector3d.AxisX : Vector3d.AxisY;
                e2 = Unit(fb - fb.Dot(e1) * e1);
            }
            e3 = Unit(e1.Cross(e2));
        }

        static Vector3d RandomUnitInFrame(Random rng, Vector3d e1, Vector3d e2, Vector3d e3)
        {
            double z = 2.0 * rng.NextDouble() - 1.0;
            double a = 2.0 * Math.PI * rng.NextDouble();
            double r = Math.Sqrt(Math.Max(0.0, 1.0 - z * z));
            return (r * Math.Cos(a)) * e1 + (r * Math.Sin(a)) * e2 + z * e3;
        }

        static double DistSegSeg(Vector3d p1, Vector3d q1, Vector3d p2, Vector3d q2)
        {
            Vector3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
            double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
            double s, t, point = 1e-30 * Math.Max(r.Dot(r), Math.Max(a, e));   // relative: a segment this short is a point
            if (a <= point && e <= point) return p1.Distance(p2);
            if (a <= point) { s = 0; t = Math.Clamp(f / e, 0.0, 1.0); }
            else {
                double c = d1.Dot(r);
                if (e <= point) { t = 0; s = Math.Clamp(-c / a, 0.0, 1.0); }
                else {
                    double b = d1.Dot(d2), denom = a * e - b * b;
                    s = denom != 0 ? Math.Clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
                    t = (b * s + f) / e;
                    if (t < 0.0) { t = 0.0; s = Math.Clamp(-c / a, 0.0, 1.0); }
                    else if (t > 1.0) { t = 1.0; s = Math.Clamp((b - c) / a, 0.0, 1.0); }
                }
            }
            return (p1 + s * d1).Distance(p2 + t * d2);
        }

        // =========================================================================
        // STAGE 1: SURGICAL EDGE SPLIT + FLIP / COLLAPSE (+ TINY 1-VERTEX MOVE)
        // =========================================================================

        sealed class ClosedBoxSpatialGrid
        {
            readonly double fineSize, coarseSize;
            readonly Dictionary<(int, int, int), List<int>> fineCells = new Dictionary<(int, int, int), List<int>>();
            readonly Dictionary<(int, int, int), List<int>> coarseCells = new Dictionary<(int, int, int), List<int>>();
            readonly Dictionary<int, (int level, int x0, int y0, int z0, int x1, int y1, int z1)> triCells = new Dictionary<int, (int, int, int, int, int, int, int)>();
            readonly HashSet<int> hugeTris = new HashSet<int>();
            readonly DMesh3 mesh;

            public ClosedBoxSpatialGrid(DMesh3 m, double fineCellSize, double coarseCellSize)
            {
                mesh = m;
                fineSize = Math.Max(fineCellSize, 1e-300);
                coarseSize = Math.Max(coarseCellSize, fineSize * 8.0);
                foreach (int t in m.TriangleIndices()) Insert(t);
            }

            static (int, int, int, int, int, int) CellRange(AxisAlignedBox3d b, double sz)
            {
                return (
                    (int)Math.Floor(b.Min.x / sz), (int)Math.Floor(b.Min.y / sz), (int)Math.Floor(b.Min.z / sz),
                    (int)Math.Floor(b.Max.x / sz), (int)Math.Floor(b.Max.y / sz), (int)Math.Floor(b.Max.z / sz)
                );
            }

            static long CellCount((int x0, int y0, int z0, int x1, int y1, int z1) r)
                => (long)(r.x1 - r.x0 + 1) * (r.y1 - r.y0 + 1) * (r.z1 - r.z0 + 1);

            public void Insert(int tid)
            {
                if (!mesh.IsTriangle(tid)) return;
                var b = mesh.GetTriBounds(tid);
                var rf = CellRange(b, fineSize);
                if (CellCount(rf) <= 64) {
                    triCells[tid] = (0, rf.Item1, rf.Item2, rf.Item3, rf.Item4, rf.Item5, rf.Item6);
                    AddTo(fineCells, rf, tid);
                    return;
                }
                var rc = CellRange(b, coarseSize);
                if (CellCount(rc) <= 256) {
                    triCells[tid] = (1, rc.Item1, rc.Item2, rc.Item3, rc.Item4, rc.Item5, rc.Item6);
                    AddTo(coarseCells, rc, tid);
                    return;
                }
                triCells[tid] = (2, 0, 0, 0, 0, 0, 0);
                hugeTris.Add(tid);
            }

            static void AddTo(Dictionary<(int, int, int), List<int>> map, (int x0, int y0, int z0, int x1, int y1, int z1) r, int tid)
            {
                for (int x = r.x0; x <= r.x1; ++x)
                    for (int y = r.y0; y <= r.y1; ++y)
                        for (int z = r.z0; z <= r.z1; ++z) {
                            var k = (x, y, z);
                            if (!map.TryGetValue(k, out var lst)) map[k] = lst = new List<int>();
                            lst.Add(tid);
                        }
            }

            static void RemFrom(Dictionary<(int, int, int), List<int>> map, int x0, int y0, int z0, int x1, int y1, int z1, int tid)
            {
                for (int x = x0; x <= x1; ++x)
                    for (int y = y0; y <= y1; ++y)
                        for (int z = z0; z <= z1; ++z)
                            if (map.TryGetValue((x, y, z), out var lst)) lst.Remove(tid);
            }

            public void Remove(int tid)
            {
                if (!triCells.TryGetValue(tid, out var r)) return;
                triCells.Remove(tid);
                if (r.level == 0) RemFrom(fineCells, r.x0, r.y0, r.z0, r.x1, r.y1, r.z1, tid);
                else if (r.level == 1) RemFrom(coarseCells, r.x0, r.y0, r.z0, r.x1, r.y1, r.z1, tid);
                else hugeTris.Remove(tid);
            }

            public HashSet<int> Query(AxisAlignedBox3d b)
            {
                var res = new HashSet<int>(hugeTris);
                var rf = CellRange(b, fineSize);
                if (CellCount(rf) <= 512) {
                    for (int x = rf.Item1; x <= rf.Item4; ++x)
                        for (int y = rf.Item2; y <= rf.Item5; ++y)
                            for (int z = rf.Item3; z <= rf.Item6; ++z)
                                if (fineCells.TryGetValue((x, y, z), out var lst))
                                    foreach (int t in lst) res.Add(t);
                } else {
                    foreach (var kv in triCells)
                        if (kv.Value.level == 0 && mesh.IsTriangle(kv.Key) && ExactVerifier.BoxesTouch(mesh.GetTriBounds(kv.Key), b))
                            res.Add(kv.Key);
                }
                var rc = CellRange(b, coarseSize);
                if (CellCount(rc) <= 512) {
                    for (int x = rc.Item1; x <= rc.Item4; ++x)
                        for (int y = rc.Item2; y <= rc.Item5; ++y)
                            for (int z = rc.Item3; z <= rc.Item6; ++z)
                                if (coarseCells.TryGetValue((x, y, z), out var lst))
                                    foreach (int t in lst) res.Add(t);
                } else {
                    foreach (var kv in triCells)
                        if (kv.Value.level == 1 && mesh.IsTriangle(kv.Key) && ExactVerifier.BoxesTouch(mesh.GetTriBounds(kv.Key), b))
                            res.Add(kv.Key);
                }
                return res;
            }
        }

        sealed class Stage1Output
        {
            public CureEdit Edit;
            public DMesh3 WorkMesh;
            public Dictionary<int, double> TriCarry;
            public Dictionary<int, (Vector3d a0, Vector3d a1, Vector3d a2)> TriAnchor;
            public HashSet<int> AddedVerts;
            public int StepsApplied;
        }

        static Stage1Output RunStage1Topo(DMesh3 origM, RepairSnapshot snap, PrototypeLimits limits, PrototypeRunResult stats)
        {
            DMesh3 work = new DMesh3(origM, false);
            var triCarry = new Dictionary<int, double>();
            var triAnchor = new Dictionary<int, (Vector3d a0, Vector3d a1, Vector3d a2)>();
            var vComp = new Dictionary<int, int>();
            var isAliveOrigVert = new HashSet<int>(origM.VertexIndices());
            var isAliveOrigTri = new HashSet<int>(origM.TriangleIndices());
            var addedVerts = new HashSet<int>();

            foreach (int v in origM.VertexIndices()) vComp[v] = snap.ComponentOf[v];
            foreach (int t in origM.TriangleIndices()) {
                triCarry[t] = snap.RefCarry[t];
                triAnchor[t] = (snap.RefAnchor[3 * t], snap.RefAnchor[3 * t + 1], snap.RefAnchor[3 * t + 2]);
            }

            // Index live ghosts per vertex
            var ghostsByV = new Dictionary<int, List<RepairSnapshot.GhostRec>>();
            foreach (var g in snap.Ghosts) {
                int[] vs = { g.At.a, g.At.b, g.At.c };
                foreach (int v in vs.Distinct()) {
                    if (!ghostsByV.TryGetValue(v, out var lst)) ghostsByV[v] = lst = new List<RepairSnapshot.GhostRec>();
                    lst.Add(g);
                }
            }

            // Track open-mesh boundary vertices strictly locked in Stage 1
            var lockedBndVerts = new HashSet<int>(snap.InputBoundary.Keys);
            foreach (int eid in origM.BoundaryEdgeIndices()) {
                Index2i ev = origM.GetEdgeV(eid);
                lockedBndVerts.Add(ev.a);
                lockedBndVerts.Add(ev.b);
            }

            double diag = origM.TriangleCount > 0 ? MeshRepairMetrics.TriangleBounds(origM).DiagonalLength : 1.0;
            double ml0 = snap.MaxLengthC.Length > 0 ? snap.MaxLengthC.Max() : 1e-5 * diag;
            double fineCell = Math.Max(ml0 * 4.0, 1e-12 * diag);
            double coarseCell = Math.Max(diag / 24.0, fineCell * 8.0);
            var grid = new ClosedBoxSpatialGrid(work, fineCell, coarseCell);

            // Track occupied positions to prevent creating false contacts or Steiner coincidences
            var posVerts = new Dictionary<Vector3d, HashSet<int>>();
            foreach (int v in work.VertexIndices()) {
                if (work.GetVtxEdgeCount(v) == 0) continue;
                var k = ExactVerifier.NormPos(work.GetVertex(v));
                if (!posVerts.TryGetValue(k, out var s)) posVerts[k] = s = new HashSet<int>();
                s.Add(v);
            }
            bool PositionOccupiedByOther(Vector3d p, int selfVid)
            {
                var k = ExactVerifier.NormPos(p);
                if (!posVerts.TryGetValue(k, out var s) || s.Count == 0) return false;
                return !(s.Count == 1 && s.Contains(selfVid));
            }
            void UnregPos(int v)
            {
                var k = ExactVerifier.NormPos(work.GetVertex(v));
                if (posVerts.TryGetValue(k, out var s)) { s.Remove(v); if (s.Count == 0) posVerts.Remove(k); }
            }
            void RegPos(int v)
            {
                var k = ExactVerifier.NormPos(work.GetVertex(v));
                if (!posVerts.TryGetValue(k, out var s)) posVerts[k] = s = new HashSet<int>();
                s.Add(v);
            }

            bool IsTriDeg(Vector3d a, Vector3d b, Vector3d c, int comp)
            {
                double area = 0.5 * (b - a).Cross(c - a).Length;
                if (!(area >= snap.AreaEpsC[comp])) return true;
                var T3 = new Triangle3d(a, b, c);
                return ExactTriangleIntersection.IsDegenerate(ref T3);
            }
            bool IsDeg(int tid)
            {
                if (!work.IsTriangle(tid)) return false;
                Index3i tv = work.GetTriangle(tid);
                return IsTriDeg(work.GetVertex(tv.a), work.GetVertex(tv.b), work.GetVertex(tv.c), vComp[tv.a]);
            }

            int CanonAt(Vector3d p, Dictionary<Vector3d, int> localCanon)
            {
                var k = ExactVerifier.NormPos(p);
                if (localCanon.TryGetValue(k, out int c)) return c;
                if (posVerts.TryGetValue(k, out var s) && s.Count > 0) {
                    int first = s.Min();
                    localCanon[k] = first;
                    return first;
                }
                int fresh = -1000000 - localCanon.Count;
                localCanon[k] = fresh;
                return fresh;
            }

            // Closed-box exact intersection test against all existing triangles outside ignoredTids
            bool HasIntersection(List<(Vector3d a, Vector3d b, Vector3d c)> newTris, HashSet<int> ignoredTids)
            {
                var box = AxisAlignedBox3d.Empty;
                var nBoxes = new AxisAlignedBox3d[newTris.Count];
                var nT3 = new Triangle3d[newTris.Count];
                var nIdx = new Index3i[newTris.Count];
                var localCanon = new Dictionary<Vector3d, int>();

                for (int i = 0; i < newTris.Count; ++i) {
                    var (a, b, c) = newTris[i];
                    var tb = new AxisAlignedBox3d(a); tb.Contain(b); tb.Contain(c);
                    nBoxes[i] = tb;
                    box.Contain(tb);
                    nT3[i] = new Triangle3d(a, b, c);
                    nIdx[i] = new Index3i(CanonAt(a, localCanon), CanonAt(b, localCanon), CanonAt(c, localCanon));
                }

                for (int i = 0; i < newTris.Count; ++i)
                    for (int j = i + 1; j < newTris.Count; ++j)
                        if (ExactVerifier.BoxesTouch(nBoxes[i], nBoxes[j]) && ExactTriangleIntersection.IntersectsBeyondShared(nIdx[i], ref nT3[i], nIdx[j], ref nT3[j]))
                            return true;

                var cands = grid.Query(box);
                foreach (int ot in cands) {
                    if (ignoredTids.Contains(ot) || !work.IsTriangle(ot)) continue;
                    var ob = work.GetTriBounds(ot);
                    if (!ExactVerifier.BoxesTouch(ob, box)) continue;
                    Index3i tv = work.GetTriangle(ot);
                    Vector3d oa = work.GetVertex(tv.a), obp = work.GetVertex(tv.b), oc = work.GetVertex(tv.c);
                    var oT3 = new Triangle3d(oa, obp, oc);
                    var oIdx = new Index3i(CanonAt(oa, localCanon), CanonAt(obp, localCanon), CanonAt(oc, localCanon));
                    for (int i = 0; i < newTris.Count; ++i)
                        if (ExactVerifier.BoxesTouch(nBoxes[i], ob) && ExactTriangleIntersection.IntersectsBeyondShared(nIdx[i], ref nT3[i], oIdx, ref oT3))
                            return true;
                }
                return false;
            }

            bool BudgetOk(HashSet<int> remT, double stepDist, int comp, int vanishedOrigV, out double newCarry)
            {
                double ml = snap.MaxLengthC[comp];
                double cMax = 0;
                foreach (int t in remT) {
                    if (triCarry.TryGetValue(t, out double tc)) {
                        if (triAnchor.TryGetValue(t, out var an)) {
                            Index3i tv = work.GetTriangle(t);
                            double b = tc + Math.Max(work.GetVertex(tv.a).Distance(an.a0),
                                            Math.Max(work.GetVertex(tv.b).Distance(an.a1), work.GetVertex(tv.c).Distance(an.a2)));
                            if (b > cMax) cMax = b;
                        } else if (tc > cMax) cMax = tc;
                    }
                }
                if (vanishedOrigV >= 0 && isAliveOrigVert.Contains(vanishedOrigV) && ghostsByV.TryGetValue(vanishedOrigV, out var gl)) {
                    foreach (var g in gl) {
                        Vector3d q0 = work.IsVertex(g.At.a) && isAliveOrigVert.Contains(g.At.a) ? work.GetVertex(g.At.a) : origM.GetVertex(g.At.a);
                        Vector3d q1 = work.IsVertex(g.At.b) && isAliveOrigVert.Contains(g.At.b) ? work.GetVertex(g.At.b) : origM.GetVertex(g.At.b);
                        Vector3d q2 = work.IsVertex(g.At.c) && isAliveOrigVert.Contains(g.At.c) ? work.GetVertex(g.At.c) : origM.GetVertex(g.At.c);
                        double gb = g.Carry + Math.Max(q0.Distance(g.A0), Math.Max(q1.Distance(g.A1), q2.Distance(g.A2)));
                        if (gb > cMax) cMax = gb;
                    }
                }
                newCarry = cMax + stepDist;
                return newCarry <= ml * 0.995;
            }

            bool MoveVertexInsideD1(int v, Vector3d pNew, HashSet<int> skipTris)
            {
                if (lockedBndVerts.Contains(v)) return false;
                if (!pNew.IsFinite || PositionOccupiedByOther(pNew, v)) return false;
                int comp = vComp[v];
                double ml = snap.MaxLengthC[comp] * 0.995;
                foreach (int t in work.VtxTrianglesItr(v)) {
                    if (skipTris != null && skipTris.Contains(t)) continue;
                    Index3i tv = work.GetTriangle(t);
                    var an = triAnchor[t];
                    double d0 = (tv.a == v ? pNew : work.GetVertex(tv.a)).Distance(an.a0);
                    double d1 = (tv.b == v ? pNew : work.GetVertex(tv.b)).Distance(an.a1);
                    double d2 = (tv.c == v ? pNew : work.GetVertex(tv.c)).Distance(an.a2);
                    if (!(triCarry[t] + Math.Max(d0, Math.Max(d1, d2)) <= ml)) return false;
                }
                if (isAliveOrigVert.Contains(v) && ghostsByV.TryGetValue(v, out var gl)) {
                    foreach (var g in gl) {
                        Vector3d q0 = g.At.a == v ? pNew : (work.IsVertex(g.At.a) && isAliveOrigVert.Contains(g.At.a) ? work.GetVertex(g.At.a) : origM.GetVertex(g.At.a));
                        Vector3d q1 = g.At.b == v ? pNew : (work.IsVertex(g.At.b) && isAliveOrigVert.Contains(g.At.b) ? work.GetVertex(g.At.b) : origM.GetVertex(g.At.b));
                        Vector3d q2 = g.At.c == v ? pNew : (work.IsVertex(g.At.c) && isAliveOrigVert.Contains(g.At.c) ? work.GetVertex(g.At.c) : origM.GetVertex(g.At.c));
                        if (!(g.Carry + Math.Max(q0.Distance(g.A0), Math.Max(q1.Distance(g.A1), q2.Distance(g.A2))) <= ml)) return false;
                    }
                }
                return true;
            }

            var degSet = new HashSet<int>();
            foreach (int t in work.TriangleIndices()) if (IsDeg(t)) degSet.Add(t);

            var stuckSet = new HashSet<int>();
            void InvalidateNear(IEnumerable<int> verts)
            {
                foreach (int v in verts) {
                    if (!work.IsVertex(v)) continue;
                    foreach (int t in work.VtxTrianglesItr(v)) stuckSet.Remove(t);
                    foreach (int nb in work.VtxVerticesItr(v))
                        foreach (int t in work.VtxTrianglesItr(nb)) stuckSet.Remove(t);
                }
            }

            // Build local-frame 26 directions + exact triangle normals & edge perpendiculars (100% rotation-invariant!)
            List<Vector3d> LocalMoveDirs(DMesh3 mRef, int mv, IEnumerable<int> refTris)
            {
                var dirs = new List<Vector3d>();
                void AddU(Vector3d d) {
                    double len = d.Length;
                    if (!d.IsFinite || len <= 0) return;
                    d /= len;
                    for (int i = 0; i < dirs.Count; ++i)
                        if (Math.Abs(dirs[i].Dot(d)) > 0.995) return;
                    dirs.Add(d);
                }
                Vector3d longestEdge = Vector3d.Zero;
                double longestLen = 0;
                Vector3d sumN = Vector3d.Zero;
                foreach (int t in refTris) {
                    if (!mRef.IsTriangle(t)) continue;
                    Index3i tv = mRef.GetTriangle(t);
                    Vector3d a = mRef.GetVertex(tv.a), b = mRef.GetVertex(tv.b), c = mRef.GetVertex(tv.c);
                    Vector3d n = (b - a).Cross(c - a);
                    if (n.Length > 0) {
                        Vector3d un = Unit(n);
                        AddU(un);
                        sumN += un;
                    }
                    Vector3d[] es = { b - a, c - b, a - c };
                    foreach (var e in es) {
                        double el = e.Length;
                        if (el > longestLen) { longestLen = el; longestEdge = e; }
                        if (el > 0 && n.Length > 0) AddU(Unit(n).Cross(e / el));
                    }
                }
                BuildLocalFrame(longestEdge, sumN, out var e1, out var e2, out var e3);
                for (int ix = -1; ix <= 1; ++ix)
                    for (int iy = -1; iy <= 1; ++iy)
                        for (int iz = -1; iz <= 1; ++iz)
                            if (ix != 0 || iy != 0 || iz != 0)
                                AddU(ix * e1 + iy * e2 + iz * e3);
                return dirs;
            }

            // Unblock-Split + Collapse on edge (vRem -> vKeep)
            bool TryUnblockSplitCollapse(int vRem, int vKeep, int maxBlockers, bool allowTinyMove)
            {
                if (stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) return false;
                if (!work.IsVertex(vRem) || !work.IsVertex(vKeep)) return false;
                if (lockedBndVerts.Contains(vRem) || lockedBndVerts.Contains(vKeep)) return false;
                if (work.IsBoundaryVertex(vRem) || work.IsBoundaryVertex(vKeep)) return false;
                int eid = work.FindEdge(vRem, vKeep);
                if (eid == DMesh3.InvalidID || work.IsBoundaryEdge(eid)) return false;

                int comp = vComp[vRem];
                double ml = snap.MaxLengthC[comp];
                double elen = work.GetVertex(vRem).Distance(work.GetVertex(vKeep));
                if (elen > ml * 0.99) return false;

                Index2i eo = work.GetEdgeOpposingV(eid);
                var nRem = new HashSet<int>(work.VtxVerticesItr(vRem));
                nRem.IntersectWith(work.VtxVerticesItr(vKeep));
                var blockers = nRem.Where(w => w != eo.a && w != eo.b).OrderBy(w => w).ToList();
                if (blockers.Count > maxBlockers) return false;
                if (allowTinyMove && blockers.Count > 1) return false;

                double[] fracs = blockers.Count == 0 ? new[] { 0.0 } : new[] { 0.5, 0.25, 0.75 };
                bool[] legModes = blockers.Count == 0 ? new[] { false } : new[] { false, true };

                foreach (bool splitOnKeep in legModes) {
                    foreach (double frac in fracs) {
                        if (stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) return false;
                        stats.Stage1CandidateChecks++;

                        var splits = new List<(int u, int w, Vector3d p)>();
                        bool splitOk = true;
                        var remT = new HashSet<int>();
                        foreach (int t in work.VtxTrianglesItr(vRem)) remT.Add(t);
                        if (allowTinyMove) foreach (int t in work.VtxTrianglesItr(vKeep)) remT.Add(t);

                        foreach (int w in blockers) {
                            int u = splitOnKeep ? vKeep : vRem;
                            int se = work.FindEdge(u, w);
                            if (se == DMesh3.InvalidID || work.IsBoundaryEdge(se)) { splitOk = false; break; }
                            Index2i set = work.GetEdgeT(se);
                            remT.Add(set.a);
                            if (set.b != DMesh3.InvalidID) remT.Add(set.b);
                            Vector3d pS = (1.0 - frac) * work.GetVertex(u) + frac * work.GetVertex(w);
                            if (PositionOccupiedByOther(pS, -1)) { splitOk = false; break; }
                            splits.Add((u, w, pS));
                        }
                        if (!splitOk) continue;

                        var sub = new DMesh3();
                        var g2s = new Dictionary<int, int>();
                        int MapS(int gv) { if (!g2s.TryGetValue(gv, out int sv)) g2s[gv] = sv = sub.AppendVertex(work.GetVertex(gv)); return sv; }
                        bool subOk = true;
                        foreach (int t in remT) {
                            Index3i tv = work.GetTriangle(t);
                            if (sub.AppendTriangle(MapS(tv.a), MapS(tv.b), MapS(tv.c)) < 0) { subOk = false; break; }
                        }
                        if (!subOk) continue;

                        foreach (var (u, w, pS) in splits) {
                            int se = sub.FindEdge(g2s[u], g2s[w]);
                            if (se == DMesh3.InvalidID || sub.SplitEdge(se, out var sinfo) != MeshResult.Ok) { subOk = false; break; }
                            sub.SetVertex(sinfo.vNew, pS);
                        }
                        if (!subOk) continue;

                        int sce = sub.FindEdge(g2s[vRem], g2s[vKeep]);
                        if (sce == DMesh3.InvalidID || sub.CollapseEdge(g2s[vKeep], g2s[vRem], out _) != MeshResult.Ok) continue;

                        int degBefore = remT.Count(t => IsDeg(t));
                        var addTris = new List<(Vector3d a, Vector3d b, Vector3d c)>();
                        int degAfter = 0;
                        foreach (int st in sub.TriangleIndices()) {
                            Index3i tv = sub.GetTriangle(st);
                            Vector3d a = sub.GetVertex(tv.a), b = sub.GetVertex(tv.b), c = sub.GetVertex(tv.c);
                            addTris.Add((a, b, c));
                            if (IsTriDeg(a, b, c, comp)) degAfter++;
                        }

                        Vector3d? extraKeepPos = null;
                        double extraDist = 0;

                        if (!allowTinyMove) {
                            if (degAfter >= degBefore) continue;
                            if (!BudgetOk(remT, elen, comp, vRem, out double _)) continue;
                            if (HasIntersection(addTris, remT)) continue;
                        } else {
                            if (degAfter > degBefore || degAfter == 0) continue;
                            if (HasIntersection(addTris, remT)) continue;
                            // Try tiny local-frame move of vKeep inside remaining D1 room
                            int sKeep = g2s[vKeep];
                            Vector3d pKeep0 = sub.GetVertex(sKeep);
                            var dirs = LocalMoveDirs(sub, sKeep, sub.VtxTrianglesItr(sKeep));
                            int checks = 0;
                            bool found = false;
                            foreach (double sc in RelativeLookaheadScales) {
                                double step = sc * ml;
                                if (step + elen > ml * 0.9) continue;
                                foreach (var dir in dirs) {
                                    foreach (double sgn in new[] { 1.0, -1.0 }) {
                                        if (++checks > limits.Stage1MaxMoveLookaheadChecks || stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) break;
                                        stats.Stage1CandidateChecks++;
                                        Vector3d candP = pKeep0 + (sgn * step) * dir;
                                        if (!MoveVertexInsideD1(vKeep, candP, remT)) continue;
                                        if (!BudgetOk(remT, elen + step, comp, vRem, out _)) continue;
                                        sub.SetVertex(sKeep, candP);
                                        var candTris = new List<(Vector3d, Vector3d, Vector3d)>();
                                        int cd = 0;
                                        foreach (int st in sub.TriangleIndices()) {
                                            Index3i tv = sub.GetTriangle(st);
                                            Vector3d a = sub.GetVertex(tv.a), b = sub.GetVertex(tv.b), c = sub.GetVertex(tv.c);
                                            candTris.Add((a, b, c));
                                            if (IsTriDeg(a, b, c, comp)) cd++;
                                        }
                                        if (cd < degBefore && !HasIntersection(candTris, remT)) {
                                            extraKeepPos = candP;
                                            extraDist = step;
                                            found = true;
                                            break;
                                        }
                                    }
                                    if (found || checks > limits.Stage1MaxMoveLookaheadChecks) break;
                                }
                                if (found || checks > limits.Stage1MaxMoveLookaheadChecks) break;
                            }
                            if (!found) continue;
                        }

                        if (!BudgetOk(remT, elen + extraDist, comp, vRem, out double newCarry)) continue;

                        // COMMIT onto work!
                        foreach (int t in remT) { grid.Remove(t); degSet.Remove(t); isAliveOrigTri.Remove(t); }
                        UnregPos(vRem);
                        isAliveOrigVert.Remove(vRem);
                        var createdVerts = new List<int>();
                        foreach (var (u, w, pS) in splits) {
                            int se = work.FindEdge(u, w);
                            if (work.SplitEdge(se, out var sinfo) != MeshResult.Ok) return false;
                            work.SetVertex(sinfo.vNew, pS);
                            isAliveOrigVert.Remove(sinfo.vNew);
                            addedVerts.Add(sinfo.vNew);
                            vComp[sinfo.vNew] = comp;
                            RegPos(sinfo.vNew);
                            createdVerts.Add(sinfo.vNew);
                        }
                        if (work.CollapseEdge(vKeep, vRem, out _) != MeshResult.Ok) return false;
                        if (extraKeepPos.HasValue) {
                            UnregPos(vKeep);
                            work.SetVertex(vKeep, extraKeepPos.Value);
                            RegPos(vKeep);
                        }

                        var touchedTids = new HashSet<int>();
                        foreach (int t in work.VtxTrianglesItr(vKeep)) touchedTids.Add(t);
                        foreach (int cv in createdVerts) foreach (int t in work.VtxTrianglesItr(cv)) touchedTids.Add(t);
                        foreach (int t in remT) if (work.IsTriangle(t)) touchedTids.Add(t);

                        foreach (int t in touchedTids) {
                            grid.Remove(t); grid.Insert(t);
                            isAliveOrigTri.Remove(t);
                            Index3i tv = work.GetTriangle(t);
                            triCarry[t] = newCarry;
                            triAnchor[t] = (work.GetVertex(tv.a), work.GetVertex(tv.b), work.GetVertex(tv.c));
                            if (IsDeg(t)) degSet.Add(t); else degSet.Remove(t);
                        }
                        var invV = new List<int>(createdVerts) { vKeep };
                        InvalidateNear(invV);

                        stats.Stage1Steps++;
                        if (extraKeepPos.HasValue) stats.Stage1FlipMoveCombos++;
                        else if (splits.Count > 0) stats.Stage1UnblockCollapses++;
                        else stats.Stage1PlainCollapses++;
                        return true;
                    }
                }
                return false;
            }

            // Unblock-Split + Flip on edge (u, v) (+ optional tiny 1-vertex move)
            bool TryUnblockSplitFlip(int u, int v, bool allowTinyMove)
            {
                if (stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) return false;
                if (!work.IsVertex(u) || !work.IsVertex(v)) return false;
                int eid = work.FindEdge(u, v);
                if (eid == DMesh3.InvalidID || work.IsBoundaryEdge(eid)) return false;
                int comp = vComp[u];
                double ml = snap.MaxLengthC[comp];
                Index2i et = work.GetEdgeT(eid);
                Index2i eo = work.GetEdgeOpposingV(eid);
                int c = eo.a, d = eo.b;
                int blockEid = work.FindEdge(c, d);
                bool needSplit = blockEid != DMesh3.InvalidID;
                if (needSplit && work.IsBoundaryEdge(blockEid)) return false;

                double segD = DistSegSeg(work.GetVertex(u), work.GetVertex(v), work.GetVertex(c), work.GetVertex(d));
                double delta = 2.0 * segD;
                if (delta > ml * 0.99) return false;

                var baseRemT = new HashSet<int> { et.a, et.b };
                if (needSplit) {
                    Index2i bet = work.GetEdgeT(blockEid);
                    baseRemT.Add(bet.a);
                    if (bet.b != DMesh3.InvalidID) baseRemT.Add(bet.b);
                }

                double[] fracs = needSplit ? new[] { 0.5, 0.25, 0.75 } : new[] { 0.0 };
                foreach (double frac in fracs) {
                    if (stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) return false;
                    stats.Stage1CandidateChecks++;

                    Vector3d pS = needSplit ? ((1.0 - frac) * work.GetVertex(c) + frac * work.GetVertex(d)) : Vector3d.Zero;
                    if (needSplit && PositionOccupiedByOther(pS, -1)) continue;

                    var sub = new DMesh3();
                    var g2s = new Dictionary<int, int>();
                    int MapS(int gv) { if (!g2s.TryGetValue(gv, out int sv)) g2s[gv] = sv = sub.AppendVertex(work.GetVertex(gv)); return sv; }
                    bool subOk = true;
                    foreach (int t in baseRemT) {
                        Index3i tv = work.GetTriangle(t);
                        if (sub.AppendTriangle(MapS(tv.a), MapS(tv.b), MapS(tv.c)) < 0) { subOk = false; break; }
                    }
                    if (!subOk) continue;

                    int sNewV = -1;
                    if (needSplit) {
                        int sbe = sub.FindEdge(g2s[c], g2s[d]);
                        if (sbe == DMesh3.InvalidID || sub.SplitEdge(sbe, out var sinfo) != MeshResult.Ok) continue;
                        sub.SetVertex(sinfo.vNew, pS);
                        sNewV = sinfo.vNew;
                    }
                    int sfe = sub.FindEdge(g2s[u], g2s[v]);
                    if (sfe == DMesh3.InvalidID || sub.FlipEdge(sfe, out _) != MeshResult.Ok) continue;

                    int degBefore = baseRemT.Count(t => IsDeg(t));
                    var addTris = new List<(Vector3d, Vector3d, Vector3d)>();
                    int degAfter = 0;
                    foreach (int st in sub.TriangleIndices()) {
                        Index3i tv = sub.GetTriangle(st);
                        Vector3d a = sub.GetVertex(tv.a), b = sub.GetVertex(tv.b), cc = sub.GetVertex(tv.c);
                        addTris.Add((a, b, cc));
                        if (IsTriDeg(a, b, cc, comp)) degAfter++;
                    }

                    int movedOrigV = -1;
                    Vector3d movedPos = Vector3d.Zero;
                    double extraMoveDist = 0;
                    var finalRemT = new HashSet<int>(baseRemT);

                    if (!allowTinyMove) {
                        if (degAfter >= degBefore) continue;
                        if (!BudgetOk(baseRemT, delta, comp, -1, out _)) continue;
                        if (HasIntersection(addTris, baseRemT)) continue;
                    } else {
                        if (degAfter > degBefore || degAfter == 0) continue;
                        if (HasIntersection(addTris, baseRemT)) continue;
                        // Try moving 1 of {u, v, c, d} by tiny local-frame step (keeping all incident triangles non-degenerate & non-intersecting!)
                        int[] candVerts = { u, v, c, d };
                        int checks = 0;
                        bool found = false;
                        foreach (int mv in candVerts) {
                            if (lockedBndVerts.Contains(mv) || work.IsBoundaryVertex(mv)) continue;
                            var starMv = new HashSet<int>(baseRemT);
                            foreach (int t in work.VtxTrianglesItr(mv)) starMv.Add(t);
                            int starDegBefore = starMv.Count(t => IsDeg(t));
                            Vector3d p0 = work.GetVertex(mv);

                            // Build star submesh with the flip already applied
                            var mSub = new DMesh3();
                            var mg2s = new Dictionary<int, int>();
                            int MapM(int gv) { if (!mg2s.TryGetValue(gv, out int sv)) mg2s[gv] = sv = mSub.AppendVertex(work.GetVertex(gv)); return sv; }
                            bool mOk = true;
                            foreach (int t in starMv) {
                                Index3i tv = work.GetTriangle(t);
                                if (mSub.AppendTriangle(MapM(tv.a), MapM(tv.b), MapM(tv.c)) < 0) { mOk = false; break; }
                            }
                            if (!mOk) continue;
                            if (needSplit) {
                                int msbe = mSub.FindEdge(mg2s[c], mg2s[d]);
                                if (msbe == DMesh3.InvalidID || mSub.SplitEdge(msbe, out var msi) != MeshResult.Ok) continue;
                                mSub.SetVertex(msi.vNew, pS);
                            }
                            int msfe = mSub.FindEdge(mg2s[u], mg2s[v]);
                            if (msfe == DMesh3.InvalidID || mSub.FlipEdge(msfe, out _) != MeshResult.Ok) continue;

                            int sMv = mg2s[mv];
                            var dirs = LocalMoveDirs(mSub, sMv, mSub.VtxTrianglesItr(sMv));
                            foreach (double sc in RelativeLookaheadScales) {
                                double step = sc * ml;
                                if (step + delta > ml * 0.9) continue;
                                foreach (var dir in dirs) {
                                    foreach (double sgn in new[] { 1.0, -1.0 }) {
                                        if (++checks > limits.Stage1MaxMoveLookaheadChecks || stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) break;
                                        stats.Stage1CandidateChecks++;
                                        Vector3d candP = p0 + (sgn * step) * dir;
                                        if (!MoveVertexInsideD1(mv, candP, baseRemT)) continue;
                                        if (!BudgetOk(baseRemT, delta + step, comp, -1, out _)) continue;
                                        mSub.SetVertex(sMv, candP);
                                        var candTris = new List<(Vector3d, Vector3d, Vector3d)>();
                                        int cd = 0;
                                        foreach (int st in mSub.TriangleIndices()) {
                                            Index3i tv = mSub.GetTriangle(st);
                                            Vector3d a = mSub.GetVertex(tv.a), b = mSub.GetVertex(tv.b), cc = mSub.GetVertex(tv.c);
                                            candTris.Add((a, b, cc));
                                            if (IsTriDeg(a, b, cc, comp)) cd++;
                                        }
                                        if (cd < starDegBefore && !HasIntersection(candTris, starMv)) {
                                            movedOrigV = mv;
                                            movedPos = candP;
                                            extraMoveDist = step;
                                            finalRemT = starMv;
                                            found = true;
                                            break;
                                        }
                                    }
                                    if (found || checks > limits.Stage1MaxMoveLookaheadChecks) break;
                                }
                                if (found || checks > limits.Stage1MaxMoveLookaheadChecks) break;
                            }
                            if (found) break;
                        }
                        if (!found) continue;
                    }

                    if (!BudgetOk(baseRemT, delta + extraMoveDist, comp, -1, out double newCarry)) continue;

                    // COMMIT!
                    foreach (int t in finalRemT) { grid.Remove(t); degSet.Remove(t); }
                    foreach (int t in baseRemT) isAliveOrigTri.Remove(t);
                    int newV = -1;
                    if (needSplit) {
                        int be = work.FindEdge(c, d);
                        if (work.SplitEdge(be, out var sinfo) != MeshResult.Ok) return false;
                        work.SetVertex(sinfo.vNew, pS);
                        isAliveOrigVert.Remove(sinfo.vNew);
                        addedVerts.Add(sinfo.vNew);
                        vComp[sinfo.vNew] = comp;
                        RegPos(sinfo.vNew);
                        newV = sinfo.vNew;
                    }
                    int fe = work.FindEdge(u, v);
                    if (work.FlipEdge(fe, out _) != MeshResult.Ok) return false;
                    if (movedOrigV >= 0) {
                        UnregPos(movedOrigV);
                        work.SetVertex(movedOrigV, movedPos);
                        RegPos(movedOrigV);
                    }

                    var topoTouched = new HashSet<int>(baseRemT);
                    if (newV >= 0) foreach (int t in work.VtxTrianglesItr(newV)) topoTouched.Add(t);
                    var allTouched = new HashSet<int>(finalRemT);
                    allTouched.UnionWith(topoTouched);

                    foreach (int t in allTouched) {
                        if (!work.IsTriangle(t)) continue;
                        grid.Remove(t); grid.Insert(t);
                        if (topoTouched.Contains(t)) {
                            isAliveOrigTri.Remove(t);
                            Index3i tv = work.GetTriangle(t);
                            triCarry[t] = newCarry;
                            triAnchor[t] = (work.GetVertex(tv.a), work.GetVertex(tv.b), work.GetVertex(tv.c));
                        }
                        if (IsDeg(t)) degSet.Add(t); else degSet.Remove(t);
                    }
                    var invV = new List<int> { u, v, c, d };
                    if (newV >= 0) invV.Add(newV);
                    InvalidateNear(invV);

                    stats.Stage1Steps++;
                    if (movedOrigV >= 0) stats.Stage1FlipMoveCombos++;
                    else if (needSplit) stats.Stage1UnblockFlips++;
                    else stats.Stage1PlainFlips++;
                    return true;
                }
                return false;
            }

            // Main count-limited Stage 1 pass loop
            int pass = 0;
            bool progress = true;
            while (degSet.Count > 0 && pass < limits.Stage1MaxDegPasses && stats.Stage1Steps < limits.Stage1MaxTotalSteps
                   && stats.Stage1CandidateChecks < limits.Stage1MaxCandidateChecks && progress) {
                progress = false;
                pass++;
                var curDegs = degSet.Where(t => !stuckSet.Contains(t)).OrderBy(t => {
                    Index3i tv = work.GetTriangle(t);
                    Vector3d a = work.GetVertex(tv.a), b = work.GetVertex(tv.b), c = work.GetVertex(tv.c);
                    return Math.Min(a.Distance(b), Math.Min(b.Distance(c), c.Distance(a)));
                }).ThenBy(t => t).ToList();

                foreach (int dt in curDegs) {
                    if (stats.Stage1Steps >= limits.Stage1MaxTotalSteps || stats.Stage1CandidateChecks >= limits.Stage1MaxCandidateChecks) break;
                    if (!degSet.Contains(dt) || !work.IsTriangle(dt)) continue;
                    Index3i tv = work.GetTriangle(dt);
                    int[] vs = { tv.a, tv.b, tv.c };
                    var dirEdges = new List<(int u, int v, double len)>();
                    for (int i = 0; i < 3; ++i)
                        for (int j = 0; j < 3; ++j)
                            if (i != j)
                                dirEdges.Add((vs[i], vs[j], work.GetVertex(vs[i]).Distance(work.GetVertex(vs[j]))));
                    dirEdges.Sort((x, y) => { int c = x.len.CompareTo(y.len); return c != 0 ? c : x.u != y.u ? x.u.CompareTo(y.u) : x.v.CompareTo(y.v); });

                    bool cured = false;
                    // 1. Plain collapse (0 blockers, 0 moves)
                    foreach (var (u, v, _) in dirEdges)
                        if (TryUnblockSplitCollapse(u, v, maxBlockers: 0, allowTinyMove: false)) { cured = true; break; }

                    // 2. Plain flip (0 blockers, 0 moves)
                    if (!cured) {
                        for (int i = 0; i < 3 && !cured; ++i)
                            if (TryUnblockSplitFlip(vs[i], vs[(i + 1) % 3], allowTinyMove: false)) cured = true;
                    }

                    // 3. Unblock-split + collapse (1..Stage1MaxBlockers blockers, 0 moves)
                    if (!cured) {
                        for (int mb = 1; mb <= limits.Stage1MaxBlockers && !cured; ++mb)
                            foreach (var (u, v, _) in dirEdges)
                                if (TryUnblockSplitCollapse(u, v, maxBlockers: mb, allowTinyMove: false)) { cured = true; break; }
                    }

                    // 4. Unblock-split + flip (1 blocker on opposite edge, 0 moves) — handled by TryUnblockSplitFlip above;
                    //    Wait: TryUnblockSplitFlip already handles needSplit=true! So step 2 tried both plain AND 1-blocker unblock-split+flip!

                    // 5. Flip (or 1-blocker unblock-flip) + tiny 1-vertex move
                    if (!cured) {
                        for (int i = 0; i < 3 && !cured; ++i)
                            if (TryUnblockSplitFlip(vs[i], vs[(i + 1) % 3], allowTinyMove: true)) cured = true;
                    }

                    // 6. Collapse (or 1-blocker unblock-collapse) + tiny 1-vertex move
                    if (!cured) {
                        foreach (var (u, v, _) in dirEdges)
                            if (TryUnblockSplitCollapse(u, v, maxBlockers: 1, allowTinyMove: true)) { cured = true; break; }
                    }

                    if (cured) progress = true;
                    else stuckSet.Add(dt);
                }
            }

            var edit = ExtractStage1Diff(origM, work, isAliveOrigVert, isAliveOrigTri, stats.CaseId);
            return new Stage1Output {
                Edit = edit,
                WorkMesh = work,
                TriCarry = triCarry,
                TriAnchor = triAnchor,
                AddedVerts = addedVerts,
                StepsApplied = stats.Stage1Steps
            };
        }

        static CureEdit ExtractStage1Diff(DMesh3 origM, DMesh3 work, HashSet<int> isAliveOrigVert, HashSet<int> isAliveOrigTri, string caseId)
        {
            var edit = new CureEdit { CaseId = caseId, Method = "stage1_topo" };
            var newVidToLocal = new Dictionary<int, int>();
            int nextLocal = -1;
            foreach (int v in work.VertexIndices()) {
                if (work.GetVtxTriangleCount(v) == 0) continue;
                if (!isAliveOrigVert.Contains(v)) {
                    int lid = nextLocal--;
                    newVidToLocal[v] = lid;
                    edit.AddedVertices.Add((lid, work.GetVertex(v)));
                } else if (work.GetVertex(v) != origM.GetVertex(v)) {
                    edit.MovedVertices[v] = work.GetVertex(v);
                }
            }
            int MapV(int v) => newVidToLocal.TryGetValue(v, out int lid) ? lid : v;

            foreach (int t in origM.TriangleIndices()) {
                if (!isAliveOrigTri.Contains(t) || !work.IsTriangle(t))
                    edit.RemovedTids.Add(t);
            }
            foreach (int t in work.TriangleIndices()) {
                if (!isAliveOrigTri.Contains(t)) {
                    Index3i tv = work.GetTriangle(t);
                    edit.AddedTriangles.Add(new Index3i(MapV(tv.a), MapV(tv.b), MapV(tv.c)));
                }
            }
            return edit;
        }

        // =========================================================================
        // STAGE 2: PER-CLUSTER MULTI-VERTEX D1 SOLVER (STRICTLY COUNT-LIMITED)
        // =========================================================================

        sealed class BallConstraint
        {
            public Vector3d Center;
            public double Carry;
            public double BaseMl;
        }

        sealed class ClusterProblem
        {
            public int NV, NT, NG;
            public int[] Oid, PointId, Comp;
            public Vector3d[] OrigPos;
            public bool[] IsCore, IsClose, IsRing1, IsOrigFixed, IsLockedOpenBnd;
            public double[] VertMl;
            public double PatchMaxLength;
            public bool HasCrossedContacts;

            public Index3i[] TriV;
            public Vector3d[,] TriAnchor;
            public double[] TriCarry, TriAreaEps, TriMl;
            public bool[] TriDefect;
            public bool[] TriOpen;           // null: the order at contact edges is asked of open sheets too

            public int[,] GhostPatchV;
            public Vector3d[,] GhostAnchor;
            public double[] GhostCarry, GhostMl;

            public List<BallConstraint>[] VertBalls;
        }

        struct ClusterEval
        {
            public int Intersections, Degenerate, FalseContacts, CrossedContacts;
            public bool DriftOk, GhostsOk;
            public double SmoothCost;
            public int TotalDefects => Intersections + Degenerate + FalseContacts + CrossedContacts;
            public bool IsClean => TotalDefects == 0 && DriftOk && GhostsOk;
        }

        /// <summary>Measurement only: near pairs looked at in all tries on this thread.</summary>
        [ThreadStatic] public static long SearchWork;

        sealed class ClusterEvaluator
        {
            public readonly ClusterProblem P;
            public readonly int[] MovableVerts;
            public readonly bool[] IsMovable;
            public readonly int[] ActiveTris;
            public readonly bool[] IsActiveTri;
            public readonly double Scale;
            public readonly bool CoupleSamePointId;
            public readonly int[] GroupOf;       // rigid coupled group id per vertex (if CoupleSamePointId)
            public readonly List<int>[] Groups;  // vertices per movable group

            readonly AxisAlignedBox3d[] boxes;
            readonly Triangle3d[] tris;
            readonly Index3i[] cidx;
            readonly Dictionary<Vector3d, int> firstAtPos = new Dictionary<Vector3d, int>(256);
            readonly bool[] isStaticContext;
            readonly int[] staticSorted;
            readonly double[] staticMinX;
            readonly double[] staticMaxXPrefix;

            public ClusterEvaluator(ClusterProblem p, bool unlockOrigFixed, bool includeRing1, double scale, bool coupleSamePointId)
            {
                P = p;
                Scale = scale;
                CoupleSamePointId = coupleSamePointId;
                IsMovable = new bool[p.NV];
                var mv = new List<int>();
                for (int v = 0; v < p.NV; ++v) {
                    if (p.IsLockedOpenBnd[v]) continue;
                    bool eligible = p.IsCore[v] || p.IsClose[v] || (includeRing1 && p.IsRing1[v]);
                    if (!eligible) continue;
                    if (!unlockOrigFixed && p.IsOrigFixed[v]) continue;
                    IsMovable[v] = true;
                    mv.Add(v);
                }

                // If coupling same-PointId vertices, freeze any group that touches a non-movable vertex!
                GroupOf = new int[p.NV];
                for (int v = 0; v < p.NV; ++v) GroupOf[v] = -1;
                var grpList = new List<List<int>>();

                if (coupleSamePointId) {
                    var byPosPid = new Dictionary<(Vector3d, int), List<int>>();
                    for (int v = 0; v < p.NV; ++v) {
                        int pid = p.PointId[v];
                        if (pid < 0) continue;
                        var key = (ExactVerifier.NormPos(p.OrigPos[v]), pid);
                        if (!byPosPid.TryGetValue(key, out var l)) byPosPid[key] = l = new List<int>(1);
                        l.Add(v);
                    }
                    var grouped = new HashSet<int>();
                    foreach (var l in byPosPid.Values) {
                        if (l.Count < 2) continue;
                        bool anyLocked = l.Any(v => !IsMovable[v]);
                        if (anyLocked) {
                            foreach (int v in l) IsMovable[v] = false;
                        } else {
                            int gid = grpList.Count;
                            grpList.Add(l);
                            foreach (int v in l) { GroupOf[v] = gid; grouped.Add(v); }
                        }
                    }
                    mv.Clear();
                    for (int v = 0; v < p.NV; ++v) {
                        if (!IsMovable[v]) continue;
                        mv.Add(v);
                        if (!grouped.Contains(v)) {
                            int gid = grpList.Count;
                            grpList.Add(new List<int> { v });
                            GroupOf[v] = gid;
                        }
                    }
                } else {
                    for (int i = 0; i < mv.Count; ++i) {
                        GroupOf[mv[i]] = i;
                        grpList.Add(new List<int> { mv[i] });
                    }
                }

                MovableVerts = mv.ToArray();
                Groups = grpList.ToArray();

                IsActiveTri = new bool[p.NT];
                isStaticContext = new bool[p.NT];
                var at = new List<int>();
                var stList = new List<int>();
                for (int t = 0; t < p.NT; ++t) {
                    Index3i tv = p.TriV[t];
                    if (IsMovable[tv.a] || IsMovable[tv.b] || IsMovable[tv.c]) {
                        IsActiveTri[t] = true;
                        at.Add(t);
                    } else {
                        isStaticContext[t] = true;
                        stList.Add(t);
                    }
                }
                ActiveTris = at.ToArray();

                boxes = new AxisAlignedBox3d[p.NT];
                tris = new Triangle3d[p.NT];
                cidx = new Index3i[p.NT];

                // Precompute static context triangle geometry & AABBs once, sorted by Min.x!
                for (int k = 0; k < stList.Count; ++k) {
                    int t = stList[k];
                    Index3i tv = p.TriV[t];
                    Vector3d a = p.OrigPos[tv.a], b = p.OrigPos[tv.b], c = p.OrigPos[tv.c];
                    tris[t] = new Triangle3d(a, b, c);
                    var bx = new AxisAlignedBox3d(a); bx.Contain(b); bx.Contain(c);
                    boxes[t] = bx;
                }
                stList.Sort((i, j) => boxes[i].Min.x.CompareTo(boxes[j].Min.x));
                staticSorted = stList.ToArray();
                staticMinX = new double[staticSorted.Length];
                staticMaxXPrefix = new double[staticSorted.Length];
                double runMax = double.NegativeInfinity;
                for (int k = 0; k < staticSorted.Length; ++k) {
                    var b = boxes[staticSorted[k]];
                    staticMinX[k] = b.Min.x;
                    if (b.Max.x > runMax) runMax = b.Max.x;
                    staticMaxXPrefix[k] = runMax;
                }
            }

            public bool IsGroupInsideKv(int gid, Vector3d target)
            {
                if (!target.IsFinite) return false;
                var grp = Groups[gid];
                for (int gi = 0; gi < grp.Count; ++gi) {
                    int v = grp[gi];
                    var bl = P.VertBalls[v];
                    for (int i = 0; i < bl.Count; ++i) {
                        var b = bl[i];
                        if (!(b.Carry + target.Distance(b.Center) <= Scale * b.BaseMl))
                            return false;
                    }
                }
                return true;
            }

            public Vector3d ProjectGroupIntoKv(int gid, Vector3d target)
            {
                if (IsGroupInsideKv(gid, target)) return target;
                var grp = Groups[gid];
                Vector3d x = target;
                for (int iter = 0; iter < 12; ++iter) {
                    bool changed = false;
                    for (int gi = 0; gi < grp.Count; ++gi) {
                        var bl = P.VertBalls[grp[gi]];
                        for (int i = 0; i < bl.Count; ++i) {
                            var b = bl[i];
                            double rSafe = Math.Max(0.0, Scale * b.BaseMl - b.Carry) * (1.0 - 1e-13);
                            Vector3d diff = x - b.Center;
                            double d = diff.Length;
                            if (d > rSafe && d > 0) {
                                x = b.Center + (rSafe / d) * diff;
                                changed = true;
                            }
                        }
                    }
                    if (!changed) break;
                }
                if (IsGroupInsideKv(gid, x)) return x;
                Vector3d o = P.OrigPos[grp[0]];
                double lo = 0.0, hi = 1.0;
                for (int it = 0; it < 40; ++it) {
                    double mid = 0.5 * (lo + hi);
                    Vector3d cand = o + mid * (x - o);
                    if (IsGroupInsideKv(gid, cand)) lo = mid; else hi = mid;
                }
                return o + lo * (x - o);
            }

            public void SetGroupPos(Vector3d[] pos, int gid, Vector3d newP)
            {
                var grp = Groups[gid];
                for (int i = 0; i < grp.Count; ++i) pos[grp[i]] = newP;
            }

            // The search moves few corners at a time, so most pairs of triangles were tested before in just this place: remember the answers.
            (Triangle3d G, Index3i C, long Id)[][] seenTri; long nextId; readonly Dictionary<(long, long), bool> seenPair = new Dictionary<(long, long), bool>(); long[] triId;

            void Remember(int t)
            {
                seenTri ??= new (Triangle3d G, Index3i C, long Id)[P.NT][]; triId ??= new long[P.NT];
                var l = seenTri[t] ??= new (Triangle3d G, Index3i C, long Id)[4]; Triangle3d g = tris[t]; Index3i c = cidx[t]; int k = 0;
                while (k < 4 && !(l[k].Id > 0 && l[k].G.V0 == g.V0 && l[k].G.V1 == g.V1 && l[k].G.V2 == g.V2 && l[k].C.a == c.a && l[k].C.b == c.b && l[k].C.c == c.c)) k++;
                (Triangle3d G, Index3i C, long Id) e = k < 4 ? l[k] : (g, c, ++nextId);
                for (int i = Math.Min(k, 3); i > 0; --i) l[i] = l[i - 1];      // last used first
                l[0] = e; triId[t] = e.Id;
            }

            bool Crosses(int i, int j)
            {
                var key = (triId[i], triId[j]);
                if (seenPair.TryGetValue(key, out bool r)) return r;
                if (seenPair.Count > 2000000) seenPair.Clear();
                return seenPair[key] = ExactTriangleIntersection.IntersectsBeyondShared(cidx[i], ref tris[i], cidx[j], ref tris[j]);
            }

            int[][] nearPairs; (long I, long J, bool Hit)[][] lastTests; AxisAlignedBox3d[] reach;

            /// <summary>Lists once which pairs can meet while every corner stays within the limit; false if a triangle left that reach (then all pairs are tested).</summary>
            bool NearPairs()
            {
                if (nearPairs == null) {
                    reach = new AxisAlignedBox3d[ActiveTris.Length]; double far = 0;
                    foreach (int t in ActiveTris) far = Math.Max(far, 2.5 * Math.Max(1, Scale) * P.TriMl[t]);
                    for (int ai = 0; ai < reach.Length; ++ai) {
                        Index3i tv = P.TriV[ActiveTris[ai]]; var b = new AxisAlignedBox3d(P.OrigPos[tv.a]); b.Contain(P.OrigPos[tv.b]); b.Contain(P.OrigPos[tv.c]); b.Expand(far); reach[ai] = b;
                    }
                    var lists = new List<int>[reach.Length]; for (int ai = 0; ai < reach.Length; ++ai) lists[ai] = new List<int>();
                    var byX = Enumerable.Range(0, reach.Length).OrderBy(i => reach[i].Min.x).ToArray();
                    for (int k = 0; k < byX.Length; ++k)
                        for (int l = k + 1; l < byX.Length && reach[byX[l]].Min.x <= reach[byX[k]].Max.x; ++l)
                            if (ExactVerifier.BoxesTouch(reach[byX[k]], reach[byX[l]])) lists[Math.Min(byX[k], byX[l])].Add(Math.Max(byX[k], byX[l]));
                    nearPairs = new int[reach.Length][];
                    for (int ai = 0; ai < reach.Length; ++ai) {
                        lists[ai].Sort(); var l = lists[ai].Select(x => ActiveTris[x]).ToList();
                        for (int sk = UpperBoundStaticX(reach[ai].Max.x) - 1; sk >= 0 && staticMaxXPrefix[sk] >= reach[ai].Min.x; --sk)
                            if (ExactVerifier.BoxesTouch(reach[ai], boxes[staticSorted[sk]])) l.Add(staticSorted[sk]);
                        nearPairs[ai] = l.ToArray();
                    }
                    lastTests = nearPairs.Select(l => new (long I, long J, bool Hit)[2 * l.Length]).ToArray();
                }
                for (int ai = 0; ai < reach.Length; ++ai) {
                    AxisAlignedBox3d b = boxes[ActiveTris[ai]], r = reach[ai];
                    if (!(b.Min.x >= r.Min.x && b.Min.y >= r.Min.y && b.Min.z >= r.Min.z && b.Max.x <= r.Max.x && b.Max.y <= r.Max.y && b.Max.z <= r.Max.z)) return false;
                }
                return true;
            }

            public ClusterEval Evaluate(Vector3d[] pos, bool computeSmooth = true)
            {
                var res = new ClusterEval { DriftOk = true, GhostsOk = true };
                double smooth = 0.0;

                // 1. D1 triangle bounds on active triangles
                for (int ai = 0; ai < ActiveTris.Length; ++ai) {
                    int t = ActiveTris[ai];
                    Index3i tv = P.TriV[t];
                    double d = Math.Max(pos[tv.a].Distance(P.TriAnchor[t, 0]),
                               Math.Max(pos[tv.b].Distance(P.TriAnchor[t, 1]), pos[tv.c].Distance(P.TriAnchor[t, 2])));
                    double b = P.TriCarry[t] + d;
                    if (!(b <= Scale * P.TriMl[t])) {
                        res.DriftOk = false;
                        if (computeSmooth) smooth += 1e3 * (b - Scale * P.TriMl[t]) / Math.Max(P.TriMl[t], 1e-300);
                    }
                }

                // 2. Ghosts
                for (int g = 0; g < P.NG; ++g) {
                    double dmax = 0;
                    for (int k = 0; k < 3; ++k) {
                        int v = P.GhostPatchV[g, k];
                        if (v >= 0) {
                            double d = pos[v].Distance(P.GhostAnchor[g, k]);
                            if (d > dmax) dmax = d;
                        }
                    }
                    double b = P.GhostCarry[g] + dmax;
                    if (!(b <= Scale * P.GhostMl[g])) {
                        res.GhostsOk = false;
                        if (computeSmooth) smooth += 1e3 * (b - Scale * P.GhostMl[g]) / Math.Max(P.GhostMl[g], 1e-300);
                    }
                }

                // 3. Canonical position map & false contacts
                firstAtPos.Clear();
                bool hasPointIds = P.NV > 0 && P.PointId[0] >= 0;
                int fc = 0;
                bool anySharedPos = false;
                for (int v = 0; v < P.NV; ++v) {
                    Vector3d k = ExactVerifier.NormPos(pos[v]);
                    if (!firstAtPos.TryGetValue(k, out int prev)) {
                        firstAtPos[k] = v;
                    } else {
                        anySharedPos = true;
                        if (hasPointIds && P.PointId[prev] >= 0 && P.PointId[v] >= 0
                            && P.PointId[prev] != P.PointId[v] && (IsMovable[v] || IsMovable[prev]))
                            fc++;
                    }
                }
                res.FalseContacts = fc;

                // 4. Update active triangle geometry, canonical indices, and degeneracy
                int deg = 0;
                for (int t = 0; t < P.NT; ++t) {
                    Index3i tv = P.TriV[t];
                    if (IsActiveTri[t]) {
                        Vector3d a = pos[tv.a], b = pos[tv.b], c = pos[tv.c];
                        tris[t] = new Triangle3d(a, b, c);
                        var bx = new AxisAlignedBox3d(a); bx.Contain(b); bx.Contain(c);
                        boxes[t] = bx;
                        cidx[t] = new Index3i(firstAtPos[ExactVerifier.NormPos(a)], firstAtPos[ExactVerifier.NormPos(b)], firstAtPos[ExactVerifier.NormPos(c)]);
                        double area = 0.5 * (b - a).Cross(c - a).Length;
                        double aEps = P.TriAreaEps[t];
                        if (!(area >= aEps) || ExactTriangleIntersection.IsDegenerate(ref tris[t])) {
                            deg++;
                            if (computeSmooth) smooth += 1.0 + Math.Max(0.0, 1.05 * aEps - area) / Math.Max(aEps, 1e-300);
                        } else if (computeSmooth && area < 1.05 * aEps) {
                            smooth += 0.05 * (1.05 * aEps - area) / Math.Max(aEps, 1e-300);
                        }
                    } else {
                        Vector3d a = P.OrigPos[tv.a], b = P.OrigPos[tv.b], c = P.OrigPos[tv.c];
                        cidx[t] = new Index3i(firstAtPos[ExactVerifier.NormPos(a)], firstAtPos[ExactVerifier.NormPos(b)], firstAtPos[ExactVerifier.NormPos(c)]);
                    }
                    Remember(t);
                }
                res.Degenerate = deg;

                // 5. Exact closed-box intersections involving >= 1 active triangle (active-active + X-pruned active-static)
                int cross = 0;
                bool near = NearPairs(); if (near) foreach (var l in lastTests) SearchWork += l.Length / 2;
                for (int ai = 0; ai < ActiveTris.Length; ++ai) {
                    int i = ActiveTris[ai];
                    var bi = boxes[i];
                    // Active vs Active
                    if (near) {
                        // the same pairs in the same order (the sum below depends on it), without those that can never meet
                        int[] js = nearPairs[ai]; var last = lastTests[ai]; long idI = triId[i];
                        for (int k = 0; k < js.Length; ++k) {
                            int j = js[k]; long idJ = triId[j]; bool hit;
                            if (last[2 * k].I == idI && last[2 * k].J == idJ) hit = last[2 * k].Hit;
                            else {
                                hit = last[2 * k + 1].I == idI && last[2 * k + 1].J == idJ ? last[2 * k + 1].Hit : ExactVerifier.BoxesTouch(bi, boxes[j]) && Crosses(i, j);
                                last[2 * k + 1] = last[2 * k]; last[2 * k] = (idI, idJ, hit);
                            }
                            if (hit) {
                                cross++;
                                if (computeSmooth) smooth += 1.0 + PenetrationProxy(ref tris[i], ref tris[j]) / Math.Max(P.PatchMaxLength, 1e-300);
                            }
                        }
                        continue;
                    }
                    for (int aj = ai + 1; aj < ActiveTris.Length; ++aj) {
                        int j = ActiveTris[aj];
                        if (ExactVerifier.BoxesTouch(bi, boxes[j]) && Crosses(i, j)) {
                            cross++;
                            if (computeSmooth) smooth += 1.0 + PenetrationProxy(ref tris[i], ref tris[j]) / Math.Max(P.PatchMaxLength, 1e-300);
                        }
                    }
                    // Active vs Static (binary search upper bound on staticMinX <= bi.Max.x, walk backward while staticMaxXPrefix >= bi.Min.x)
                    int hi = UpperBoundStaticX(bi.Max.x);
                    for (int sk = hi - 1; sk >= 0; --sk) {
                        if (staticMaxXPrefix[sk] < bi.Min.x) break;
                        int j = staticSorted[sk];
                        if (ExactVerifier.BoxesTouch(bi, boxes[j]) && Crosses(i, j)) {
                            cross++;
                            if (computeSmooth) smooth += 1.0 + PenetrationProxy(ref tris[i], ref tris[j]) / Math.Max(P.PatchMaxLength, 1e-300);
                        }
                    }
                }
                res.Intersections = cross;

                // 6. Exact crossed contact edges whenever any two vertices share a position
                if (anySharedPos) {
                    res.CrossedContacts = CountPatchCrossedContacts(pos);
                    if (computeSmooth && res.CrossedContacts > 0) smooth += res.CrossedContacts;
                }

                res.SmoothCost = smooth;
                return res;
            }

            int UpperBoundStaticX(double maxX)
            {
                int lo = 0, hi = staticMinX.Length;
                while (lo < hi) {
                    int mid = (lo + hi) >> 1;
                    if (staticMinX[mid] <= maxX) lo = mid + 1;
                    else hi = mid;
                }
                return lo;
            }

            static double PenetrationProxy(ref Triangle3d a, ref Triangle3d b)
            {
                Vector3d na = (a.V1 - a.V0).Cross(a.V2 - a.V0);
                Vector3d nb = (b.V1 - b.V0).Cross(b.V2 - b.V0);
                double la = na.Length, lb = nb.Length;
                double best = double.PositiveInfinity;
                if (la > 0) {
                    Vector3d ua = na / la;
                    double p0 = a.V0.Dot(ua);
                    double b0 = b.V0.Dot(ua) - p0, b1 = b.V1.Dot(ua) - p0, b2 = b.V2.Dot(ua) - p0;
                    double ov = Math.Min(-Math.Min(b0, Math.Min(b1, b2)), Math.Max(b0, Math.Max(b1, b2)));
                    if (ov > 0 && ov < best) best = ov;
                }
                if (lb > 0) {
                    Vector3d ub = nb / lb;
                    double p0 = b.V0.Dot(ub);
                    double a0 = a.V0.Dot(ub) - p0, a1 = a.V1.Dot(ub) - p0, a2 = a.V2.Dot(ub) - p0;
                    double ov = Math.Min(-Math.Min(a0, Math.Min(a1, a2)), Math.Max(a0, Math.Max(a1, a2)));
                    if (ov > 0 && ov < best) best = ov;
                }
                if (double.IsInfinity(best))
                    best = 0.01 * ((a.V0 + a.V1 + a.V2) / 3.0).Distance((b.V0 + b.V1 + b.V2) / 3.0);
                return best;
            }

            Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>> staticEdges;
            readonly Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>> movingEdges = new Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>>();

            int CountPatchCrossedContacts(Vector3d[] pos)
            {
                if (P.TriOpen != null && P.TriOpen.All(x => x)) return 0;           // the order at open sheets is not judged
                void Add(Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>> edges, int t)
                {
                    Index3i f = P.TriV[t];
                    for (int j = 0; j < 3; ++j) {
                        Vector3d a = ExactVerifier.NormPos(pos[f[j]]);
                        Vector3d b = ExactVerifier.NormPos(pos[f[(j + 1) % 3]]);
                        if (a == b) continue;
                        int dir = LessPos(a, b) ? 1 : -1;
                        var key = dir > 0 ? (a, b) : (b, a);
                        if (!edges.TryGetValue(key, out var lst)) edges[key] = lst = new List<(int, Vector3d, int)>(4);
                        lst.Add((dir, ExactVerifier.NormPos(pos[f[(j + 2) % 3]]), t));
                    }
                }
                // triangles without a movable corner stay where they are; only edges of the others are judged
                if (staticEdges == null) {
                    staticEdges = new Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>>();
                    for (int t = 0; t < P.NT; ++t) if (!IsActiveTri[t]) Add(staticEdges, t);
                }
                movingEdges.Clear();
                for (int ai = 0; ai < ActiveTris.Length; ++ai) Add(movingEdges, ActiveTris[ai]);
                int bad = 0;
                foreach (var kv in movingEdges) {
                    var at = kv.Value;
                    if (staticEdges.TryGetValue(kv.Key, out var still)) at = at.Concat(still).OrderBy(x => x.Tid).ToList();
                    if (at.Count <= 2) continue;
                    int sum = 0;
                    bool flat = false;
                    foreach (var it in at) {
                        sum += it.Dir;
                        if (IsCollinearExact(kv.Key.Item1, kv.Key.Item2, it.Far) || (P.TriOpen != null && P.TriOpen[it.Tid])) flat = true;
                    }
                    if (sum != 0 || flat) continue;
                    if (!AlternatesExact(kv.Key.Item1, kv.Key.Item2, at)) bad++;
                }
                return bad;
            }

            public List<int> GetDefectGroups(Vector3d[] pos, List<int>[] adj, bool includeNeighbors)
            {
                Evaluate(pos, computeSmooth: false);
                var vSet = new HashSet<int>();
                for (int ai = 0; ai < ActiveTris.Length; ++ai) {
                    int i = ActiveTris[ai];
                    Index3i tv = P.TriV[i];
                    double area = 0.5 * (tris[i].V1 - tris[i].V0).Cross(tris[i].V2 - tris[i].V0).Length;
                    if (!(area >= P.TriAreaEps[i]) || ExactTriangleIntersection.IsDegenerate(ref tris[i])) {
                        if (IsMovable[tv.a]) vSet.Add(tv.a);
                        if (IsMovable[tv.b]) vSet.Add(tv.b);
                        if (IsMovable[tv.c]) vSet.Add(tv.c);
                    }
                    var bi = boxes[i];
                    for (int aj = ai + 1; aj < ActiveTris.Length; ++aj) {
                        int j = ActiveTris[aj];
                        if (ExactVerifier.BoxesTouch(bi, boxes[j]) && ExactTriangleIntersection.IntersectsBeyondShared(cidx[i], ref tris[i], cidx[j], ref tris[j])) {
                            Index3i tj = P.TriV[j];
                            foreach (int v in new[] { tv.a, tv.b, tv.c, tj.a, tj.b, tj.c }) if (IsMovable[v]) vSet.Add(v);
                        }
                    }
                    int hi = UpperBoundStaticX(bi.Max.x);
                    for (int sk = hi - 1; sk >= 0; --sk) {
                        if (staticMaxXPrefix[sk] < bi.Min.x) break;
                        int j = staticSorted[sk];
                        if (ExactVerifier.BoxesTouch(bi, boxes[j]) && ExactTriangleIntersection.IntersectsBeyondShared(cidx[i], ref tris[i], cidx[j], ref tris[j])) {
                            Index3i tj = P.TriV[j];
                            foreach (int v in new[] { tv.a, tv.b, tv.c, tj.a, tj.b, tj.c }) if (IsMovable[v]) vSet.Add(v);
                        }
                    }
                }
                // False contacts
                if (P.NV > 0 && P.PointId[0] >= 0) {
                    var seen = new Dictionary<Vector3d, int>();
                    for (int v = 0; v < P.NV; ++v) {
                        var k = ExactVerifier.NormPos(pos[v]);
                        if (!seen.TryGetValue(k, out int prev)) seen[k] = v;
                        else if (P.PointId[prev] != P.PointId[v]) {
                            if (IsMovable[v]) vSet.Add(v);
                            if (IsMovable[prev]) vSet.Add(prev);
                        }
                    }
                }
                if (includeNeighbors) {
                    foreach (int v in vSet.ToArray())
                        foreach (int nb in adj[v])
                            if (IsMovable[nb]) vSet.Add(nb);
                }
                var gSet = new HashSet<int>();
                foreach (int v in vSet) if (GroupOf[v] >= 0) gSet.Add(GroupOf[v]);
                if (gSet.Count == 0)
                    for (int g = 0; g < Groups.Length; ++g) gSet.Add(g);
                return gSet.OrderBy(g => g).ToList();
            }

            public double MaxD1Ratio(Vector3d[] pos)
            {
                double mx = 0;
                for (int ai = 0; ai < ActiveTris.Length; ++ai) {
                    int t = ActiveTris[ai];
                    Index3i tv = P.TriV[t];
                    double d = Math.Max(pos[tv.a].Distance(P.TriAnchor[t, 0]), Math.Max(pos[tv.b].Distance(P.TriAnchor[t, 1]), pos[tv.c].Distance(P.TriAnchor[t, 2])));
                    double r = (P.TriCarry[t] + d) / P.TriMl[t];
                    if (r > mx) mx = r;
                }
                for (int g = 0; g < P.NG; ++g) {
                    double d = 0;
                    for (int k = 0; k < 3; ++k) {
                        int v = P.GhostPatchV[g, k];
                        if (v >= 0) d = Math.Max(d, pos[v].Distance(P.GhostAnchor[g, k]));
                    }
                    double r = (P.GhostCarry[g] + d) / P.GhostMl[g];
                    if (r > mx) mx = r;
                }
                return mx;
            }
        }

        static bool IsBetterEval(ClusterEval a, ClusterEval b)
        {
            bool af = a.DriftOk && a.GhostsOk, bf = b.DriftOk && b.GhostsOk;
            if (af != bf) return af;
            if (a.TotalDefects != b.TotalDefects) return a.TotalDefects < b.TotalDefects;
            return a.SmoothCost < b.SmoothCost;
        }

        static Dictionary<int, Vector3d> RunStage2VertexMoves(
            DMesh3 work,
            RepairSnapshot snap,
            Dictionary<int, (Vector3d a0, Vector3d a1, Vector3d a2)> customAnchor,
            Dictionary<int, double> customCarry,
            HashSet<int> frozenExtraVerts,
            PrototypeLimits limits,
            PrototypeRunResult stats,
            int evalBudget,
            out bool allClustersClean)
        {
            allClustersClean = false;
            var allMoves = new Dictionary<int, Vector3d>();
            var lockedOpenBnd = new HashSet<int>(snap.InputBoundary.Keys);
            foreach (int eid in work.BoundaryEdgeIndices()) {
                Index2i ev = work.GetEdgeV(eid);
                lockedOpenBnd.Add(ev.a);
                lockedOpenBnd.Add(ev.b);
            }
            if (limits.LiftBoundaryLock) lockedOpenBnd.Clear();
            if (frozenExtraVerts != null)
                foreach (int v in frozenExtraVerts) lockedOpenBnd.Add(v);

            int[] compMap = BuildCompMap(work, snap, frozenExtraVerts);
            var scan = ScanDefects(work, snap, frozenExtraVerts);

            // Build position -> vertex list on work
            var posToVerts = new Dictionary<Vector3d, List<int>>();
            foreach (int v in work.VertexIndices()) {
                if (work.GetVtxEdgeCount(v) == 0) continue;
                var k = ExactVerifier.NormPos(work.GetVertex(v));
                if (!posToVerts.TryGetValue(k, out var lst)) posToVerts[k] = lst = new List<int>(1);
                lst.Add(v);
            }

            // Collect all defect triangles
            var allDefTris = new HashSet<int>(scan.Degenerates);
            foreach (var p in scan.Intersections) { allDefTris.Add(p.a); allDefTris.Add(p.b); }
            foreach (int t in scan.CrossedContactTris) allDefTris.Add(t);
            foreach (int v in scan.FalseContactVerts)
                if (work.IsVertex(v)) foreach (int t in work.VtxTrianglesItr(v)) allDefTris.Add(t);

            if (allDefTris.Count == 0) { allClustersClean = true; return allMoves; }

            // Cluster defect triangles cleanly
            var defList = allDefTris.OrderBy(t => t).ToList();
            var defIdx = new Dictionary<int, int>(defList.Count);
            for (int i = 0; i < defList.Count; ++i) defIdx[defList[i]] = i;
            var parent = Enumerable.Range(0, defList.Count).ToArray();
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[a] = b; }

            var posToDef = new Dictionary<Vector3d, int>();
            for (int i = 0; i < defList.Count; ++i) {
                Index3i tv = work.GetTriangle(defList[i]);
                for (int k = 0; k < 3; ++k) {
                    var pk = ExactVerifier.NormPos(work.GetVertex(tv[k]));
                    if (posToDef.TryGetValue(pk, out int prev)) Union(i, prev);
                    else posToDef[pk] = i;
                }
            }
            foreach (var p in scan.Intersections)
                if (defIdx.TryGetValue(p.a, out int ia) && defIdx.TryGetValue(p.b, out int ib)) Union(ia, ib);
            foreach (var el in scan.CrossedContactEdgeTriLists)
                for (int i = 1; i < el.Count; ++i)
                    if (defIdx.TryGetValue(el[0], out int ia) && defIdx.TryGetValue(el[i], out int ib)) Union(ia, ib);

            double maxMlGlobal = snap.MaxLengthC.Length > 0 ? snap.MaxLengthC.Max() : 1e-5;
            if (defList.Count <= 2000) {
                var boxes = defList.Select(t => { var b = work.GetTriBounds(t); b.Expand(2.0 * maxMlGlobal); return b; }).ToArray();
                for (int i = 0; i < defList.Count; ++i)
                    for (int j = i + 1; j < defList.Count; ++j)
                        if (ExactVerifier.BoxesTouch(boxes[i], boxes[j])) Union(i, j);
            }

            var clusterMap = new Dictionary<int, List<int>>();
            for (int i = 0; i < defList.Count; ++i) {
                int r = Find(i);
                if (!clusterMap.TryGetValue(r, out var lst)) clusterMap[r] = lst = new List<int>();
                lst.Add(defList[i]);
            }
            var clusters = clusterMap.Values.OrderByDescending(c => c.Count).ThenBy(c => c.Min()).ToList();
            if (clusters.Count > limits.Stage2MaxClusters) return allMoves;

            // Index ghosts per vertex once
            var ghostsByV = new Dictionary<int, List<RepairSnapshot.GhostRec>>();
            foreach (var g in snap.Ghosts) {
                int[] vs = { g.At.a, g.At.b, g.At.c };
                foreach (int v in vs.Distinct()) {
                    if (!ghostsByV.TryGetValue(v, out var lst)) ghostsByV[v] = lst = new List<RepairSnapshot.GhostRec>();
                    lst.Add(g);
                }
            }

            int usedEvals = 0;
            bool anyFailed = false;
            var openTris = limits.IgnoreContactOrderOfOpenSheets ? FindOpenComponentTris(work) : null;
            for (int ci = 0; ci < clusters.Count && usedEvals < evalBudget; ++ci) {
                if (ci < limits.FirstCluster || ci > limits.LastCluster) { anyFailed = true; continue; }
                var clTris = clusters[ci];
                var prob = BuildClusterProblem(work, snap, compMap, lockedOpenBnd, posToVerts, ghostsByV, customAnchor, customCarry, clTris, scan, limits, openTris);
                if (prob == null || prob.NT == 0) {
                    limits.OnCluster?.Invoke(new ClusterReport { Triangles = clTris.Count, Outcome = "too large" });
                    if (limits.KeepGoing) { anyFailed = true; continue; }
                    return allMoves;
                }
                stats.Stage2ClustersAttempted++;

                int rem = evalBudget - usedEvals;
                var solvedPos = SolveCluster(prob, limits, ci, rem, out bool clusterClean, out int clEvals, out bool usedHomotopy);
                usedEvals += clEvals;
                stats.Stage2TotalEvals += clEvals;
                if (usedHomotopy) stats.Stage2UsedHomotopy = true;

                if (limits.OnCluster != null) {
                    // the search does not count a defect whose corners are all kept; the report does
                    bool stillThere = false;
                    if (clusterClean) {
                        var at = new Dictionary<Vector3d, int>();
                        for (int t = 0; t < prob.NT; ++t) {
                            Vector3d a = solvedPos[prob.TriV[t].a], b = solvedPos[prob.TriV[t].b], c = solvedPos[prob.TriV[t].c]; var T3 = new Triangle3d(a, b, c);
                            if (prob.TriDefect[t] && (!(0.5 * (b - a).Cross(c - a).Length >= prob.TriAreaEps[t]) || ExactTriangleIntersection.IsDegenerate(ref T3))) stillThere = true;
                        }
                        for (int v = 0; v < prob.NV; ++v)
                            if (prob.IsCore[v]) { if (!at.TryAdd(ExactVerifier.NormPos(solvedPos[v]), prob.PointId[v]) && at[ExactVerifier.NormPos(solvedPos[v])] != prob.PointId[v]) stillThere = true; }
                    }
                    int lockedCorners = 0;
                    for (int v = 0; v < prob.NV; ++v) if (prob.IsCore[v] && prob.IsLockedOpenBnd[v]) lockedCorners++;
                    limits.OnCluster(new ClusterReport {
                        Triangles = clTris.Count, ActiveTriangles = prob.NT, Locked = lockedCorners, Evals = clEvals, Homotopy = usedHomotopy,
                        Outcome = clusterClean ? (stillThere ? "defect at kept corners" : "cured") : clEvals == 0 && HasAreaImpossibleTri(prob) ? "area bound" : clEvals <= 1 ? "nothing may move" : "search ended"
                    });
                }
                if (!clusterClean && limits.KeepGoing) { anyFailed = true; continue; }
                if (!clusterClean) {
                    // Disjoint clusters are separated by > 4*ml: if one fails, full mesh cannot be clean -> fail fast!
                    return allMoves;
                }

                stats.Stage2ClustersCured++;
                for (int v = 0; v < prob.NV; ++v) {
                    if (solvedPos[v] != prob.OrigPos[v]) {
                        int oid = prob.Oid[v];
                        work.SetVertex(oid, solvedPos[v]);
                        allMoves[oid] = solvedPos[v];
                    }
                }
                // Refresh posToVerts for subsequent clusters
                posToVerts.Clear();
                foreach (int v in work.VertexIndices()) {
                    if (work.GetVtxEdgeCount(v) == 0) continue;
                    var k = ExactVerifier.NormPos(work.GetVertex(v));
                    if (!posToVerts.TryGetValue(k, out var lst)) posToVerts[k] = lst = new List<int>(1);
                    lst.Add(v);
                }
            }
            allClustersClean = !anyFailed;
            return allMoves;
        }

        static ClusterProblem BuildClusterProblem(
            DMesh3 work, RepairSnapshot snap, int[] compMap, HashSet<int> lockedOpenBnd,
            Dictionary<Vector3d, List<int>> posToVerts, Dictionary<int, List<RepairSnapshot.GhostRec>> ghostsByV,
            Dictionary<int, (Vector3d a0, Vector3d a1, Vector3d a2)> customAnchor, Dictionary<int, double> customCarry,
            List<int> clTris, DefectScan scan, PrototypeLimits limits, HashSet<int> openTris = null)
        {
            var coreVerts = new HashSet<int>();
            bool hasCC = false;
            foreach (int t in clTris) {
                if (scan.CrossedContactTris.Contains(t)) hasCC = true;
                Index3i tv = work.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    var pk = ExactVerifier.NormPos(work.GetVertex(tv[k]));
                    if (posToVerts.TryGetValue(pk, out var co))
                        foreach (int u in co) coreVerts.Add(u);
                    else coreVerts.Add(tv[k]);
                }
            }

            double maxL = coreVerts.Max(v => snap.MaxLengthC[compMap[v]]);
            double closeRad = 4.0 * maxL;

            // Close vertices within 4*ml (up to 2 hops from coreVerts)
            var closeVerts = new HashSet<int>(coreVerts);
            var corePos = coreVerts.Select(v => work.GetVertex(v)).ToArray();
            var frontier = new HashSet<int>(coreVerts);
            for (int hop = 0; hop < 2; ++hop) {
                var next = new HashSet<int>();
                foreach (int v in frontier) {
                    foreach (int nb in work.VtxVerticesItr(v)) {
                        if (closeVerts.Contains(nb)) continue;
                        Vector3d p = work.GetVertex(nb);
                        if (corePos.Any(cp => cp.Distance(p) <= closeRad)) {
                            closeVerts.Add(nb);
                            next.Add(nb);
                            var pk = ExactVerifier.NormPos(p);
                            if (posToVerts.TryGetValue(pk, out var co))
                                foreach (int u in co) { if (closeVerts.Add(u)) next.Add(u); }
                        }
                    }
                }
                frontier = next;
                if (frontier.Count == 0) break;
            }

            // Check core+close star size against Stage2MaxClusterActiveTris first!
            var baseStar = new HashSet<int>();
            foreach (int v in closeVerts)
                foreach (int t in work.VtxTrianglesItr(v)) baseStar.Add(t);
            if (baseStar.Count > limits.Stage2MaxClusterActiveTris)
                return null;

            // 1-ring topological neighbors of closeVerts (for Tier 2 escalation)
            var ring1Verts = new HashSet<int>();
            foreach (int v in closeVerts) {
                foreach (int nb in work.VtxVerticesItr(v)) {
                    if (!closeVerts.Contains(nb)) ring1Verts.Add(nb);
                }
            }

            var allMovableCand = new HashSet<int>(closeVerts);
            allMovableCand.UnionWith(ring1Verts);
            var starTris = new HashSet<int>(baseStar);
            foreach (int v in ring1Verts)
                foreach (int t in work.VtxTrianglesItr(v)) starTris.Add(t);

            // If adding full 1-ring exceeds Stage2MaxClusterActiveTris, restrict ring1 to neighbors of coreVerts (or omit ring1)
            if (starTris.Count > limits.Stage2MaxClusterActiveTris) {
                ring1Verts.Clear();
                foreach (int v in coreVerts)
                    foreach (int nb in work.VtxVerticesItr(v))
                        if (!closeVerts.Contains(nb)) ring1Verts.Add(nb);
                starTris = new HashSet<int>(baseStar);
                foreach (int v in ring1Verts) foreach (int t in work.VtxTrianglesItr(v)) starTris.Add(t);
                if (starTris.Count > limits.Stage2MaxClusterActiveTris) {
                    ring1Verts.Clear();
                    starTris = baseStar;
                }
                allMovableCand = new HashSet<int>(closeVerts);
                allMovableCand.UnionWith(ring1Verts);
            }

            // Spatial context triangles overlapping 2.2 * maxL expanded box of starTris (inclusive closed-box!)
            var ubox = AxisAlignedBox3d.Empty;
            foreach (int t in starTris) { var b = work.GetTriBounds(t); b.Expand(2.2 * maxL); ubox.Contain(b); }
            var patchTris = new HashSet<int>(starTris);
            foreach (int tid in work.TriangleIndices()) {
                if (starTris.Contains(tid)) continue;
                if (ExactVerifier.BoxesTouch(ubox, work.GetTriBounds(tid))) patchTris.Add(tid);
            }

            var pvSet = new HashSet<int>();
            foreach (int tid in patchTris) { Index3i tv = work.GetTriangle(tid); pvSet.Add(tv.a); pvSet.Add(tv.b); pvSet.Add(tv.c); }
            var pvList = pvSet.OrderBy(x => x).ToList();
            var o2p = new Dictionary<int, int>(pvList.Count);
            for (int i = 0; i < pvList.Count; ++i) o2p[pvList[i]] = i;

            var ptList = patchTris.OrderBy(x => x).ToList();
            var clSet = new HashSet<int>(clTris);

            var prob = new ClusterProblem {
                NV = pvList.Count,
                NT = ptList.Count,
                PatchMaxLength = maxL,
                HasCrossedContacts = hasCC,
                Oid = new int[pvList.Count],
                PointId = new int[pvList.Count],
                Comp = new int[pvList.Count],
                OrigPos = new Vector3d[pvList.Count],
                IsCore = new bool[pvList.Count],
                IsClose = new bool[pvList.Count],
                IsRing1 = new bool[pvList.Count],
                IsOrigFixed = new bool[pvList.Count],
                IsLockedOpenBnd = new bool[pvList.Count],
                VertMl = new double[pvList.Count],
                VertBalls = new List<BallConstraint>[pvList.Count],
                TriV = new Index3i[ptList.Count],
                TriAnchor = new Vector3d[ptList.Count, 3],
                TriCarry = new double[ptList.Count],
                TriAreaEps = new double[ptList.Count],
                TriMl = new double[ptList.Count],
                TriDefect = new bool[ptList.Count]
            };

            for (int i = 0; i < pvList.Count; ++i) {
                int ov = pvList[i];
                prob.Oid[i] = ov;
                prob.OrigPos[i] = work.GetVertex(ov);
                prob.PointId[i] = (snap.PointIdF != null && ov < snap.ComponentOf.Length) ? snap.PointIdF(ov) : -1;
                prob.Comp[i] = compMap[ov];
                prob.VertMl[i] = snap.MaxLengthC[prob.Comp[i]];
                prob.IsCore[i] = coreVerts.Contains(ov);
                prob.IsClose[i] = closeVerts.Contains(ov);
                prob.IsRing1[i] = ring1Verts.Contains(ov);
                prob.IsOrigFixed[i] = snap.FixedVertexF != null && ov < snap.ComponentOf.Length && snap.FixedVertexF(ov);
                prob.IsLockedOpenBnd[i] = lockedOpenBnd.Contains(ov) || (!limits.LiftBoundaryLock && work.IsBoundaryVertex(ov));
                prob.VertBalls[i] = new List<BallConstraint>();
            }

            for (int i = 0; i < ptList.Count; ++i) {
                int tid = ptList[i];
                Index3i tv = work.GetTriangle(tid);
                prob.TriV[i] = new Index3i(o2p[tv.a], o2p[tv.b], o2p[tv.c]);
                if (customAnchor != null && customAnchor.TryGetValue(tid, out var ca)) {
                    prob.TriAnchor[i, 0] = ca.a0; prob.TriAnchor[i, 1] = ca.a1; prob.TriAnchor[i, 2] = ca.a2;
                    prob.TriCarry[i] = customCarry[tid];
                } else {
                    prob.TriAnchor[i, 0] = snap.RefAnchor[3 * tid];
                    prob.TriAnchor[i, 1] = snap.RefAnchor[3 * tid + 1];
                    prob.TriAnchor[i, 2] = snap.RefAnchor[3 * tid + 2];
                    prob.TriCarry[i] = snap.RefCarry[tid];
                }
                int ci = compMap[tv.a];
                prob.TriAreaEps[i] = snap.AreaEpsC[ci];
                prob.TriMl[i] = snap.MaxLengthC[ci];
                prob.TriDefect[i] = clSet.Contains(tid);
                if (openTris != null) (prob.TriOpen ??= new bool[ptList.Count])[i] = openTris.Contains(tid);
                for (int k = 0; k < 3; ++k)
                    prob.VertBalls[prob.TriV[i][k]].Add(new BallConstraint {
                        Center = prob.TriAnchor[i, k], Carry = prob.TriCarry[i], BaseMl = prob.TriMl[i]
                    });
            }

            // Collect ghosts touching any vertex in allMovableCand
            var gList = new List<RepairSnapshot.GhostRec>();
            var seenG = new HashSet<object>(ReferenceEqualityComparer.Instance);
            foreach (int ov in allMovableCand) {
                if (!ghostsByV.TryGetValue(ov, out var gl)) continue;
                foreach (var g in gl) if (seenG.Add(g)) gList.Add(g);
            }
            prob.NG = gList.Count;
            prob.GhostPatchV = new int[prob.NG, 3];
            prob.GhostAnchor = new Vector3d[prob.NG, 3];
            prob.GhostCarry = new double[prob.NG];
            prob.GhostMl = new double[prob.NG];
            for (int gi = 0; gi < prob.NG; ++gi) {
                var g = gList[gi];
                prob.GhostAnchor[gi, 0] = g.A0; prob.GhostAnchor[gi, 1] = g.A1; prob.GhostAnchor[gi, 2] = g.A2;
                prob.GhostCarry[gi] = g.Carry;
                prob.GhostMl[gi] = snap.MaxLengthC[snap.ComponentOf[g.At.a]];
                for (int k = 0; k < 3; ++k) {
                    if (o2p.TryGetValue(g.At[k], out int pid)) {
                        prob.GhostPatchV[gi, k] = pid;
                        prob.VertBalls[pid].Add(new BallConstraint { Center = prob.GhostAnchor[gi, k], Carry = g.Carry, BaseMl = prob.GhostMl[gi] });
                    } else prob.GhostPatchV[gi, k] = -1;
                }
            }
            return prob;
        }

        // Fast check whether any active degenerate triangle is globally impossible even at 1.0x (to avoid wasting homotopy evals on proved-impossible cases)
        static bool HasAreaImpossibleTri(ClusterProblem p)
        {
            for (int t = 0; t < p.NT; ++t) {
                if (!p.TriDefect[t]) continue;
                Index3i tv = p.TriV[t];
                int[] vs = { tv.a, tv.b, tv.c };
                var cs = new Vector3d[3];
                var rs = new double[3];
                for (int k = 0; k < 3; ++k) {
                    int v = vs[k];
                    if (p.IsLockedOpenBnd[v]) { cs[k] = p.OrigPos[v]; rs[k] = 0; continue; }
                    double minR = double.PositiveInfinity; Vector3d minC = p.OrigPos[v];
                    foreach (var b in p.VertBalls[v]) {
                        double rd = Math.Max(0.0, b.BaseMl - b.Carry);
                        if (rd < minR) { minR = rd; minC = b.Center; }
                    }
                    cs[k] = minC; rs[k] = minR;
                }
                double d01 = cs[0].Distance(cs[1]) + rs[0] + rs[1];
                double d12 = cs[1].Distance(cs[2]) + rs[1] + rs[2];
                double d20 = cs[2].Distance(cs[0]) + rs[2] + rs[0];
                double ub = 0.5 * Math.Min(d01 * d12, Math.Min(d12 * d20, d20 * d01));
                if (ub < p.TriAreaEps[t] * 0.99) return true;
            }
            return false;
        }

        static Vector3d[] SolveCluster(
            ClusterProblem p, PrototypeLimits limits, int clusterIdx, int maxEvals,
            out bool clean, out int evalsUsed, out bool usedHomotopy)
        {
            clean = false;
            evalsUsed = 0;
            usedHomotopy = false;
            var bestOverall = (Vector3d[])p.OrigPos.Clone();

            // Fail-fast exact mathematical guard: if a defect triangle has global max-area UB < 0.98 * areaEps, no vertex placement inside 1.0x K_v can exist!
            if (HasAreaImpossibleTri(p)) return bestOverall;

            // Build vertex adjacency once
            var adj = new List<int>[p.NV];
            for (int v = 0; v < p.NV; ++v) adj[v] = new List<int>();
            for (int t = 0; t < p.NT; ++t) {
                Index3i tv = p.TriV[t];
                void AddA(int a, int b) { if (!adj[a].Contains(b)) adj[a].Add(b); }
                AddA(tv.a, tv.b); AddA(tv.a, tv.c);
                AddA(tv.b, tv.a); AddA(tv.b, tv.c);
                AddA(tv.c, tv.a); AddA(tv.c, tv.b);
            }

            // Tier schedule:
            //   Tier 1a: core+close, OrigFixed frozen, coupled same-PointId (unless clusterCC > 0 && AllowContactSeparation)
            //   Tier 1b: core+close, interior OrigFixed unlocked, allow contact separation if enabled
            //   Tier 2 : core+close+ring1, interior OrigFixed unlocked, allow contact separation if enabled
            bool sepInT1a = p.HasCrossedContacts && limits.AllowContactSeparation;
            var tiers = new (bool unlockFixed, bool ring1, bool coupleSamePid, int budget)[] {
                (false, false, !sepInT1a, limits.Stage2MaxTier1aEvals),
                (true,  false, !limits.AllowContactSeparation, limits.Stage2MaxTier1bEvals),
                (true,  true,  !limits.AllowContactSeparation, limits.Stage2MaxTier2Evals),
            };

            for (int ti = 0; ti < tiers.Length && evalsUsed < maxEvals; ++ti) {
                var tier = tiers[ti];
                var eval = new ClusterEvaluator(p, tier.unlockFixed, tier.ring1, scale: 1.0, coupleSamePointId: tier.coupleSamePid);
                if (eval.Groups.Length == 0) continue;
                int bgt = Math.Min(tier.budget, maxEvals - evalsUsed);
                var rng = new Random(limits.RngSeed + clusterIdx * 997 + ti * 31);
                bool ok = RunCountLimitedSearch(eval, adj, rng, bgt, limits, out var sol, out _, out int used);
                evalsUsed += used;
                if (ok) {
                    clean = true;
                    return sol;
                }
            }

            // Phase E: Expanded-ball homotopy shrink — try compact core+close (ring1=false) FIRST, then ring1=true!
            bool[] ringModes = { false, true };
            foreach (bool ring1 in ringModes) {
                foreach (double hScale in limits.Stage2HomotopyScales) {
                    if (evalsUsed >= maxEvals) break;
                    var evalExp = new ClusterEvaluator(p, unlockOrigFixed: true, includeRing1: ring1, scale: hScale, coupleSamePointId: !limits.AllowContactSeparation);
                    if (evalExp.Groups.Length == 0) break;
                    int sBgt = Math.Min(limits.Stage2MaxHomotopySolveEvals, maxEvals - evalsUsed);
                    var rngExp = new Random(limits.RngSeed + clusterIdx * 997 + (ring1 ? 5000 : 0) + (int)(hScale * 100));
                    bool okExp = RunCountLimitedSearch(evalExp, adj, rngExp, sBgt, limits, out var expSol, out _, out int usedExp);
                    evalsUsed += usedExp;
                    if (!okExp) continue;

                    usedHomotopy = true;
                    int shBgt = Math.Min(limits.Stage2MaxHomotopyShrinkEvals, maxEvals - evalsUsed);
                    var evalInf = new ClusterEvaluator(p, unlockOrigFixed: true, includeRing1: ring1, scale: 1e6, coupleSamePointId: !limits.AllowContactSeparation);
                    bool okShrink = RunCountLimitedShrink(evalInf, expSol, rngExp, shBgt, out var shrunkSol, out int usedSh);
                    evalsUsed += usedSh;
                    if (okShrink) {
                        var eval1 = new ClusterEvaluator(p, unlockOrigFixed: true, includeRing1: ring1, scale: 1.0, coupleSamePointId: !limits.AllowContactSeparation);
                        var ev1 = eval1.Evaluate(shrunkSol, computeSmooth: false);
                        evalsUsed++;
                        if (ev1.IsClean) {
                            clean = true;
                            return shrunkSol;
                        }
                    }
                }
            }

            return bestOverall;
        }

        static List<Vector3d>[] BuildIntrinsicGroupDirs(ClusterEvaluator eval, out Vector3d frameE1, out Vector3d frameE2, out Vector3d frameE3)
        {
            var P = eval.P;
            int ng = eval.Groups.Length;
            var res = new List<Vector3d>[ng];

            static void AddUnique(List<Vector3d> list, Vector3d u)
            {
                double len = u.Length;
                if (!u.IsFinite || len <= 0) return;
                u /= len;
                for (int i = 0; i < list.Count; ++i)
                    if (Math.Abs(list[i].Dot(u)) > 0.995) return;
                if (list.Count < 44) list.Add(u);
            }

            // Collect all defect triangle normals & compute intrinsic cluster frame (e1, e2, e3)
            var defectNormals = new List<Vector3d>();
            Vector3d domNormal = Vector3d.Zero;
            for (int t = 0; t < P.NT; ++t) {
                if (!P.TriDefect[t]) continue;
                Index3i tv = P.TriV[t];
                Vector3d n = (P.OrigPos[tv.b] - P.OrigPos[tv.a]).Cross(P.OrigPos[tv.c] - P.OrigPos[tv.a]);
                if (n.Length > 0) {
                    Vector3d un = Unit(n);
                    AddUnique(defectNormals, un);
                    domNormal += un;
                }
            }

            Vector3d spanL = Vector3d.Zero;
            double maxSpan = 0;
            for (int i = 0; i < eval.MovableVerts.Length; ++i) {
                int u = eval.MovableVerts[i];
                for (int j = i + 1; j < eval.MovableVerts.Length; ++j) {
                    int v = eval.MovableVerts[j];
                    Vector3d d = P.OrigPos[v] - P.OrigPos[u];
                    double len = d.Length;
                    if (len > maxSpan) { maxSpan = len; spanL = d; }
                }
            }
            if (domNormal.Length == 0) {
                for (int t = 0; t < P.NT; ++t) {
                    if (!eval.IsActiveTri[t]) continue;
                    Index3i tv = P.TriV[t];
                    Vector3d n = (P.OrigPos[tv.b] - P.OrigPos[tv.a]).Cross(P.OrigPos[tv.c] - P.OrigPos[tv.a]);
                    if (n.Length > 0) domNormal += Unit(n);
                }
            }
            BuildLocalFrame(spanL.Length > 0 ? spanL : domNormal, domNormal.Length > 0 ? domNormal : spanL, out frameE1, out frameE2, out frameE3);

            for (int gid = 0; gid < ng; ++gid) {
                var dirs = new List<Vector3d> { frameE1, frameE2, frameE3 };
                foreach (var dn in defectNormals) AddUnique(dirs, dn);
                var normals = new List<Vector3d>();
                var vSet = new HashSet<int>(eval.Groups[gid]);
                for (int t = 0; t < P.NT; ++t) {
                    Index3i tv = P.TriV[t];
                    if (!vSet.Contains(tv.a) && !vSet.Contains(tv.b) && !vSet.Contains(tv.c)) continue;
                    Vector3d a = P.OrigPos[tv.a], b = P.OrigPos[tv.b], c = P.OrigPos[tv.c];
                    Vector3d n = (b - a).Cross(c - a);
                    double nl = n.Length;
                    Vector3d un = nl > 0 ? n / nl : Vector3d.Zero;
                    if (nl > 0) { normals.Add(un); AddUnique(dirs, un); }
                    Vector3d[] es = { b - a, c - b, a - c };
                    foreach (var e in es) {
                        double el = e.Length;
                        if (el > 0) {
                            Vector3d ue = e / el;
                            AddUnique(dirs, ue);
                            if (nl > 0) AddUnique(dirs, un.Cross(ue));
                        }
                    }
                }
                if (normals.Count > 0) {
                    Vector3d avg = Vector3d.Zero;
                    foreach (var n in normals) avg += n;
                    if (avg.Length > 1e-9) AddUnique(dirs, avg);
                    int cap = Math.Min(normals.Count, 6);
                    for (int i = 0; i < cap; ++i)
                        for (int j = i + 1; j < cap; ++j) {
                            AddUnique(dirs, normals[i] + normals[j]);
                            AddUnique(dirs, normals[i] - normals[j]);
                            AddUnique(dirs, normals[i].Cross(normals[j]));
                        }
                }
                res[gid] = dirs;
            }
            return res;
        }

        static bool RunCountLimitedSearch(
            ClusterEvaluator eval, List<int>[] adj, Random rng, int maxEvals, PrototypeLimits limits,
            out Vector3d[] bestPos, out ClusterEval bestEv, out int evals)
        {
            var P = eval.P;
            evals = 0;
            bestPos = (Vector3d[])P.OrigPos.Clone();
            bestEv = eval.Evaluate(bestPos);
            evals++;
            if (bestEv.IsClean) return true;

            int ng = eval.Groups.Length;
            if (ng == 0 || evals >= maxEvals) return false;
            double ml = P.PatchMaxLength * eval.Scale;

            var gDirs = BuildIntrinsicGroupDirs(eval, out var e1, out var e2, out var e3);

            // Phase B: Coincident vertex separation kicks (ONLY when independent groups share a position & CC or FC > 0)
            if (!eval.CoupleSamePointId && (bestEv.CrossedContacts > 0 || bestEv.FalseContacts > 0)) {
                var posGroups = new Dictionary<Vector3d, List<int>>();
                for (int gid = 0; gid < ng; ++gid) {
                    var k = ExactVerifier.NormPos(P.OrigPos[eval.Groups[gid][0]]);
                    if (!posGroups.TryGetValue(k, out var lst)) posGroups[k] = lst = new List<int>();
                    lst.Add(gid);
                }
                var coinGroups = posGroups.Values.Where(g => g.Count >= 2).ToList();
                if (coinGroups.Count > 0) {
                    var trial = (Vector3d[])P.OrigPos.Clone();
                    int sepBudget = Math.Min(maxEvals / 4, limits.Stage2MaxContactSepAttemptsPerScale * RelativeSepScales.Length);
                    int sepUsed = 0;
                    foreach (double sc in RelativeSepScales) {
                        double step = sc * ml;
                        for (int att = 0; att < limits.Stage2MaxContactSepAttemptsPerScale && sepUsed < sepBudget && evals < maxEvals; ++att) {
                            Array.Copy(P.OrigPos, trial, P.NV);
                            foreach (var grp in coinGroups) {
                                foreach (int gid in grp) {
                                    var dl = gDirs[gid];
                                    Vector3d dir = att < dl.Count ? dl[att] : RandomUnitInFrame(rng, e1, e2, e3);
                                    if (att >= 10) dir = RandomUnitInFrame(rng, e1, e2, e3);
                                    double sgn = (att % 2 == 0) ? 1.0 : -1.0;
                                    Vector3d p0 = P.OrigPos[eval.Groups[gid][0]];
                                    eval.SetGroupPos(trial, gid, eval.ProjectGroupIntoKv(gid, p0 + (sgn * step) * dir));
                                }
                            }
                            var ev = eval.Evaluate(trial);
                            evals++; sepUsed++;
                            if (IsBetterEval(ev, bestEv)) {
                                bestEv = ev; bestPos = (Vector3d[])trial.Clone();
                                if (bestEv.IsClean) return true;
                            }
                        }
                    }
                }
            }

            // Phase A: Fine-scale geometry-aligned single-group sweep (down to 1e-10 * ml!)
            {
                int sweepLimit = Math.Min(limits.Stage2MaxSweepEvalsPerTier, maxEvals / 4);
                int sweepUsed = 0;
                var defGroups = eval.GetDefectGroups(bestPos, adj, includeNeighbors: false);
                var trial = (Vector3d[])bestPos.Clone();
                foreach (int gid in defGroups) {
                    if (sweepUsed >= sweepLimit || evals >= maxEvals) break;
                    Vector3d baseP = bestPos[eval.Groups[gid][0]];
                    foreach (var dir in gDirs[gid]) {
                        if (sweepUsed >= sweepLimit || evals >= maxEvals) break;
                        foreach (double sc in RelativeSweepScales) {
                            foreach (double sgn in new[] { 1.0, -1.0 }) {
                                if (sweepUsed >= sweepLimit || evals >= maxEvals) break;
                                Vector3d candP = eval.ProjectGroupIntoKv(gid, baseP + (sgn * sc * ml) * dir);
                                eval.SetGroupPos(trial, gid, candP);
                                var ev = eval.Evaluate(trial);
                                evals++; sweepUsed++;
                                if (IsBetterEval(ev, bestEv)) {
                                    bestEv = ev; bestPos = (Vector3d[])trial.Clone();
                                    baseP = bestPos[eval.Groups[gid][0]];
                                    if (bestEv.IsClean) return true;
                                }
                            }
                        }
                        eval.SetGroupPos(trial, gid, bestPos[eval.Groups[gid][0]]);
                    }
                }
            }

            // Phase C: Damped Tutte / Laplacian smoothing seeds + spine-fan angular unfold seeds projected into K_v
            var seeds = new List<Vector3d[]> { (Vector3d[])bestPos.Clone() };
            foreach (double alpha in new[] { 1e-6, 1e-4, 1e-2, 0.05 }) {
                foreach (double radPush in new[] { 0.0, 1e-3 * ml, -1e-3 * ml }) {
                    if (evals >= maxEvals) break;
                    var sPos = (Vector3d[])P.OrigPos.Clone();
                    for (int iter = 0; iter < 10; ++iter) {
                        var nxt = (Vector3d[])sPos.Clone();
                        for (int gid = 0; gid < ng; ++gid) {
                            int v0 = eval.Groups[gid][0];
                            if (adj[v0].Count == 0) continue;
                            Vector3d avg = Vector3d.Zero;
                            foreach (int nb in adj[v0]) avg += sPos[nb];
                            avg /= adj[v0].Count;
                            Vector3d target = sPos[v0] + alpha * (avg - sPos[v0]) + (iter == 0 ? radPush * e3 : Vector3d.Zero);
                            eval.SetGroupPos(nxt, gid, eval.ProjectGroupIntoKv(gid, target));
                        }
                        sPos = nxt;
                    }
                    var ev = eval.Evaluate(sPos); evals++;
                    if (IsBetterEval(ev, bestEv)) {
                        bestEv = ev; bestPos = (Vector3d[])sPos.Clone();
                        if (bestEv.IsClean) return true;
                    }
                    if (ev.TotalDefects <= bestEv.TotalDefects + 4) seeds.Add(sPos);
                }
            }

            // Phase C2: Spine-fan angular unfold seeds (for scrambled cyclic fans around a shared edge in intersecting clusters!)
            if (bestEv.Intersections > 0 && evals < maxEvals) {
                var defGroupsNow = eval.GetDefectGroups(bestPos, adj, includeNeighbors: true);
                if (defGroupsNow.Count >= 3 && defGroupsNow.Count <= 24) {
                    // Build local edge -> opposite-vertex fan around defect vertices
                    var edgeFans = new Dictionary<(int, int), List<int>>();
                    for (int ai = 0; ai < eval.ActiveTris.Length; ++ai) {
                        int t = eval.ActiveTris[ai];
                        Index3i tv = P.TriV[t];
                        int[] vs = { tv.a, tv.b, tv.c };
                        for (int k = 0; k < 3; ++k) {
                            int a = vs[k], b = vs[(k + 1) % 3], opp = vs[(k + 2) % 3];
                            var key = a < b ? (a, b) : (b, a);
                            if (!edgeFans.TryGetValue(key, out var fl)) edgeFans[key] = fl = new List<int>();
                            if (!fl.Contains(opp)) fl.Add(opp);
                        }
                    }
                    // Also check shared collinear spine segments among defect vertices: walk 1-ring of each high-valence defect vertex
                    var fanCenters = defGroupsNow.Select(g => eval.Groups[g][0])
                        .Where(v => adj[v].Count >= 4)
                        .OrderByDescending(v => adj[v].Count).Take(4).ToList();
                    foreach (int vc in fanCenters) {
                        if (evals >= maxEvals) break;
                        // Try spreading 1-ring movable neighbors of vc around a regular angular ring in (e2, e3) perpendicular to e1
                        var ringG = adj[vc].Where(u => eval.GroupOf[u] >= 0).Select(u => eval.GroupOf[u]).Distinct().ToList();
                        if (ringG.Count < 3) continue;
                        // Sort ringG by topological adjacency chain around vc (greedy cyclic walk!)
                        var ordered = new List<int> { ringG[0] };
                        var remG = new HashSet<int>(ringG.Skip(1));
                        while (remG.Count > 0) {
                            int lastV = eval.Groups[ordered[ordered.Count - 1]][0];
                            int nxtG = -1;
                            foreach (int g in remG)
                                if (adj[lastV].Contains(eval.Groups[g][0])) { nxtG = g; break; }
                            if (nxtG < 0) nxtG = remG.First();
                            ordered.Add(nxtG); remG.Remove(nxtG);
                        }
                        Vector3d pc = bestPos[vc];
                        foreach (double radSc in new[] { 1e-3, 1e-2, 0.08, 0.25 }) {
                            foreach (double sign in new[] { 1.0, -1.0 }) {
                                if (evals >= maxEvals) break;
                                var trial = (Vector3d[])bestPos.Clone();
                                double rad = radSc * ml;
                                for (int idx = 0; idx < ordered.Count; ++idx) {
                                    int gid = ordered[idx];
                                    double ang = sign * 2.0 * Math.PI * idx / ordered.Count;
                                    Vector3d p0 = trial[eval.Groups[gid][0]];
                                    double along = (p0 - pc).Dot(e1);
                                    Vector3d target = pc + along * e1 + rad * (Math.Cos(ang) * e2 + Math.Sin(ang) * e3);
                                    eval.SetGroupPos(trial, gid, eval.ProjectGroupIntoKv(gid, target));
                                }
                                var ev = eval.Evaluate(trial); evals++;
                                if (IsBetterEval(ev, bestEv)) {
                                    bestEv = ev; bestPos = (Vector3d[])trial.Clone();
                                    if (bestEv.IsClean) return true;
                                }
                                if (ev.TotalDefects <= bestEv.TotalDefects + 2) seeds.Add(trial);
                            }
                        }
                    }
                }
            }

            // Phase D: Defect-focused multi-start adaptive local-frame search + tunneling SA (strictly count-limited!)
            Vector3d PickMove(int gid, double step)
            {
                var dl = gDirs[gid];
                int k = rng.Next(4);
                if (k == 0) return step * (2.0 * rng.NextDouble() - 1.0) * dl[rng.Next(dl.Count)];
                if (k == 1) return (2.0 * rng.NextDouble() - 1.0) * step * e2 + (2.0 * rng.NextDouble() - 1.0) * step * e3;
                if (k == 2) return step * RandomUnitInFrame(rng, e1, e2, e3);
                return step * (rng.Next(2) == 0 ? 1.0 : -1.0) * dl[rng.Next(dl.Count)];
            }

            int restart = 0;
            while (evals < maxEvals && !bestEv.IsClean) {
                restart++;
                Vector3d[] cur = (restart <= seeds.Count) ? (Vector3d[])seeds[restart - 1].Clone()
                               : (restart % 4 == 0 ? (Vector3d[])P.OrigPos.Clone() : (Vector3d[])bestPos.Clone());

                double step = (restart % 4) switch {
                    0 => ml * 0.45,
                    1 => ml * 2e-2,
                    2 => ml * 2e-4,
                    _ => ml * 1e-7
                };
                if (restart > 1) {
                    int mode = restart % 5;
                    var dGroups = eval.GetDefectGroups(cur, adj, includeNeighbors: restart % 2 == 0);
                    double amp = (eval.Scale > 1.5 && restart % 2 == 0)
                        ? ml * (0.15 + 0.75 * rng.NextDouble())
                        : Math.Pow(10.0, -8.5 + 8.3 * rng.NextDouble()) * ml;
                    if (mode == 0 || mode == 2) {
                        foreach (int gid in dGroups)
                            if (mode == 0 || rng.Next(dGroups.Count) < 3)
                                eval.SetGroupPos(cur, gid, eval.ProjectGroupIntoKv(gid, cur[eval.Groups[gid][0]] + PickMove(gid, amp)));
                    } else if (mode == 1) {
                        for (int gid = 0; gid < ng; ++gid) {
                            double r = Math.Pow(rng.NextDouble(), 1.0 / 3.0) * ml;
                            eval.SetGroupPos(cur, gid, eval.ProjectGroupIntoKv(gid, P.OrigPos[eval.Groups[gid][0]] + r * RandomUnitInFrame(rng, e1, e2, e3)));
                        }
                    } else if (mode == 3) {
                        var d0 = gDirs[rng.Next(ng)];
                        Vector3d mainDir = d0[rng.Next(d0.Count)];
                        foreach (int gid in dGroups) {
                            double c1 = (2.0 * rng.NextDouble() - 1.0) * amp;
                            eval.SetGroupPos(cur, gid, eval.ProjectGroupIntoKv(gid, cur[eval.Groups[gid][0]] + c1 * mainDir + 0.01 * amp * RandomUnitInFrame(rng, e1, e2, e3)));
                        }
                    } else {
                        double ampXY = Math.Pow(10.0, -6.0 + 6.0 * rng.NextDouble()) * ml;
                        double ampZ = Math.Pow(10.0, -9.0 + 6.0 * rng.NextDouble()) * ml;
                        foreach (int gid in dGroups) {
                            Vector3d dv = (2.0 * rng.NextDouble() - 1.0) * ampXY * e1 + (2.0 * rng.NextDouble() - 1.0) * ampXY * e2 + (2.0 * rng.NextDouble() - 1.0) * ampZ * e3;
                            eval.SetGroupPos(cur, gid, eval.ProjectGroupIntoKv(gid, cur[eval.Groups[gid][0]] + dv));
                        }
                    }
                }

                var curEv = eval.Evaluate(cur); evals++;
                if (IsBetterEval(curEv, bestEv)) { bestEv = curEv; bestPos = (Vector3d[])cur.Clone(); if (bestEv.IsClean) return true; }

                bool pureSmooth = (restart % 4 == 0);
                var focus = eval.GetDefectGroups(cur, adj, includeNeighbors: false);
                var focusNbr = eval.GetDefectGroups(cur, adj, includeNeighbors: true);
                var cand = (Vector3d[])cur.Clone();
                int innerSteps = ng <= 10 ? 500 : 350;
                int noImp = 0;
                bool allowTunnel = (restart % 3 == 0);

                for (int it = 0; it < innerSteps && evals < maxEvals; ++it) {
                    if (it > 0 && it % 60 == 0) {
                        focus = eval.GetDefectGroups(cur, adj, includeNeighbors: false);
                        focusNbr = eval.GetDefectGroups(cur, adj, includeNeighbors: true);
                    }
                    var pool = (rng.Next(4) < 3) ? focus : focusNbr;
                    int mt = rng.Next(10);
                    int singleG = -1; Vector3d saved = Vector3d.Zero;
                    if (mt < 6) {
                        singleG = pool[rng.Next(pool.Count)];
                        saved = cand[eval.Groups[singleG][0]];
                        eval.SetGroupPos(cand, singleG, eval.ProjectGroupIntoKv(singleG, saved + PickMove(singleG, step)));
                    } else if (mt < 9) {
                        int k = Math.Min(pool.Count, 2 + rng.Next(2));
                        for (int j = 0; j < k; ++j) {
                            int gid = pool[rng.Next(pool.Count)];
                            eval.SetGroupPos(cand, gid, eval.ProjectGroupIntoKv(gid, cand[eval.Groups[gid][0]] + PickMove(gid, step)));
                        }
                    } else {
                        foreach (int gid in pool)
                            eval.SetGroupPos(cand, gid, eval.ProjectGroupIntoKv(gid, cand[eval.Groups[gid][0]] + PickMove(gid, step)));
                    }

                    var ev = eval.Evaluate(cand); evals++;
                    if (IsBetterEval(ev, bestEv)) {
                        bestEv = ev; bestPos = (Vector3d[])cand.Clone();
                        if (bestEv.IsClean) return true;
                    }

                    bool accept = false;
                    if (pureSmooth) {
                        double sc = ev.SmoothCost + 0.5 * ev.TotalDefects;
                        double cc = curEv.SmoothCost + 0.5 * curEv.TotalDefects;
                        if (sc < cc) accept = true;
                        else {
                            double temp = 0.25 * (1.0 - (double)it / innerSteps) + 1e-4;
                            if (rng.NextDouble() < Math.Exp(-(sc - cc) / temp)) accept = true;
                        }
                    } else {
                        accept = IsBetterEval(ev, curEv);
                        if (!accept && allowTunnel) {
                            double temp = 1.5 * (1.0 - (double)it / innerSteps) + 0.02;
                            double dE = (ev.TotalDefects - curEv.TotalDefects) + 0.25 * (ev.SmoothCost - curEv.SmoothCost);
                            if (dE <= 0 || rng.NextDouble() < Math.Exp(-dE / temp)) accept = true;
                        }
                    }

                    if (accept) {
                        if (singleG >= 0) eval.SetGroupPos(cur, singleG, cand[eval.Groups[singleG][0]]);
                        else Array.Copy(cand, cur, P.NV);
                        curEv = ev; noImp = 0;
                        step = Math.Min(ml, step * 1.15);
                    } else {
                        if (singleG >= 0) eval.SetGroupPos(cand, singleG, saved);
                        else Array.Copy(cur, cand, P.NV);
                        noImp++;
                        if (noImp >= 14) {
                            step *= 0.45; noImp = 0;
                            if (step < ml * 1e-11) step = ml * Math.Pow(10.0, -8.5 + 8.0 * rng.NextDouble());
                        }
                    }
                }
            }

            return bestEv.IsClean;
        }

        static bool RunCountLimitedShrink(
            ClusterEvaluator evalInf, Vector3d[] startPos, Random rng, int maxEvals,
            out Vector3d[] bestPos, out int evals)
        {
            var P = evalInf.P;
            evals = 0;
            bestPos = (Vector3d[])startPos.Clone();
            var ev0 = evalInf.Evaluate(bestPos, computeSmooth: false); evals++;
            if (ev0.TotalDefects > 0) return false;
            double bestRatio = evalInf.MaxD1Ratio(bestPos);
            if (bestRatio <= 1.0) return true;

            var gDirs = BuildIntrinsicGroupDirs(evalInf, out var e1, out var e2, out var e3);

            // Step 1: binary search uniform radial shrink toward OrigPos
            {
                double lo = 0.0, hi = 1.0;
                var cand = new Vector3d[P.NV];
                for (int it = 0; it < 35 && evals < maxEvals; ++it) {
                    double mid = 0.5 * (lo + hi);
                    for (int v = 0; v < P.NV; ++v) cand[v] = P.OrigPos[v] + mid * (startPos[v] - P.OrigPos[v]);
                    evals++;
                    if (evalInf.Evaluate(cand, computeSmooth: false).TotalDefects == 0) {
                        hi = mid;
                        double r = evalInf.MaxD1Ratio(cand);
                        if (r < bestRatio) { bestRatio = r; bestPos = (Vector3d[])cand.Clone(); }
                    } else lo = mid;
                }
            }
            if (bestRatio <= 1.0) return true;

            // Step 2: worst-ratio pull & sideways exploration back inside 1.0x K_v (strictly count-limited!)
            int ng = evalInf.Groups.Length;
            double ml = P.PatchMaxLength;
            var cur = (Vector3d[])bestPos.Clone();
            double step = bestRatio * ml * 0.2;
            int noImp = 0;

            while (evals < maxEvals && bestRatio > 1.0) {
                var cand = (Vector3d[])cur.Clone();
                int mode = rng.Next(4);
                if (mode == 0) {
                    int worstG = 0; double worstR = -1;
                    for (int gid = 0; gid < ng; ++gid) {
                        foreach (int v in evalInf.Groups[gid])
                            foreach (var b in P.VertBalls[v]) {
                                double r = (b.Carry + cur[v].Distance(b.Center)) / b.BaseMl;
                                if (r > worstR) { worstR = r; worstG = gid; }
                            }
                    }
                    int v0 = evalInf.Groups[worstG][0];
                    Vector3d pull = P.OrigPos[v0] - cur[v0];
                    double alpha = 0.05 + 0.5 * rng.NextDouble();
                    evalInf.SetGroupPos(cand, worstG, cur[v0] + alpha * pull + step * 0.2 * RandomUnitInFrame(rng, e1, e2, e3));
                } else if (mode == 1) {
                    double alpha = 0.01 + 0.1 * rng.NextDouble();
                    for (int gid = 0; gid < ng; ++gid) {
                        int v0 = evalInf.Groups[gid][0];
                        evalInf.SetGroupPos(cand, gid, cur[v0] + alpha * (P.OrigPos[v0] - cur[v0]) + step * 0.1 * RandomUnitInFrame(rng, e1, e2, e3));
                    }
                } else if (mode == 2) {
                    int k = 1 + rng.Next(Math.Min(3, ng));
                    for (int j = 0; j < k; ++j) {
                        int gid = rng.Next(ng);
                        var dl = gDirs[gid];
                        Vector3d d = (rng.Next(2) == 0) ? dl[rng.Next(dl.Count)] : RandomUnitInFrame(rng, e1, e2, e3);
                        evalInf.SetGroupPos(cand, gid, cur[evalInf.Groups[gid][0]] + step * (2.0 * rng.NextDouble() - 1.0) * d);
                    }
                } else {
                    for (int gid = 0; gid < ng; ++gid)
                        if (rng.Next(2) == 0) {
                            int v0 = evalInf.Groups[gid][0];
                            evalInf.SetGroupPos(cand, gid, 0.5 * (cur[v0] + P.OrigPos[v0]));
                        }
                }

                double rCand = evalInf.MaxD1Ratio(cand);
                if (rCand < bestRatio * (1.0 - 1e-9)) {
                    var ev = evalInf.Evaluate(cand, computeSmooth: false); evals++;
                    if (ev.TotalDefects == 0) {
                        cur = cand;
                        bestPos = (Vector3d[])cand.Clone();
                        bestRatio = rCand;
                        noImp = 0;
                        step = Math.Min(bestRatio * ml, step * 1.15);
                        if (bestRatio <= 0.999999999999) return true;
                        continue;
                    }
                } else if (rCand <= bestRatio && rng.NextDouble() < 0.15) {
                    var ev = evalInf.Evaluate(cand, computeSmooth: false); evals++;
                    if (ev.TotalDefects == 0) { cur = cand; continue; }
                }
                noImp++;
                if (noImp >= 30) {
                    step *= 0.5; noImp = 0;
                    if (step < ml * 1e-10) step = bestRatio * ml * 0.3;
                }
            }
            return bestRatio <= 1.0;
        }
    }
}
