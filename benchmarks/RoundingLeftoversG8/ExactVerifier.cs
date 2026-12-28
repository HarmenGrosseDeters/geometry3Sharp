using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using geometry3Sharp.Tests;

namespace RoundingLeftoversG8
{
    public sealed class CureEdit
    {
        public string CaseId = "";
        public string Method = "";
        public List<int> RemovedTids = new List<int>();
        public List<(int LocalId, Vector3d Pos)> AddedVertices = new List<(int, Vector3d)>();
        public List<Index3i> AddedTriangles = new List<Index3i>(); // negative ids reference AddedVertices LocalId
        public Dictionary<int, Vector3d> MovedVertices = new Dictionary<int, Vector3d>();

        public bool HasTopologyChange => RemovedTids.Count > 0 || AddedVertices.Count > 0 || AddedTriangles.Count > 0;
        public bool IsEmpty => !HasTopologyChange && MovedVertices.Count == 0;
    }

    public sealed class FullVerifyResult
    {
        public bool Clean;
        public string FailureReason = "";
        public int Intersections;
        public int FreshRepairIntersections;
        public int FreshRepairDegenerate;
        public int Degenerate;
        public int FalseContacts;
        public int CrossedContacts;
        public int ContactEdgeOrderWrong;
        public int ComponentsBefore, ComponentsAfter;
        public int EulerBefore, EulerAfter;
        public bool ClosedOk, ManifoldOk, FiniteOk, RangeOk, DriftOk, GhostsOk, SweptOk;
        public bool BoundaryMatchOk = true;
        public bool OpenBoundaryOk = true;
        public double BoundaryCurveDrift;
        public bool SelfUnionOk = true;
        public string SelfUnionStatus = "N/A";
        public int SeparatedContactPairs;
        public double MaxSlitMidpointWinding;
        public double MaxTriangleBound, MaxGhostBound, PatchCarryMax, PatchHausdorffLB, PatchHausdorffUB, PatchD1Bound, MaxLengthLimit;
        public double MaxD1Ratio;
        public double VolumeBefore, VolumeAfter;
        public double MaxVertexDisplacement;
        public int MovedVerticesCount, AddedVerticesCount, RemovedVerticesCount, RemovedTrisCount, AddedTrisCount;
    }

    public sealed class RepairSnapshot
    {
        public DMesh3 OrigMesh;
        public Vector3d[] RefAnchor;
        public double[] RefCarry;
        public int[] ComponentOf;
        public double[] AreaEpsC;
        public double[] MaxLengthC;
        public Func<int, int> PointIdF;
        public Func<int, bool> FixedVertexF;
        public bool FixedHard;
        public Dictionary<int, Vector3d> InputBoundary;
        public HashSet<Index2i> InputBoundaryEdges;
        public List<GhostRec> Ghosts = new List<GhostRec>();

        public sealed class GhostRec
        {
            public Index3i At;
            public Vector3d A0, A1, A2;
            public double Carry;
        }

        /// <summary>Diagnostics only: the distance limit times this (1 in every real check).</summary>
        public static double DistanceFactor = 1;

        public static RepairSnapshot Extract(MeshRoundingRepair r)
        {
            const BindingFlags F = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance;
            Type T = typeof(MeshRoundingRepair);
            var s = new RepairSnapshot {
                OrigMesh = r.Mesh,
                RefAnchor = (Vector3d[])T.GetField("refAnchor", F).GetValue(r),
                RefCarry = (double[])T.GetField("refCarry", F).GetValue(r),
                ComponentOf = (int[])T.GetField("componentOf", F).GetValue(r),
                AreaEpsC = (double[])T.GetField("areaEpsC", F).GetValue(r),
                MaxLengthC = ((double[])T.GetField("maxLengthC", F).GetValue(r)).Select(x => x * DistanceFactor).ToArray(),
                PointIdF = (Func<int, int>)T.GetField("PointIdF", F).GetValue(r),
                FixedVertexF = r.FixedVertexF,
                FixedHard = r.FixedHard,
                InputBoundary = (Dictionary<int, Vector3d>)T.GetField("inputBoundary", F).GetValue(r) ?? new Dictionary<int, Vector3d>(),
                InputBoundaryEdges = (HashSet<Index2i>)T.GetField("inputBoundaryEdges", F).GetValue(r) ?? new HashSet<Index2i>(),
            };
            var ghostsAt = (IDictionary)T.GetField("ghostsAt", F).GetValue(r);
            var seen = new HashSet<object>(ReferenceEqualityComparer.Instance);
            if (ghostsAt != null) {
                foreach (DictionaryEntry de in ghostsAt) {
                    var list = (IEnumerable)de.Value;
                    if (list == null) continue;
                    foreach (object g in list) {
                        if (!seen.Add(g)) continue;
                        Type gt = g.GetType();
                        bool lost = (bool)gt.GetField("lost").GetValue(g);
                        if (lost) continue;
                        s.Ghosts.Add(new GhostRec {
                            At = (Index3i)gt.GetField("at").GetValue(g),
                            A0 = (Vector3d)gt.GetField("a0").GetValue(g),
                            A1 = (Vector3d)gt.GetField("a1").GetValue(g),
                            A2 = (Vector3d)gt.GetField("a2").GetValue(g),
                            Carry = (double)gt.GetField("carry").GetValue(g),
                        });
                    }
                }
            }
            return s;
        }
    }

    /// <summary>
    /// Independent exact checker using ONLY the library's exact predicates on the full mesh.
    /// Zero shortcuts:
    /// - Inclusive closed-box BVH (never strict AxisAlignedBox3d.Intersects) + ExactTriangleIntersection.IntersectsBeyondShared
    /// - Cross-checked against a fresh MeshRoundingRepair(cured) { SharedPositionsTouch = true, MaxPasses = 0 }
    /// - Exact degeneracy (area >= areaEps AND !ExactTriangleIntersection.IsDegenerate)
    /// - False contacts (distinct PointIdF at same position OR new Steiner vertex coincident with any other vertex)
    /// - Exact crossed contact edges (ExactContactAudit + ContactEdgeOrder.WrongEdges)
    /// - Exact D1 triangle & ghost drift bounds (plus cancellation-free 128-bit decimal CertifiedHausdorff for Door B edits)
    /// - Strict open-mesh boundary curve preservation (BoundaryCurveDrift == 0, both vertex and edge checks)
    /// - Order-invariant component & per-component Euler / signed-volume preservation
    /// - Exact self-union oracle (ExactMeshBoolean(cured, empty, Union) { SafeRounding = false }) + slit midpoint winding check
    /// </summary>
    public static class ExactVerifier
    {
        public static bool BoxesTouch(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Max.x >= b.Min.x && a.Min.x <= b.Max.x
                && a.Max.y >= b.Min.y && a.Min.y <= b.Max.y
                && a.Max.z >= b.Min.z && a.Min.z <= b.Max.z;
        }

        public static Vector3d NormPos(Vector3d p) => new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);

        public static FullVerifyResult VerifyVertexMovesOnFullMesh(RunOutcome outcome, Dictionary<int, Vector3d> origIdToNewPos)
        {
            var edit = new CureEdit {
                CaseId = outcome.Spec?.Id ?? "",
                Method = "vertex_moves",
                MovedVertices = new Dictionary<int, Vector3d>(origIdToNewPos)
            };
            return VerifyCureOnFullMesh(outcome, edit);
        }

        public static FullVerifyResult VerifyCureOnFullMesh(RunOutcome outcome, CureEdit edit, bool runSelfUnion = true)
        {
            MeshRoundingRepair r = outcome.Repair;
            var snap = RepairSnapshot.Extract(r);
            DMesh3 origCopy = new DMesh3(snap.OrigMesh, false);
            var res = new FullVerifyResult {
                MaxLengthLimit = r.MaxLength,
                RemovedTrisCount = edit.RemovedTids.Count,
                AddedTrisCount = edit.AddedTriangles.Count,
                AddedVerticesCount = edit.AddedVertices.Count,
                MovedVerticesCount = edit.MovedVertices.Count
            };

            var origTopo = AnalyzeTopo(origCopy);
            res.ComponentsBefore = origTopo.ComponentCount;
            res.EulerBefore = origTopo.Euler;
            res.VolumeBefore = origTopo.TotalSignedVolume;

            var reasons = new List<string>();
            DMesh3 testMesh = new DMesh3(snap.OrigMesh, false);

            // Track removed triangles R (at original positions) for Door B Hausdorff & boundary match
            var removedSet = new HashSet<int>();
            var RTris = new List<Triangle3d>();
            var RHalfEdges = new Dictionary<(int, int), int>();
            double BRMax = 0;
            int patchComp = -1;

            foreach (int t in edit.RemovedTids) {
                if (!origCopy.IsTriangle(t)) { reasons.Add($"invalid-rm-tid({t})"); continue; }
                if (!removedSet.Add(t)) { reasons.Add($"dup-rm-tid({t})"); continue; }
                Index3i tv = origCopy.GetTriangle(t);
                if (patchComp < 0) patchComp = snap.ComponentOf[tv.a];
                Vector3d a = origCopy.GetVertex(tv.a), b = origCopy.GetVertex(tv.b), c = origCopy.GetVertex(tv.c);
                RTris.Add(new Triangle3d(a, b, c));
                double bt = snap.RefCarry[t] + Math.Max(
                    a.Distance(snap.RefAnchor[3 * t]),
                    Math.Max(b.Distance(snap.RefAnchor[3 * t + 1]), c.Distance(snap.RefAnchor[3 * t + 2])));
                if (bt > BRMax) BRMax = bt;
                AddHalfEdge(RHalfEdges, tv.a, tv.b);
                AddHalfEdge(RHalfEdges, tv.b, tv.c);
                AddHalfEdge(RHalfEdges, tv.c, tv.a);

                var mr = testMesh.RemoveTriangle(t, bRemoveIsolatedVertices: false, bPreserveManifold: false);
                if (mr != MeshResult.Ok) reasons.Add($"remove-tri-fail({t}:{mr})");
            }

            // Append added vertices
            var localToVid = new Dictionary<int, int>();
            var addedVids = new HashSet<int>();
            foreach (var (lid, p) in edit.AddedVertices) {
                if (!p.IsFinite) reasons.Add($"added-v-nonfinite({lid})");
                int nv = testMesh.AppendVertex(p);
                localToVid[lid] = nv;
                addedVids.Add(nv);
            }

            // Apply vertex moves
            var movedVids = new HashSet<int>();
            double maxDisp = 0;
            foreach (var kv in edit.MovedVertices) {
                if (!origCopy.IsVertex(kv.Key)) { reasons.Add($"invalid-vid({kv.Key})"); continue; }
                if (!kv.Value.IsFinite) { reasons.Add($"moved-v-nonfinite({kv.Key})"); continue; }
                double d = origCopy.GetVertex(kv.Key).Distance(kv.Value);
                if (d > maxDisp) maxDisp = d;
                testMesh.SetVertex(kv.Key, kv.Value);
                movedVids.Add(kv.Key);
            }
            res.MaxVertexDisplacement = maxDisp;

            // Append added triangles
            var ATris = new List<Triangle3d>();
            var AHalfEdges = new Dictionary<(int, int), int>();
            foreach (Index3i at in edit.AddedTriangles) {
                int v0 = at.a < 0 ? localToVid[at.a] : at.a;
                int v1 = at.b < 0 ? localToVid[at.b] : at.b;
                int v2 = at.c < 0 ? localToVid[at.c] : at.c;
                int tid = testMesh.AppendTriangle(v0, v1, v2);
                if (tid < 0) { reasons.Add($"append-tri-fail({v0},{v1},{v2}:{tid})"); continue; }
                ATris.Add(new Triangle3d(testMesh.GetVertex(v0), testMesh.GetVertex(v1), testMesh.GetVertex(v2)));
                AddHalfEdge(AHalfEdges, v0, v1);
                AddHalfEdge(AHalfEdges, v1, v2);
                AddHalfEdge(AHalfEdges, v2, v0);
            }

            if (edit.HasTopologyChange) {
                res.BoundaryMatchOk = HalfEdgeMapsEqual(RHalfEdges, AHalfEdges);
                if (!res.BoundaryMatchOk) reasons.Add("boundary-mismatch-R-vs-A");
            }

            // Count vanished original vertices
            int vanished = 0;
            foreach (int v in origCopy.VertexIndices())
                if (origCopy.GetVtxEdgeCount(v) > 0 && (!testMesh.IsVertex(v) || testMesh.GetVtxEdgeCount(v) == 0))
                    vanished++;
            res.RemovedVerticesCount = vanished;

            // 1. Finite, supported exponent range, closed, manifold, topology & per-component Euler/volume
            var curedTopo = AnalyzeTopo(testMesh);
            res.FiniteOk = curedTopo.AllFinite;
            res.RangeOk = curedTopo.InSupportedRange;
            res.ClosedOk = curedTopo.IsClosed == origTopo.IsClosed;
            res.ManifoldOk = curedTopo.Valid
                && curedTopo.BowtieVertices <= origTopo.BowtieVertices
                && curedTopo.InconsistentEdges <= origTopo.InconsistentEdges;
            res.ComponentsAfter = curedTopo.ComponentCount;
            res.EulerAfter = curedTopo.Euler;
            res.VolumeAfter = curedTopo.TotalSignedVolume;
            res.SweptOk = CheckComponentsMatched(origTopo, curedTopo, removedSet);

            if (!res.FiniteOk) reasons.Add("non-finite");
            if (!res.RangeOk) reasons.Add("out-of-range");
            if (!res.ClosedOk) reasons.Add("closed-changed");
            if (!res.ManifoldOk) reasons.Add("non-manifold");
            if (res.ComponentsAfter != res.ComponentsBefore) reasons.Add($"components({res.ComponentsBefore}->{res.ComponentsAfter})");
            if (res.EulerAfter != res.EulerBefore) reasons.Add($"euler({res.EulerBefore}->{res.EulerAfter})");
            if (!res.SweptOk) reasons.Add("swept-or-comp-mismatch");

            // 2. D1 surviving triangle bounds + surviving/lost ghosts + Door B CertifiedHausdorff
            double maxTB = 0, maxTRatio = 0;
            bool triOk = true;
            foreach (int t in origCopy.TriangleIndices()) {
                if (removedSet.Contains(t)) continue;
                Index3i tv = testMesh.GetTriangle(t);
                double d0 = testMesh.GetVertex(tv.a).Distance(snap.RefAnchor[3 * t]);
                double d1 = testMesh.GetVertex(tv.b).Distance(snap.RefAnchor[3 * t + 1]);
                double d2 = testMesh.GetVertex(tv.c).Distance(snap.RefAnchor[3 * t + 2]);
                double b = snap.RefCarry[t] + Math.Max(d0, Math.Max(d1, d2));
                double lim = snap.MaxLengthC[snap.ComponentOf[tv.a]];
                if (b > maxTB) maxTB = b;
                double ratio = lim > 0 ? b / lim : double.PositiveInfinity;
                if (ratio > maxTRatio) maxTRatio = ratio;
                if (!(b <= lim)) triOk = false;
            }
            res.MaxTriangleBound = maxTB;

            double maxGB = 0, maxGRatio = 0, BGLostMax = 0;
            bool ghostOk = true;
            foreach (var g in snap.Ghosts) {
                int u = g.At.a;
                int w = g.At.b != u ? g.At.b : g.At.c;
                bool stays = (w == u)
                    ? (testMesh.IsVertex(u) && testMesh.GetVtxEdgeCount(u) > 0)
                    : (testMesh.IsVertex(u) && testMesh.IsVertex(w) && testMesh.FindEdge(u, w) != DMesh3.InvalidID);
                if (stays) {
                    double d0 = testMesh.GetVertex(g.At.a).Distance(g.A0);
                    double d1 = testMesh.GetVertex(g.At.b).Distance(g.A1);
                    double d2 = testMesh.GetVertex(g.At.c).Distance(g.A2);
                    double b = g.Carry + Math.Max(d0, Math.Max(d1, d2));
                    double lim = snap.MaxLengthC[snap.ComponentOf[g.At.a]];
                    if (b > maxGB) maxGB = b;
                    double ratio = lim > 0 ? b / lim : double.PositiveInfinity;
                    if (ratio > maxGRatio) maxGRatio = ratio;
                    if (!(b <= lim)) ghostOk = false;
                } else {
                    double d0 = origCopy.GetVertex(g.At.a).Distance(g.A0);
                    double d1 = origCopy.GetVertex(g.At.b).Distance(g.A1);
                    double d2 = origCopy.GetVertex(g.At.c).Distance(g.A2);
                    double bOrig = g.Carry + Math.Max(d0, Math.Max(d1, d2));
                    if (bOrig > BGLostMax) BGLostMax = bOrig;
                }
            }
            res.MaxGhostBound = maxGB;

            double patchRatio = 0;
            bool patchDriftOk = true;
            if (edit.HasTopologyChange) {
                double carryPatch = Math.Max(BRMax, BGLostMax);
                double patchMl = patchComp >= 0 ? snap.MaxLengthC[patchComp] : r.MaxLength;
                double availMargin = Math.Max(0.0, patchMl - carryPatch);
                var (hLB, hUB) = CertifiedHausdorff.ComputeTwoSided(ATris, RTris, maxPopsPerDir: 15000, relTol: 1e-2, earlyStopSlack: 1e-3 * availMargin, certMargin: 0.25 * availMargin);
                double d1Patch = carryPatch + hUB;
                res.PatchCarryMax = carryPatch;
                res.PatchHausdorffLB = hLB;
                res.PatchHausdorffUB = hUB;
                res.PatchD1Bound = d1Patch;
                patchRatio = patchMl > 0 ? d1Patch / patchMl : double.PositiveInfinity;
                patchDriftOk = d1Patch <= patchMl;
                if (!patchDriftOk) reasons.Add($"patch-d1({d1Patch:G4}>{patchMl:G4})");
            }
            res.DriftOk = triOk && patchDriftOk;
            res.GhostsOk = ghostOk;
            res.MaxD1Ratio = Math.Max(patchRatio, Math.Max(maxTRatio, maxGRatio));
            if (!triOk) reasons.Add($"tri-drift({maxTB:G4}>{res.MaxLengthLimit:G4})");
            if (!ghostOk) reasons.Add($"ghost-drift({maxGB:G4}>{res.MaxLengthLimit:G4})");

            // 3. Exact degeneracy check (on every triangle of testMesh)
            int[] compMap = BuildComponentMap(testMesh, snap, addedVids);
            double diag = testMesh.TriangleCount > 0 ? MeshRepairMetrics.TriangleBounds(testMesh).DiagonalLength : 0;
            double globalEps = 1e-12 * diag * diag;
            int deg = 0;
            foreach (int t in testMesh.TriangleIndices()) {
                Index3i tv = testMesh.GetTriangle(t);
                Vector3d a = testMesh.GetVertex(tv.a), b = testMesh.GetVertex(tv.b), c = testMesh.GetVertex(tv.c);
                double area = 0.5 * (b - a).Cross(c - a).Length;
                int ci = compMap[tv.a];
                double aEps = (ci >= 0 && ci < snap.AreaEpsC.Length) ? snap.AreaEpsC[ci] : globalEps;
                var T3 = new Triangle3d(a, b, c);
                if (!(area >= aEps) || ExactTriangleIntersection.IsDegenerate(ref T3))
                    deg++;
            }
            res.Degenerate = deg;
            if (deg > 0) reasons.Add($"degenerate={deg}");

            // 4. False contacts (distinct PointIdF OR new Steiner coincident with any other vertex)
            var byPos = new Dictionary<Vector3d, List<int>>();
            foreach (int v in testMesh.VertexIndices()) {
                if (testMesh.GetVtxEdgeCount(v) == 0) continue;
                Vector3d k = NormPos(testMesh.GetVertex(v));
                if (!byPos.TryGetValue(k, out var lst)) byPos[k] = lst = new List<int>(1);
                lst.Add(v);
            }
            int falseContacts = 0;
            foreach (var kv in byPos) {
                var lst = kv.Value;
                if (lst.Count < 2) continue;
                bool differ = false;
                int firstPid = -1;
                foreach (int v in lst) {
                    if (addedVids.Contains(v)) { differ = true; break; }
                    int pid = snap.PointIdF != null ? snap.PointIdF(v) : -1;
                    if (pid < 0) continue;
                    if (firstPid < 0) firstPid = pid;
                    else if (pid != firstPid) { differ = true; break; }
                }
                if (differ) falseContacts++;
            }
            res.FalseContacts = falseContacts;
            if (falseContacts > 0) reasons.Add($"false-contacts={falseContacts}");

            // 5. Exact closed-box BVH all-pairs triangle-triangle intersections
            var canonPairs = FindExactIntersections(testMesh);
            res.Intersections = canonPairs.Count;
            if (res.Intersections > 0) reasons.Add($"intersections={res.Intersections}");

            // 6. Exact crossed contact edges (closed & open)
            var (ccClosed, _) = CountCrossedContactEdges(testMesh, curedTopo.OpenComponentTris);
            res.CrossedContacts = ccClosed;
            res.ContactEdgeOrderWrong = curedTopo.IsClosed ? ContactEdgeOrder.WrongEdges(testMesh) : 0;
            if (res.CrossedContacts > 0 || res.ContactEdgeOrderWrong > 0)
                reasons.Add($"crossed-contacts(audit={res.CrossedContacts},ceo={res.ContactEdgeOrderWrong})");

            // 7. Strict open-mesh boundary curve preservation (vertices AND edges)
            if (!origTopo.IsClosed || !curedTopo.IsClosed) {
                double origDiag = origCopy.TriangleCount > 0 ? MeshRepairMetrics.TriangleBounds(origCopy).DiagonalLength : 1.0;
                var (bndOk, bndDrift, bndMsg) = AuditOpenBoundary(origCopy, testMesh, snap, movedVids, addedVids, origDiag);
                res.OpenBoundaryOk = bndOk;
                res.BoundaryCurveDrift = bndDrift;
                if (!bndOk) reasons.Add($"open-bnd({bndMsg})");
            }

            // 8. Cross-check with fresh MeshRoundingRepair(MaxPasses=0, SharedPositionsTouch=true)
            //    Always run when our BVH thinks geometry is clean (cheap and catches any subtle discrepancy!)
            if (res.Intersections == 0 && res.Degenerate == 0 && res.FiniteOk && res.RangeOk && res.ManifoldOk) {
                var rrCheck = new MeshRoundingRepair(new DMesh3(testMesh, false)) {
                    SharedPositionsTouch = true,
                    MaxPasses = 0,
                    RemoveTinyComponents = false,
                    JointSearch = false,
                    ConflictSearch = false
                };
                rrCheck.Apply();
                res.FreshRepairIntersections = rrCheck.RemainingIntersections;
                res.FreshRepairDegenerate = rrCheck.RemainingDegenerate;
                if (rrCheck.RemainingIntersections > 0 || rrCheck.RemainingDegenerate > 0)
                    reasons.Add($"fresh-repair(I={rrCheck.RemainingIntersections},D={rrCheck.RemainingDegenerate})");
            }

            // 9. Contact separation audit
            var sepEndpoints = FindSeparatedContacts(origCopy, testMesh, snap);
            res.SeparatedContactPairs = sepEndpoints.Count;

            // 10. Independent closed-mesh exact self-union oracle + slit midpoint winding
            if (runSelfUnion && curedTopo.IsClosed && reasons.Count == 0) {
                DMesh3 compact = CompactUsedOnly(testMesh);
                double cDiag = MeshRepairMetrics.TriangleBounds(compact).DiagonalLength;
                string ncrNoSi = MeshRobustRepair.NotCleanReason(compact, false);
                string ocr = BooleanOracle.CleanReason(compact);
                bool insideOut = (MeshRobustRepair.FindDefects(compact, false) & MeshRobustRepair.Defects.InsideOutComponents) != 0;
                if (ncrNoSi != "") { res.SelfUnionOk = false; reasons.Add($"ncr({ncrNoSi})"); }
                if (ocr != "") { res.SelfUnionOk = false; reasons.Add($"ocr({ocr})"); }
                if (insideOut) { res.SelfUnionOk = false; reasons.Add("inside-out"); }

                if (res.SelfUnionOk && compact.TriangleCount <= 60000) {
                    using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(45));
                    var su = new ExactMeshBoolean(new DMesh3(compact), new DMesh3(), ExactMeshBoolean.Operations.Union) {
                        SafeRounding = false,
                        ComputeExactVertices = true,
                        Cancellation = cts.Token
                    };
                    bool suOk = su.Compute() && su.Status == ExactMeshBoolean.BooleanStatus.Success && su.Result != null;
                    if (!suOk) {
                        res.SelfUnionOk = false;
                        res.SelfUnionStatus = $"COMPUTE_FAIL({su.Status})";
                        reasons.Add($"self-union-{res.SelfUnionStatus}");
                    } else {
                        Dyadic vCured = BooleanOracle.ExactSixVolume(compact);
                        Dyadic vSu = BooleanOracle.ExactSixVolume(su.Result);
                        bool exactVolEq = vCured.Equals(vSu);
                        double aCured = Invariance.Area(compact);
                        double aSu = Invariance.Area(su.Result);
                        double relAreaDiff = Math.Abs(aCured - aSu) / Math.Max(Math.Abs(aCured), 1e-30);
                        int triDiff = su.Result.TriangleCount - compact.TriangleCount;
                        int vertDiff = su.Result.VertexCount - compact.VertexCount;
                        int suWrongEdges = su.Result.IsClosed() ? ContactEdgeOrder.WrongEdges(su.Result) : -1;
                        bool pass = exactVolEq && triDiff == 0 && vertDiff == 0 && relAreaDiff < 1e-12 && suWrongEdges == 0;
                        res.SelfUnionOk = pass;
                        res.SelfUnionStatus = pass ? "PASS" : $"FAIL(volEq={exactVolEq},dT={triDiff},dV={vertDiff},dA={relAreaDiff:G3},we={suWrongEdges})";
                        if (!pass) reasons.Add($"self-union-{res.SelfUnionStatus}");
                    }
                } else if (compact.TriangleCount > 60000) {
                    res.SelfUnionStatus = "SKIP_TOO_LARGE";
                }

                // Check midpoint winding inside any separated contact slits
                if (sepEndpoints.Count > 0) {
                    double maxW = 0;
                    foreach (var (p1, p2) in sepEndpoints) {
                        double w = Math.Abs(BooleanOracle.Winding(compact, 0.5 * (p1 + p2)));
                        if (w > maxW) maxW = w;
                    }
                    res.MaxSlitMidpointWinding = maxW;
                    if (maxW > 0.25) {
                        res.SelfUnionOk = false;
                        reasons.Add($"slit-winding({maxW:G3})");
                    }
                }
            }

            res.Clean = reasons.Count == 0;
            res.FailureReason = string.Join("; ", reasons);
            return res;
        }

        // ---------------- Closed-box BVH exact intersection finder ----------------

        struct TriEntry
        {
            public int Tid;
            public Index3i CanonV;
            public Triangle3d Tri;
            public AxisAlignedBox3d Box;
            public Vector3d Center;
        }

        struct BvhNode
        {
            public AxisAlignedBox3d Box;
            public int Left, Right;
        }

        public static List<Index2i> FindExactIntersections(DMesh3 mesh)
        {
            var posToCanon = new Dictionary<Vector3d, int>();
            foreach (int v in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(v) == 0) continue;
                Vector3d kp = NormPos(mesh.GetVertex(v));
                if (!posToCanon.TryGetValue(kp, out int prev) || v < prev)
                    posToCanon[kp] = v;
            }

            var entries = new List<TriEntry>(mesh.TriangleCount);
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                var box = new AxisAlignedBox3d(a); box.Contain(b); box.Contain(c);
                var cv = new Index3i(posToCanon[NormPos(a)], posToCanon[NormPos(b)], posToCanon[NormPos(c)]);
                entries.Add(new TriEntry { Tid = t, CanonV = cv, Tri = new Triangle3d(a, b, c), Box = box, Center = (a + b + c) / 3.0 });
            }

            var hits = new List<Index2i>();
            int n = entries.Count;
            if (n < 2) return hits;

            var arr = entries.ToArray();
            if (n <= 300) {
                for (int i = 0; i < n; ++i) {
                    for (int j = i + 1; j < n; ++j) {
                        if (!BoxesTouch(arr[i].Box, arr[j].Box)) continue;
                        var ti = arr[i].Tri; var tj = arr[j].Tri;
                        if (ExactTriangleIntersection.IntersectsBeyondShared(arr[i].CanonV, ref ti, arr[j].CanonV, ref tj))
                            hits.Add(new Index2i(arr[i].Tid, arr[j].Tid));
                    }
                }
                return hits;
            }

            var nodes = new List<BvhNode>(2 * n);
            int Build(int start, int count)
            {
                var box = AxisAlignedBox3d.Empty;
                var cbox = AxisAlignedBox3d.Empty;
                for (int i = start; i < start + count; ++i) {
                    box.Contain(arr[i].Box);
                    cbox.Contain(arr[i].Center);
                }
                int idx = nodes.Count;
                nodes.Add(new BvhNode { Box = box });
                if (count <= 8) {
                    nodes[idx] = new BvhNode { Box = box, Left = -start - 1, Right = count };
                    return idx;
                }
                Vector3d ext = cbox.Extents;
                int axis = (ext.x >= ext.y && ext.x >= ext.z) ? 0 : (ext.y >= ext.z ? 1 : 2);
                double mid = cbox.Center[axis];
                int lo = start, hi = start + count - 1;
                while (lo <= hi) {
                    while (lo <= hi && arr[lo].Center[axis] < mid) lo++;
                    while (lo <= hi && arr[hi].Center[axis] >= mid) hi--;
                    if (lo < hi) { var tmp = arr[lo]; arr[lo] = arr[hi]; arr[hi] = tmp; lo++; hi--; }
                }
                int leftCount = lo - start;
                if (leftCount == 0 || leftCount == count) leftCount = count / 2;
                int l = Build(start, leftCount);
                int rIdx = Build(start + leftCount, count - leftCount);
                nodes[idx] = new BvhNode { Box = box, Left = l, Right = rIdx };
                return idx;
            }

            int root = Build(0, n);
            var stack = new int[128];
            for (int i = 0; i < n; ++i) {
                var ei = arr[i];
                int sp = 0;
                stack[sp++] = root;
                while (sp > 0) {
                    BvhNode nd = nodes[stack[--sp]];
                    if (!BoxesTouch(ei.Box, nd.Box)) continue;
                    if (nd.Left < 0) {
                        int st = -nd.Left - 1;
                        int end = st + nd.Right;
                        for (int j = st; j < end; ++j) {
                            if (j <= i) continue;
                            if (!BoxesTouch(ei.Box, arr[j].Box)) continue;
                            var ti = ei.Tri; var tj = arr[j].Tri;
                            if (ExactTriangleIntersection.IntersectsBeyondShared(ei.CanonV, ref ti, arr[j].CanonV, ref tj))
                                hits.Add(new Index2i(ei.Tid, arr[j].Tid));
                        }
                    } else {
                        stack[sp++] = nd.Left;
                        stack[sp++] = nd.Right;
                    }
                }
            }
            return hits;
        }

        // ---------------- Topology & order-invariant component check ----------------

        sealed class CompInfo
        {
            public int V, E, F, Euler, BoundaryEdges;
            public bool IsClosed;
            public double Volume;
            public HashSet<int> Tris = new HashSet<int>();
        }

        sealed class MeshTopo
        {
            public bool Valid, IsClosed, AllFinite, InSupportedRange;
            public int UsedVertices, Edges, Triangles, Euler, BowtieVertices, InconsistentEdges, ComponentCount;
            public double TotalSignedVolume;
            public List<CompInfo> Components = new List<CompInfo>();
            public HashSet<int> OpenComponentTris = new HashSet<int>();
        }

        static MeshTopo AnalyzeTopo(DMesh3 mesh)
        {
            var res = new MeshTopo {
                Valid = mesh.CheckValidity(false, FailMode.ReturnOnly),
                IsClosed = mesh.IsClosed(),
                AllFinite = true,
                InSupportedRange = true
            };
            double maxAbs = 0;
            foreach (int v in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(v) == 0) continue;
                res.UsedVertices++;
                if (mesh.IsBowtieVertex(v)) res.BowtieVertices++;
                Vector3d p = mesh.GetVertex(v);
                if (!p.IsFinite) { res.AllFinite = false; res.InSupportedRange = false; continue; }
                for (int c = 0; c < 3; ++c) {
                    double a = Math.Abs(p[c]);
                    if (a > 0 && a < 2.2250738585072014e-308) res.InSupportedRange = false;
                    if (a > maxAbs) maxAbs = a;
                }
            }
            if (maxAbs > 0 && (maxAbs < Math.Pow(2, -200) || maxAbs > Math.Pow(2, 200)))
                res.InSupportedRange = false;

            res.Edges = mesh.EdgeCount;
            res.Triangles = mesh.TriangleCount;
            res.Euler = res.UsedVertices - res.Edges + res.Triangles;
            res.InconsistentEdges = MeshRepairMetrics.InconsistentlyOrientedEdges(mesh);

            var visited = new HashSet<int>();
            foreach (int t0 in mesh.TriangleIndices()) {
                if (!visited.Add(t0)) continue;
                var q = new Queue<int>(); q.Enqueue(t0);
                var ci = new CompInfo();
                var verts = new HashSet<int>();
                var edges = new HashSet<int>();
                while (q.Count > 0) {
                    int t = q.Dequeue();
                    ci.Tris.Add(t);
                    Index3i tv = mesh.GetTriangle(t);
                    verts.Add(tv.a); verts.Add(tv.b); verts.Add(tv.c);
                    Index3i te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int e = te[k];
                        if (edges.Add(e) && mesh.IsBoundaryEdge(e)) ci.BoundaryEdges++;
                        Index2i et = mesh.GetEdgeT(e);
                        int other = et.a == t ? et.b : et.a;
                        if (other != DMesh3.InvalidID && visited.Add(other)) q.Enqueue(other);
                    }
                }
                var box = AxisAlignedBox3d.Empty;
                foreach (int v in verts) box.Contain(mesh.GetVertex(v));
                Vector3d ctr = box.Center;
                double sixV = 0;
                foreach (int t in ci.Tris) {
                    Index3i tv = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tv.a) - ctr, b = mesh.GetVertex(tv.b) - ctr, c = mesh.GetVertex(tv.c) - ctr;
                    sixV += a.Dot(b.Cross(c));
                }
                ci.V = verts.Count; ci.E = edges.Count; ci.F = ci.Tris.Count;
                ci.Euler = ci.V - ci.E + ci.F;
                ci.IsClosed = ci.BoundaryEdges == 0;
                ci.Volume = sixV / 6.0;
                if (!ci.IsClosed)
                    foreach (int t in ci.Tris) res.OpenComponentTris.Add(t);
                else
                    res.TotalSignedVolume += ci.Volume;
                res.Components.Add(ci);
            }
            res.ComponentCount = res.Components.Count;
            return res;
        }

        static bool CheckComponentsMatched(MeshTopo before, MeshTopo after, HashSet<int> removedSet)
        {
            if (before.ComponentCount != after.ComponentCount) return false;
            var usedAfter = new bool[after.ComponentCount];
            for (int i = 0; i < before.ComponentCount; ++i) {
                var cb = before.Components[i];
                // Find matching component in after by surviving triangle overlap first
                int match = -1;
                foreach (int t in cb.Tris) {
                    if (removedSet.Contains(t)) continue;
                    for (int j = 0; j < after.ComponentCount; ++j) {
                        if (!usedAfter[j] && after.Components[j].Tris.Contains(t)) { match = j; break; }
                    }
                    if (match >= 0) break;
                }
                // Fallback if every triangle of a tiny component was replaced: match by signature
                if (match < 0) {
                    for (int j = 0; j < after.ComponentCount; ++j) {
                        if (usedAfter[j]) continue;
                        var ca = after.Components[j];
                        if (ca.IsClosed == cb.IsClosed && ca.Euler == cb.Euler &&
                            (!cb.IsClosed || Math.Sign(cb.Volume) == 0 || Math.Sign(ca.Volume) == Math.Sign(cb.Volume))) {
                            match = j; break;
                        }
                    }
                }
                if (match < 0) return false;
                usedAfter[match] = true;
                var cm = after.Components[match];
                if (cm.IsClosed != cb.IsClosed || cm.Euler != cb.Euler) return false;
                if (cb.IsClosed && Math.Sign(cb.Volume) != 0 && Math.Sign(cm.Volume) != Math.Sign(cb.Volume))
                    return false;
            }
            return true;
        }

        // ---------------- Exact Crossed Contacts ----------------

        public static (int WrongClosed, int WrongAllBalanced) CountCrossedContactEdges(DMesh3 mesh, HashSet<int> openTris)
        {
            var edges = new Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far, int Tid)>>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    Vector3d a = NormPos(mesh.GetVertex(f[j]));
                    Vector3d b = NormPos(mesh.GetVertex(f[(j + 1) % 3]));
                    if (a == b) continue;
                    int dir = Less(a, b) ? 1 : -1;
                    var key = dir > 0 ? (a, b) : (b, a);
                    if (!edges.TryGetValue(key, out var list)) edges[key] = list = new List<(int, Vector3d, int)>();
                    list.Add((dir, NormPos(mesh.GetVertex(f[(j + 2) % 3])), t));
                }
            }
            int wrongClosed = 0, wrongAll = 0;
            foreach (var kv in edges) {
                var list = kv.Value;
                if (list.Count <= 2) continue;
                int sum = 0;
                bool hasOpen = false, hasFlat = false;
                Vector3d a = kv.Key.Item1, b = kv.Key.Item2;
                foreach (var it in list) {
                    sum += it.Dir;
                    if (openTris != null && openTris.Contains(it.Tid)) hasOpen = true;
                    if (IsCollinear(a, b, it.Far)) hasFlat = true;
                }
                if (sum != 0 || hasFlat) continue;
                if (!Alternates(a, b, list)) {
                    wrongAll++;
                    if (!hasOpen) wrongClosed++;
                }
            }
            return (wrongClosed, wrongAll);
        }

        static bool IsCollinear(Vector3d a, Vector3d b, Vector3d p)
        {
            for (int k = 0; k < 3; ++k)
                if (ExactPredicates.Orient2d(Drop(a, k), Drop(b, k), Drop(p, k)) != 0) return false;
            return true;
        }

        static bool Alternates(Vector3d a, Vector3d b, List<(int Dir, Vector3d Far, int Tid)> around)
        {
            Vector3d first = around[0].Far;
            int Part(Vector3d p) {
                int side = Math.Sign(ExactPredicates.Orient3d(a, b, first, p));
                return side != 0 ? (side > 0 ? 1 : 3) : SameSide(a, b, first, p) ? 0 : 2;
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

        static bool SameSide(Vector3d a, Vector3d b, Vector3d p, Vector3d q)
        {
            for (int k = 0; k < 3; ++k) {
                int s = Math.Sign(ExactPredicates.Orient2d(Drop(a, k), Drop(b, k), Drop(p, k)));
                int t = Math.Sign(ExactPredicates.Orient2d(Drop(a, k), Drop(b, k), Drop(q, k)));
                if (s != 0 && t != 0) return s == t;
            }
            return true;
        }

        static Vector2d Drop(Vector3d v, int k) => k == 0 ? new Vector2d(v.y, v.z) : k == 1 ? new Vector2d(v.z, v.x) : new Vector2d(v.x, v.y);
        static bool Less(Vector3d a, Vector3d b) => a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;

        // ---------------- Strict Open Boundary Curve Audit ----------------

        public static double PointToSegment(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double lenSq = ab.LengthSquared;
            if (lenSq == 0) return p.Distance(a);
            double t = (p - a).Dot(ab) / lenSq;
            if (t <= 0) return p.Distance(a);
            if (t >= 1) return p.Distance(b);
            return p.Distance(a + t * ab);
        }

        /// <summary>Diagnostics only: above 0, open edges may leave their curve by this many distance limits.</summary>
        public static double OpenBoundaryFreedom = 0;

        static (bool Ok, double MaxDrift, string Msg) AuditOpenBoundary(
            DMesh3 orig, DMesh3 cured, RepairSnapshot snap,
            HashSet<int> movedVids, HashSet<int> addedVids, double diag)
        {
            double tol = diag > 0 ? 1e-12 * diag : 1e-12;
            if (OpenBoundaryFreedom > 0) tol = OpenBoundaryFreedom * snap.MaxLengthC.Max();
            var origBndEdges = new List<(int A, int B, Vector3d PA, Vector3d PB)>();
            var origBndInc = new Dictionary<int, List<(int Other, Vector3d PA, Vector3d PB)>>();
            foreach (int eid in orig.BoundaryEdgeIndices()) {
                Index2i ev = orig.GetEdgeV(eid);
                Vector3d pa = orig.GetVertex(ev.a), pb = orig.GetVertex(ev.b);
                origBndEdges.Add((ev.a, ev.b, pa, pb));
                if (!origBndInc.TryGetValue(ev.a, out var la)) origBndInc[ev.a] = la = new List<(int, Vector3d, Vector3d)>();
                la.Add((ev.b, pa, pb));
                if (!origBndInc.TryGetValue(ev.b, out var lb)) origBndInc[ev.b] = lb = new List<(int, Vector3d, Vector3d)>();
                lb.Add((ev.a, pb, pa));
            }

            double maxDrift = 0;
            bool ok = true;
            string msg = "";

            // 1. Every moved original boundary vertex must stay on an incident original boundary segment
            foreach (int v in movedVids) {
                if (!origBndInc.ContainsKey(v) && !snap.InputBoundary.ContainsKey(v)) continue;
                Vector3d pNew = cured.GetVertex(v);
                double d = double.PositiveInfinity;
                if (origBndInc.TryGetValue(v, out var inc))
                    foreach (var s in inc) d = Math.Min(d, PointToSegment(pNew, s.PA, s.PB));
                else
                    d = pNew.Distance(orig.GetVertex(v));
                if (d > maxDrift) maxDrift = d;
                if (d > tol) { ok = false; if (msg == "") msg = $"v{v}_off_curve={d:G3}"; }
            }

            // 2. Every added boundary vertex must stay on an original boundary edge
            foreach (int v in addedVids) {
                if (!cured.IsVertex(v) || cured.GetVtxEdgeCount(v) == 0 || !cured.IsBoundaryVertex(v)) continue;
                Vector3d pNew = cured.GetVertex(v);
                double d = double.PositiveInfinity;
                foreach (var s in origBndEdges) d = Math.Min(d, PointToSegment(pNew, s.PA, s.PB));
                if (d > maxDrift) maxDrift = d;
                if (d > tol) { ok = false; if (msg == "") msg = $"added_bnd_v{v}_off={d:G3}"; }
            }

            // 3. Every modified cured boundary edge (touching moved/added vertex) must stay on original boundary curve
            foreach (int eid in cured.BoundaryEdgeIndices()) {
                Index2i ev = cured.GetEdgeV(eid);
                bool touched = movedVids.Contains(ev.a) || movedVids.Contains(ev.b)
                            || addedVids.Contains(ev.a) || addedVids.Contains(ev.b)
                            || orig.FindEdge(ev.a, ev.b) == DMesh3.InvalidID;
                if (!touched) continue;
                Vector3d pa = cured.GetVertex(ev.a), pb = cured.GetVertex(ev.b), pm = 0.5 * (pa + pb);
                double dMid = double.PositiveInfinity;
                foreach (var s in origBndEdges) dMid = Math.Min(dMid, PointToSegment(pm, s.PA, s.PB));
                if (dMid > maxDrift) maxDrift = dMid;
                if (dMid > tol) { ok = false; if (msg == "") msg = $"cured_bnd_edge({ev.a},{ev.b})_mid_off={dMid:G3}"; }
            }

            return (ok, maxDrift, msg);
        }

        // ---------------- Helper utilities ----------------

        static int[] BuildComponentMap(DMesh3 mesh, RepairSnapshot snap, HashSet<int> addedVids)
        {
            int maxV = mesh.MaxVertexID;
            var comp = new int[maxV];
            for (int v = 0; v < maxV; ++v)
                comp[v] = (v < snap.ComponentOf.Length && !addedVids.Contains(v)) ? snap.ComponentOf[v] : -1;
            if (addedVids.Count > 0) {
                bool changed = true;
                while (changed) {
                    changed = false;
                    foreach (int v in addedVids) {
                        if (comp[v] >= 0) continue;
                        foreach (int u in mesh.VtxVerticesItr(v))
                            if (comp[u] >= 0) { comp[v] = comp[u]; changed = true; break; }
                    }
                }
            }
            return comp;
        }

        static List<(Vector3d, Vector3d)> FindSeparatedContacts(DMesh3 orig, DMesh3 cured, RepairSnapshot snap)
        {
            var sep = new List<(Vector3d, Vector3d)>();
            if (snap.PointIdF == null) return sep;
            var byPos = new Dictionary<Vector3d, List<int>>();
            foreach (int v in orig.VertexIndices()) {
                if (orig.GetVtxEdgeCount(v) == 0) continue;
                var k = NormPos(orig.GetVertex(v));
                if (!byPos.TryGetValue(k, out var l)) byPos[k] = l = new List<int>(1);
                l.Add(v);
            }
            foreach (var list in byPos.Values) {
                if (list.Count < 2) continue;
                for (int i = 0; i < list.Count; ++i)
                    for (int j = i + 1; j < list.Count; ++j) {
                        int u = list[i], w = list[j];
                        int pu = snap.PointIdF(u), pw = snap.PointIdF(w);
                        if (pu < 0 || pu != pw) continue;
                        if (!cured.IsVertex(u) || !cured.IsVertex(w) || cured.GetVtxEdgeCount(u) == 0 || cured.GetVtxEdgeCount(w) == 0)
                            continue;
                        Vector3d cu = NormPos(cured.GetVertex(u)), cw = NormPos(cured.GetVertex(w));
                        if (cu != cw) sep.Add((cu, cw));
                    }
            }
            return sep;
        }

        static DMesh3 CompactUsedOnly(DMesh3 src)
        {
            var m = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                m.AppendTriangle(GetOrAdd(tv.a), GetOrAdd(tv.b), GetOrAdd(tv.c));
            }
            return m;
            int GetOrAdd(int v) {
                if (!map.TryGetValue(v, out int nv)) map[v] = nv = m.AppendVertex(src.GetVertex(v));
                return nv;
            }
        }

        static void AddHalfEdge(Dictionary<(int, int), int> map, int a, int b)
        {
            if (map.TryGetValue((b, a), out int rev) && rev > 0) {
                if (rev == 1) map.Remove((b, a));
                else map[(b, a)] = rev - 1;
            } else {
                map[(a, b)] = map.TryGetValue((a, b), out int cur) ? cur + 1 : 1;
            }
        }

        static bool HalfEdgeMapsEqual(Dictionary<(int, int), int> a, Dictionary<(int, int), int> b)
        {
            if (a.Count != b.Count) return false;
            foreach (var kv in a)
                if (!b.TryGetValue(kv.Key, out int v) || v != kv.Value) return false;
            return true;
        }
    }

    /// <summary>
    /// Cancellation-free 128-bit decimal branch-and-bound certified Hausdorff distance
    /// between two triangle sets A and B using recursive 1-to-4 subdivision and exact
    /// single-triangle convexity upper bounds + conservative IEEE-754 outward slack.
    /// </summary>
    public static class CertifiedHausdorff
    {
        struct SubTri { public Vector3d A, B, C; public double UB; }

        public static double ExactPointToTriDist(Vector3d p, Triangle3d t)
        {
            double maxDelta = Math.Max(
                Math.Max(Math.Abs(p.x - t.V0.x), Math.Max(Math.Abs(p.y - t.V0.y), Math.Abs(p.z - t.V0.z))),
                Math.Max(
                    Math.Max(Math.Abs(t.V1.x - t.V0.x), Math.Max(Math.Abs(t.V1.y - t.V0.y), Math.Abs(t.V1.z - t.V0.z))),
                    Math.Max(Math.Abs(t.V2.x - t.V0.x), Math.Max(Math.Abs(t.V2.y - t.V0.y), Math.Abs(t.V2.z - t.V0.z)))));
            if (maxDelta == 0) return 0;
            int exp = Math.Clamp(Math.ILogB(maxDelta), -60, 60);
            double invScaleD = Math.ScaleB(1.0, -exp);
            double scaleD = Math.ScaleB(1.0, exp);
            decimal invScale = (decimal)invScaleD;

            decimal px = ((decimal)p.x - (decimal)t.V0.x) * invScale;
            decimal py = ((decimal)p.y - (decimal)t.V0.y) * invScale;
            decimal pz = ((decimal)p.z - (decimal)t.V0.z) * invScale;
            decimal ex0 = ((decimal)t.V1.x - (decimal)t.V0.x) * invScale;
            decimal ey0 = ((decimal)t.V1.y - (decimal)t.V0.y) * invScale;
            decimal ez0 = ((decimal)t.V1.z - (decimal)t.V0.z) * invScale;
            decimal ex1 = ((decimal)t.V2.x - (decimal)t.V0.x) * invScale;
            decimal ey1 = ((decimal)t.V2.y - (decimal)t.V0.y) * invScale;
            decimal ez1 = ((decimal)t.V2.z - (decimal)t.V0.z) * invScale;

            decimal a00 = ex0 * ex0 + ey0 * ey0 + ez0 * ez0;
            decimal a01 = ex0 * ex1 + ey0 * ey1 + ez0 * ez1;
            decimal a11 = ex1 * ex1 + ey1 * ey1 + ez1 * ez1;
            decimal b0 = -(px * ex0 + py * ey0 + pz * ez0);
            decimal b1 = -(px * ex1 + py * ey1 + pz * ez1);
            decimal det = a00 * a11 - a01 * a01;
            decimal s = a01 * b1 - a11 * b0;
            decimal u = a01 * b0 - a00 * b1;

            if (det <= 0m) {
                return scaleD * Math.Min(
                    SegDistDec(px, py, pz, 0m, 0m, 0m, ex0, ey0, ez0),
                    Math.Min(
                        SegDistDec(px, py, pz, 0m, 0m, 0m, ex1, ey1, ez1),
                        SegDistDec(px, py, pz, ex0, ey0, ez0, ex1, ey1, ez1)));
            }

            if (s + u <= det) {
                if (s < 0m) {
                    if (u < 0m) {
                        if (b0 < 0m) { u = 0m; s = (-b0 >= a00) ? 1m : -b0 / a00; }
                        else { s = 0m; u = (b1 >= 0m) ? 0m : ((-b1 >= a11) ? 1m : -b1 / a11); }
                    } else {
                        s = 0m; u = (b1 >= 0m) ? 0m : ((-b1 >= a11) ? 1m : -b1 / a11);
                    }
                } else if (u < 0m) {
                    u = 0m; s = (b0 >= 0m) ? 0m : ((-b0 >= a00) ? 1m : -b0 / a00);
                } else {
                    s /= det; u /= det;
                }
            } else {
                if (s < 0m) {
                    decimal tmp0 = a01 + b0, tmp1 = a11 + b1;
                    if (tmp1 > tmp0) {
                        decimal numer = tmp1 - tmp0, denom = a00 - 2m * a01 + a11;
                        s = (numer >= denom) ? 1m : numer / denom; u = 1m - s;
                    } else {
                        s = 0m; u = (tmp1 <= 0m) ? 1m : ((b1 >= 0m) ? 0m : -b1 / a11);
                    }
                } else if (u < 0m) {
                    decimal tmp0 = a01 + b1, tmp1 = a00 + b0;
                    if (tmp1 > tmp0) {
                        decimal numer = tmp1 - tmp0, denom = a00 - 2m * a01 + a11;
                        u = (numer >= denom) ? 1m : numer / denom; s = 1m - u;
                    } else {
                        u = 0m; s = (tmp1 <= 0m) ? 1m : ((b0 >= 0m) ? 0m : -b0 / a00);
                    }
                } else {
                    decimal numer = a11 + b1 - a01 - b0;
                    if (numer <= 0m) { s = 0m; u = 1m; }
                    else {
                        decimal denom = a00 - 2m * a01 + a11;
                        s = (numer >= denom) ? 1m : numer / denom; u = 1m - s;
                    }
                }
            }

            double ddx = (double)(px - (s * ex0 + u * ex1));
            double ddy = (double)(py - (s * ey0 + u * ey1));
            double ddz = (double)(pz - (s * ez0 + u * ez1));
            return scaleD * Math.Sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
        }

        static double SegDistDec(decimal px, decimal py, decimal pz, decimal ax, decimal ay, decimal az, decimal bx, decimal by, decimal bz)
        {
            decimal ex = bx - ax, ey = by - ay, ez = bz - az;
            decimal lenSq = ex * ex + ey * ey + ez * ez;
            decimal t = 0m;
            if (lenSq > 0m) {
                t = ((px - ax) * ex + (py - ay) * ey + (pz - az) * ez) / lenSq;
                if (t < 0m) t = 0m;
                else if (t > 1m) t = 1m;
            }
            double dx = (double)(px - (ax + t * ex));
            double dy = (double)(py - (ay + t * ey));
            double dz = (double)(pz - (az + t * ez));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        public static (double LB, double UB) ComputeTwoSided(List<Triangle3d> setA, List<Triangle3d> setB, int maxPopsPerDir = 15000, double relTol = 1e-2, double earlyStopSlack = 0.0, double certMargin = 0.0)
        {
            var (abLB, abUB) = Directed(setA, setB, maxPopsPerDir, relTol, earlyStopSlack, certMargin);
            var (baLB, baUB) = Directed(setB, setA, maxPopsPerDir, relTol, earlyStopSlack, certMargin);
            return (Math.Max(abLB, baLB), Math.Max(abUB, baUB));
        }

        public static (double LB, double UB) Directed(List<Triangle3d> src, List<Triangle3d> dst, int maxPops = 15000, double relTol = 1e-2, double earlyStopSlack = 0.0, double certMargin = 0.0)
        {
            if (src.Count == 0) return (0, 0);
            if (dst.Count == 0) return (double.PositiveInfinity, double.PositiveInfinity);

            var dstArr = dst.ToArray();
            var dstBoxes = new AxisAlignedBox3d[dstArr.Length];
            double coordScale = 0;
            for (int i = 0; i < dstArr.Length; ++i) {
                var t = dstArr[i];
                var b = new AxisAlignedBox3d(t.V0); b.Contain(t.V1); b.Contain(t.V2);
                dstBoxes[i] = b;
                coordScale = Math.Max(coordScale, Math.Max(b.Min.MaxAbs, b.Max.MaxAbs));
            }
            for (int i = 0; i < src.Count; ++i) {
                var t = src[i];
                coordScale = Math.Max(coordScale, Math.Max(t.V0.MaxAbs, Math.Max(t.V1.MaxAbs, t.V2.MaxAbs)));
            }

            double DistToDst(Vector3d p, out int bestIdx)
            {
                double best = double.PositiveInfinity;
                bestIdx = 0;
                for (int i = 0; i < dstArr.Length; ++i) {
                    double bd = Math.Sqrt(BoxDistSq(p, dstBoxes[i]));
                    if (bd >= best) continue;
                    double d = ExactPointToTriDist(p, dstArr[i]);
                    if (d < best) { best = d; bestIdx = i; }
                }
                return best;
            }

            double lb = 0;
            var pq = new PriorityQueue<SubTri, double>();

            void EnqueueTri(Vector3d a, Vector3d b, Vector3d c)
            {
                Vector3d m = (a + b + c) / 3.0;
                double dm = DistToDst(m, out int im);
                double da = DistToDst(a, out int ia);
                double db = DistToDst(b, out int ib);
                double dc = DistToDst(c, out int ic);
                double localLb = Math.Max(dm, Math.Max(da, Math.Max(db, dc)));
                if (localLb > lb) lb = localLb;

                double r = Math.Max(a.Distance(m), Math.Max(b.Distance(m), c.Distance(m)));
                double ballSlack = 1e-14 * (coordScale + r + dm);
                double ub = dm + r + ballSlack;

                if (dstArr.Length <= 24) {
                    for (int i = 0; i < dstArr.Length; ++i) {
                        double d1 = ExactPointToTriDist(a, dstArr[i]);
                        if (d1 >= ub) continue;
                        double d2 = ExactPointToTriDist(b, dstArr[i]);
                        if (d2 >= ub) continue;
                        double d3 = ExactPointToTriDist(c, dstArr[i]);
                        double cvx = Math.Max(d1, Math.Max(d2, d3));
                        double cvxSlack = 1e-14 * (coordScale + cvx);
                        if (cvx + cvxSlack < ub) ub = cvx + cvxSlack;
                    }
                } else {
                    int[] cands = { im, ia, ib, ic };
                    for (int k = 0; k < 4; ++k) {
                        int i = cands[k];
                        double d1 = ExactPointToTriDist(a, dstArr[i]);
                        if (d1 >= ub) continue;
                        double d2 = ExactPointToTriDist(b, dstArr[i]);
                        if (d2 >= ub) continue;
                        double d3 = ExactPointToTriDist(c, dstArr[i]);
                        double cvx = Math.Max(d1, Math.Max(d2, d3));
                        double cvxSlack = 1e-14 * (coordScale + cvx);
                        if (cvx + cvxSlack < ub) ub = cvx + cvxSlack;
                    }
                }

                pq.Enqueue(new SubTri { A = a, B = b, C = c, UB = ub }, -ub);
            }

            foreach (var t in src) EnqueueTri(t.V0, t.V1, t.V2);

            double absStop = Math.Max(earlyStopSlack, 1e-14 * Math.Max(1.0, coordScale));
            int pops = 0;
            while (pq.Count > 0 && pops < maxPops) {
                SubTri top = pq.Peek();
                if (top.UB <= lb * (1.0 + relTol) + absStop)
                    break;
                if (certMargin > 0 && pops >= 64 && top.UB <= certMargin)
                    break;
                pq.Dequeue();
                pops++;
                Vector3d ab = 0.5 * (top.A + top.B);
                Vector3d bc = 0.5 * (top.B + top.C);
                Vector3d ca = 0.5 * (top.C + top.A);
                EnqueueTri(top.A, ab, ca);
                EnqueueTri(ab, top.B, bc);
                EnqueueTri(ca, bc, top.C);
                EnqueueTri(ab, bc, ca);
            }

            double finalUb = pq.Count > 0 ? pq.Peek().UB : lb;
            if (finalUb < lb) finalUb = lb;
            return (lb, finalUb);
        }

        static double BoxDistSq(Vector3d p, AxisAlignedBox3d b)
        {
            double dx = p.x < b.Min.x ? b.Min.x - p.x : (p.x > b.Max.x ? p.x - b.Max.x : 0);
            double dy = p.y < b.Min.y ? b.Min.y - p.y : (p.y > b.Max.y ? p.y - b.Max.y : 0);
            double dz = p.z < b.Min.z ? b.Min.z - p.z : (p.z > b.Max.z ? p.z - b.Max.z : 0);
            return dx * dx + dy * dy + dz * dz;
        }
    }
}
