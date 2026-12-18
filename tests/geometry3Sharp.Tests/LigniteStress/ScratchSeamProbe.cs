using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;
namespace geometry3Sharp.Tests
{
    public class ScratchSeamProbe
    {
        readonly ITestOutputHelper _out;
        public ScratchSeamProbe(ITestOutputHelper o) { _out = o; }

        static bool OnPlane(Vector3d q, (bool xAxis, double v) pl) => (pl.xAxis ? q.x : q.y) == pl.v;

        static bool OnPlanes(Vector3d q, (bool xAxis, double v)[] planes)
        {
            for (int i = 0; i < planes.Length; ++i)
                if (OnPlane(q, planes[i])) return true;
            return false;
        }

        static bool SameSeamPlane(Vector3d a, Vector3d b, (bool xAxis, double v)[] planes)
        {
            for (int i = 0; i < planes.Length; ++i)
                if (OnPlane(a, planes[i]) && OnPlane(b, planes[i])) return true;
            return false;
        }

        // Returns plane index 0..3 if all 3 vertices lie on one seam plane, else -1.
        static int TriSeamPlane(DMesh3 m, int tid, (bool xAxis, double v)[] planes)
        {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
            for (int p = 0; p < planes.Length; ++p)
                if (OnPlane(a, planes[p]) && OnPlane(b, planes[p]) && OnPlane(c, planes[p])) return p;
            return -1;
        }

        static int SharedSeamPlane(Vector3d[] v0, Vector3d[] v1, (bool xAxis, double v)[] planes)
        {
            for (int p = 0; p < planes.Length; ++p)
                if (v0.All(q => OnPlane(q, planes[p])) && v1.All(q => OnPlane(q, planes[p]))) return p;
            return -1;
        }

        // Exact in-plane orientation vs chunk outward normal: +1 outward, -1 inward (turned-over), 0 zero-area.
        // planes order from ExactDigWorld.SeamPlanes: 0: x=x0 (-x), 1: x=x1 (+x), 2: y=y0 (-y), 3: y=y1 (+y).
        static int SeamTriOrientation(DMesh3 m, int tid, (bool xAxis, double v)[] planes, int planeIdx)
        {
            Index3i t = m.GetTriangle(tid);
            Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
            bool xAxis = planes[planeIdx].xAxis;
            var pa = xAxis ? new Vector2d(a.y, a.z) : new Vector2d(a.x, a.z);
            var pb = xAxis ? new Vector2d(b.y, b.z) : new Vector2d(b.x, b.z);
            var pc = xAxis ? new Vector2d(c.y, c.z) : new Vector2d(c.x, c.z);
            int o = ExactPredicates.Orient2d(pa, pb, pc);
            if (o == 0) return 0;
            return (planeIdx == 0 || planeIdx == 3) ? -o : o;
        }

        struct PairInfo
        {
            public int T0, T1;
            public Vector3d[] V0, V1; // sorted 3 vertices
            public int S0, S1;        // seam corner counts (union of 4 planes)
            public int P0, P1;        // single seam plane index (-1 if not all 3 on one plane)
            public int SharedPlane;   // >= 0 iff truly coplanar on one single seam plane (true K-a)
            public bool AllSixOnSeam; // s0 == 3 && s1 == 3 (old union-of-planes K-a bucket)
            public double NormalDot;
            public double OffSeamMinDist, OffSeamMaxDist;
            public int SharedPos;
            public int Orient0, Orient1;
            public double Area0, Area1;
            public string Cause;
        }

        static Vector3d[] SortedVerts(DMesh3 m, int tid)
        {
            Index3i t = m.GetTriangle(tid);
            var arr = new[] { m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c) };
            Array.Sort(arr, (u, v) => u.x != v.x ? u.x.CompareTo(v.x) : u.y != v.y ? u.y.CompareTo(v.y) : u.z.CompareTo(v.z));
            return arr;
        }

        static List<PairInfo> InspectPairs(DMesh3 mesh, (bool xAxis, double v)[] planes, MeshRoundingRepair rr)
        {
            var list = new List<PairInfo>();
            if (rr.Diagnostics == null) return list;
            foreach (var en in rr.Diagnostics.Remaining) {
                if (en.Kind != RepairDiagnostics.DefectKind.Intersection) continue;
                Index3i ta = mesh.GetTriangle(en.T0), tb = mesh.GetTriangle(en.T1);
                var va = new[] { mesh.GetVertex(ta.a), mesh.GetVertex(ta.b), mesh.GetVertex(ta.c) };
                var vb = new[] { mesh.GetVertex(tb.a), mesh.GetVertex(tb.b), mesh.GetVertex(tb.c) };
                int s0 = 0, s1 = 0;
                double offMin = double.MaxValue, offMax = 0.0;
                for (int k = 0; k < 3; ++k) {
                    if (OnPlanes(va[k], planes)) ++s0;
                    else { double d = planes.Min(pl => Math.Abs((pl.xAxis ? va[k].x : va[k].y) - pl.v)); offMin = Math.Min(offMin, d); offMax = Math.Max(offMax, d); }
                    if (OnPlanes(vb[k], planes)) ++s1;
                    else { double d = planes.Min(pl => Math.Abs((pl.xAxis ? vb[k].x : vb[k].y) - pl.v)); offMin = Math.Min(offMin, d); offMax = Math.Max(offMax, d); }
                }
                int shared = 0;
                var usedB = new bool[3];
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (!usedB[j] && va[i] == vb[j]) { usedB[j] = true; ++shared; break; }
                int p0 = TriSeamPlane(mesh, en.T0, planes), p1 = TriSeamPlane(mesh, en.T1, planes);
                var sv0 = SortedVerts(mesh, en.T0); var sv1 = SortedVerts(mesh, en.T1);
                int sp = SharedSeamPlane(sv0, sv1, planes);
                int o0 = (sp >= 0 ? SeamTriOrientation(mesh, en.T0, planes, sp) : (p0 >= 0 ? SeamTriOrientation(mesh, en.T0, planes, p0) : -2));
                int o1 = (sp >= 0 ? SeamTriOrientation(mesh, en.T1, planes, sp) : (p1 >= 0 ? SeamTriOrientation(mesh, en.T1, planes, p1) : -2));
                var na = mesh.GetTriNormal(en.T0); var nb = mesh.GetTriNormal(en.T1);
                list.Add(new PairInfo {
                    T0 = en.T0, T1 = en.T1, V0 = sv0, V1 = sv1,
                    S0 = s0, S1 = s1, P0 = p0, P1 = p1, SharedPlane = sp,
                    AllSixOnSeam = (s0 == 3 && s1 == 3),
                    NormalDot = na.Dot(nb),
                    OffSeamMinDist = offMin == double.MaxValue ? -1 : offMin,
                    OffSeamMaxDist = offMax,
                    SharedPos = shared,
                    Orient0 = o0, Orient1 = o1,
                    Area0 = mesh.GetTriArea(en.T0), Area1 = mesh.GetTriArea(en.T1),
                    Cause = RepairDiagnostics.CauseNames[(int)en.Cause]
                });
            }
            return list;
        }

        static List<PairInfo> FindPairsNoEdits(DMesh3 mesh, (bool xAxis, double v)[] planes)
        {
            if (mesh == null) return new List<PairInfo>();
            var copy = new DMesh3(mesh, false, MeshComponents.None);
            var rr = new MeshRoundingRepair(copy) {
                SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                MaxPasses = 0, CollectDiagnostics = true
            };
            rr.Apply();
            return InspectPairs(copy, planes, rr);
        }

        static bool TriClose(Vector3d[] a, Vector3d[] b, double tol)
        {
            for (int i = 0; i < 3; ++i)
                if (Math.Abs(a[i].x - b[i].x) > tol || Math.Abs(a[i].y - b[i].y) > tol || Math.Abs(a[i].z - b[i].z) > tol) return false;
            return true;
        }

        static bool HasPairMatch(List<PairInfo> stagePairs, PairInfo target, double tol)
        {
            foreach (var p in stagePairs)
                if ((TriClose(p.V0, target.V0, tol) && TriClose(p.V1, target.V1, tol))
                    || (TriClose(p.V0, target.V1, tol) && TriClose(p.V1, target.V0, tol)))
                    return true;
            return false;
        }

        static string ClassifyNonCoplanarExact(DMesh3 m, PairInfo p, (bool xAxis, double v)[] planes, out int nonSeamTriOnPlaneVerts, out int nonSeamTriOtherPlaneVerts, out double nonSeamDistFromPlane)
        {
            nonSeamTriOnPlaneVerts = 0; nonSeamTriOtherPlaneVerts = 0; nonSeamDistFromPlane = 0.0;
            Index3i t0 = m.GetTriangle(p.T0), t1 = m.GetTriangle(p.T1);
            Vector3d[] v0 = { m.GetVertex(t0.a), m.GetVertex(t0.b), m.GetVertex(t0.c) };
            Vector3d[] v1 = { m.GetVertex(t1.a), m.GetVertex(t1.b), m.GetVertex(t1.c) };

            if (p.P0 >= 0 || p.P1 >= 0) {
                bool firstIsSeam = p.P0 >= 0;
                int sp = firstIsSeam ? p.P0 : p.P1;
                int sOrient = firstIsSeam ? p.Orient0 : p.Orient1;
                var vs = firstIsSeam ? v0 : v1;
                var vi = firstIsSeam ? v1 : v0;
                if (sOrient == 0) return "zero_area_seam";
                int pos = 0, neg = 0, zer = 0;
                for (int k = 0; k < 3; ++k) {
                    int s = ExactPredicates.Orient3d(vs[0], vs[1], vs[2], vi[k]);
                    if (s > 0) ++pos; else if (s < 0) ++neg; else ++zer;
                    if (OnPlane(vi[k], planes[sp])) ++nonSeamTriOnPlaneVerts;
                    else {
                        double d = Math.Abs((planes[sp].xAxis ? vi[k].x : vi[k].y) - planes[sp].v);
                        nonSeamDistFromPlane = Math.Max(nonSeamDistFromPlane, d);
                        if (OnPlanes(vi[k], planes)) ++nonSeamTriOtherPlaneVerts;
                    }
                }
                if (pos > 0 && neg > 0) return "proper_crossing_of_seam_plane";
                if (nonSeamTriOnPlaneVerts == 2) return "in_plane_edge";
                if (nonSeamTriOnPlaneVerts == 1) return "in_plane_vertex";
                return $"in_plane_other(on={nonSeamTriOnPlaneVerts},z={zer})";
            }
            int p01 = 0, n01 = 0, p10 = 0, n10 = 0;
            for (int k = 0; k < 3; ++k) {
                int s = ExactPredicates.Orient3d(v0[0], v0[1], v0[2], v1[k]);
                if (s > 0) ++p01; else if (s < 0) ++n01;
                int s2 = ExactPredicates.Orient3d(v1[0], v1[1], v1[2], v0[k]);
                if (s2 > 0) ++p10; else if (s2 < 0) ++n10;
            }
            if ((p01 > 0 && n01 > 0) || (p10 > 0 && n10 > 0)) return "both_non_seam_proper_crossing";
            return "both_non_seam_touch_only";
        }

        static (bool anyChanged, bool vertsChanged, bool areaChanged, double maxAreaDiffM2) CompareSeamFaces(
            DMesh3 after, (List<(double, double)> verts, double area2)[] beforeFaces, (bool xAxis, double v)[] planes)
        {
            bool vertsCh = false, areaCh = false;
            double maxDiff = 0.0;
            for (int i = 0; i < planes.Length; ++i) {
                var f = ExactDigWorld.SeamFace(after, planes[i].xAxis, planes[i].v);
                double diff = Math.Abs(f.area2 - beforeFaces[i].area2);
                maxDiff = Math.Max(maxDiff, 0.5 * diff);
                if (!(f.area2 == beforeFaces[i].area2 || diff <= 1e-12 * Math.Max(1.0, beforeFaces[i].area2))) areaCh = true;
                if (!(f.verts.Count == beforeFaces[i].verts.Count && f.verts.SequenceEqual(beforeFaces[i].verts))) vertsCh = true;
            }
            return (vertsCh || areaCh, vertsCh, areaCh, maxDiff);
        }

        static string RunNoUnifyCounterfactual(ExactDigWorld.DiagChunkTrace dt, out int remInt, out int kaSame, out int kbCorner, out int kbOff)
        {
            remInt = kaSame = kbCorner = kbOff = 0;
            var m = new DMesh3(dt.AfterBool, false, MeshComponents.None);
            var pl = dt.Planes;
            Func<Vector3d, bool> onSeam = q => OnPlanes(q, pl);
            ExactDigWorld.DropEmptyShells(m, onSeam);
            ExactDigWorld.SnapNearSeam(m, onSeam);
            bool OnSeamId(int v) => onSeam(m.GetVertex(v));
            var before = new DMesh3(m, false, MeshComponents.None);
            double foldBefore = ExactDigWorld.OverhangArea(m, dt.ZBottom);
            var faces = new (List<(double, double)> verts, double area2)[pl.Length];
            for (int i = 0; i < pl.Length; ++i) faces[i] = ExactDigWorld.SeamFace(m, pl[i].xAxis, pl[i].v);

            // Stage 1
            var r = new MeshRoundingRepair(m) {
                SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                FixedVertexF = OnSeamId, LockedEdgeF = (a, b) => OnSeamId(a) && OnSeamId(b),
                AllowZeroAreaLockedFlips = true, AllowZeroVolumePocketRemoval = true, RejectFoldingEdits = true,
                CollectDiagnostics = true
            };
            r.Apply();
            bool keep = r.RemainingIntersections == 0 && !r.ScaleNotFinite && !r.OutsideRange
                && ExactDigWorld.OverhangArea(m, dt.ZBottom) <= foldBefore + ExactDigWorld.OverhangToleranceM2
                && (MeshRobustRepair.FindDefects(m, false) & ~MeshRobustRepair.Defects.DegenerateTriangles) == MeshRobustRepair.Defects.None
                && !CompareSeamFaces(m, faces, pl).anyChanged;
            string stage = "stage1";
            if (!keep) {
                m.Copy(before, false, false, false);
                r = new MeshRoundingRepair(m) {
                    SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                    FixedVertexF = OnSeamId, LockedEdgeF = (a, b) => OnSeamId(a) || OnSeamId(b),
                    AllowZeroAreaLockedFlips = true, AllowZeroVolumePocketRemoval = true, RejectFoldingEdits = true,
                    CollectDiagnostics = true
                };
                r.Apply();
                stage = "stage2_deg";
                if (CompareSeamFaces(m, faces, pl).anyChanged) {
                    m.Copy(before, false, false, false);
                    r = new MeshRoundingRepair(m) {
                        SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                        FixedVertexF = OnSeamId, LockedEdgeF = (a, b) => OnSeamId(a) || OnSeamId(b),
                        RejectFoldingEdits = true, CollectDiagnostics = true
                    };
                    r.Apply();
                    stage = "stage2_plain";
                }
            }
            remInt = r.RemainingIntersections;
            if (remInt > 0) {
                var pairs = InspectPairs(m, pl, r);
                foreach (var p in pairs) {
                    if (p.SharedPlane >= 0) ++kaSame;
                    else if (p.AllSixOnSeam) ++kbCorner;
                    else ++kbOff;
                }
            }
            return stage;
        }

        [Fact]
        public void TracesAF()
        {
            // 0. Sanity-verify SeamTriOrientation sign convention on a pristine chunk.
            {
                var wSanity = LigniteCutFuzzTests.World();
                var m0 = wSanity.Store.EnsureExactWorld().ChunkMesh(25, 25);
                var pl0 = new[] { (true, 25 * 16 + 0.5), (true, 26 * 16 + 0.5), (false, 25 * 16 + 0.5), (false, 26 * 16 + 0.5) };
                int prOut = 0, prIn = 0, prZero = 0;
                foreach (int tid in m0.TriangleIndices()) {
                    int p = TriSeamPlane(m0, tid, pl0);
                    if (p < 0) continue;
                    int o = SeamTriOrientation(m0, tid, pl0, p);
                    if (o > 0) ++prOut; else if (o < 0) ++prIn; else ++prZero;
                }
                _out.WriteLine($"SANITY pristine chunk seam tris: outward={prOut} inward={prIn} zero={prZero}");
                Assert.True(prOut > 0 && prIn == 0 && prZero == 0);
            }

            void Inc(Dictionary<string, int> d, string k) => d[k] = d.TryGetValue(k, out int v) ? v + 1 : 1;

            var seeds = new ulong[] { 20261001, 20261002, 20261003, 20261217, 20261218, 20261219 };
            int cntExact = 0, cntRefused = 0, cntSeamMis = 0, cntCross = 0;

            // Clean-cut snap analysis accumulators (Follow-up item 3)
            int cleanSnapCuts = 0, cleanSnapChunks = 0, cleanSnapMovesTot = 0;
            int cleanMoveHadEdge = 0, cleanMoveNoEdge = 0;
            int cleanMergeOk = 0, cleanMergeRefused = 0, cleanUnconnected = 0;
            int cleanChunksWithRefused = 0, cleanChunksWithUnconnected = 0;
            int cleanChunksWithS3aPairs = 0, cleanChunksWithS3bPairs = 0;
            int cleanS3aPairsTot = 0, cleanS3aKaSame = 0, cleanS3aKbCorner = 0, cleanS3aKbOff = 0;
            int cleanS3bPairsTot = 0, cleanS3bKaSame = 0, cleanS3bKbCorner = 0, cleanS3bKbOff = 0;
            int cleanS3bClearedStage1 = 0, cleanS3bClearedStage2Deg = 0, cleanS3bClearedStage2Plain = 0;
            int cleanChunksSeamAreaChangedBySnap = 0;
            int cleanSnapTargetInBool = 0, cleanSnapTargetUnifyOnly = 0;
            var cleanSnapDist = new List<double>();
            var failSnapDist = new List<double>();

            // Failing-cut snap accumulators
            int failChunksWithRefused = 0, failChunksWithUnconnected = 0;
            int failMoveHadEdge = 0, failMoveNoEdge = 0;
            int failMergeOk = 0, failMergeRefused = 0, failUnconnected = 0;
            int failChunksSeamAreaChangedBySnap = 0;

            // Clean S3b>0 detailed comparison vs 17 failing chunks
            int cleanS3bKaOutIn = 0, cleanS3bKaZeroArea = 0, cleanS3bKaOutOut = 0, cleanS3bKaInIn = 0;
            var cleanS3bInwardAreas = new List<double>();
            int cleanS3bInS2Pairs = 0, cleanS3bBornInS3a = 0, cleanS3bBornInS1 = 0, cleanS3bBornInS0 = 0;
            int cleanS3bStage1Pockets = 0, cleanS3bStage1Moves = 0, cleanS3bStage1Collapses = 0, cleanS3bStage1Flips = 0;
            int failStage1Pockets = 0, failStage1Moves = 0, failStage1Collapses = 0, failStage1Flips = 0;
            var failStage1Causes = new Dictionary<string, int>();
            int cleanS3bPairsBothTrisAllSeam = 0, cleanS3bPairsWithOffSeamCorner = 0;
            int cleanS3bHasNoEdgeSnap = 0;
            int cleanS3bStage1SeamFaceChanged = 0;

            // All-cut Trace (c) stats
            var allCutC = new List<(ulong seed, int idx, string cat, int tw, int ln, int spEx, int spNr, int near, int mrg, int refEdg, int unconn)>();

            // 15 crossing-pair fall-back accumulators
            int totalFailChunks = 0, pinnedMatchedChunks = 0;
            int f_stage2DegChunks = 0, f_stage2PlainChunks = 0;
            int f_kaSame = 0, f_kbCorner = 0, f_kbOff = 0;
            int f_cutsKaSameOnly = 0, f_cutsNonCoplanarOnly = 0, f_cutsMixedStrict = 0;

            // Trace (a) stage counts
            var stageNames = new[] { "S0_bool", "S1_unify", "S2_dropEmpty", "S3a_snapOnly", "S3b_afterMerge", "S5_final" };
            var stageTot = stageNames.ToDictionary(s => s, _ => 0);
            var stageKaSame = stageNames.ToDictionary(s => s, _ => 0);
            var stageKbCorner = stageNames.ToDictionary(s => s, _ => 0);
            var stageKbOff = stageNames.ToDictionary(s => s, _ => 0);
            var bornExactStrictKa = new Dictionary<string, int>();
            var bornExactCorner = new Dictionary<string, int>();
            var bornExactOffKb = new Dictionary<string, int>();

            // Trace (b) strict coplanar orientation
            var bOrient = new Dictionary<string, int>();

            // Follow-up (1a): Exact Orient3d on the 30 corner pairs & 26 off-seam pairs
            var dCornerClass = new Dictionary<string, int>();
            var dCornerSeamOrient = new Dictionary<string, int>();
            var dCornerShared = new Dictionary<int, int>();
            var dCornerOriginInS2 = new Dictionary<string, int>();
            int cornerPairsWithCrossPlaneChord = 0;
            int cornerCrossPlaneChordEdges = 0, cornerSamePlaneEdges = 0;
            var dCornerDistFromPlane = new List<double>();
            var dOffClass = new Dictionary<string, int>();
            var dOffSeamOrient = new Dictionary<string, int>();
            var dOffShared = new Dictionary<int, int>();

            // Follow-up (1b): Stage-1 SameSeamPlane lock test + full Trace (e) validity
            var eModes = new[] { "locked", "stage1_union", "stage1_sameplane", "fixed_only", "locks_only", "unlocked" };
            var eCleared = eModes.ToDictionary(m => m, _ => 0);
            var eZeroDeg = eModes.ToDictionary(m => m, _ => 0);
            var eOverhangOk = eModes.ToDictionary(m => m, _ => 0);
            var eDefectsOk = eModes.ToDictionary(m => m, _ => 0);
            var eSeamIntactBefore = eModes.ToDictionary(m => m, _ => 0);
            var eSeamIntactPreSnap = eModes.ToDictionary(m => m, _ => 0);
            var eFullValidBefore = eModes.ToDictionary(m => m, _ => 0);
            var eFullValidPreSnap = eModes.ToDictionary(m => m, _ => 0);
            var eRemIntSum = eModes.ToDictionary(m => m, _ => 0);
            var eRemKaSame = eModes.ToDictionary(m => m, _ => 0);
            var eRemKbCorner = eModes.ToDictionary(m => m, _ => 0);
            var eRemKbOff = eModes.ToDictionary(m => m, _ => 0);
            var eCutCleared = eModes.ToDictionary(m => m, _ => 0);

            // Follow-up (2): Target provenance (UnifySeams vs S0_bool) + No-Unify counterfactual
            int allFailMoves = 0, allFailTargetInBool = 0, allFailTargetUnifyOnly = 0;
            int allFailTargetUnifyTwinOnly = 0, allFailTargetUnifyLineOnly = 0, allFailTargetUnifySplitOnly = 0;
            int allFailTargetBoolAndUnify = 0;
            int pairCausalMoves = 0, pairCausalInBool = 0, pairCausalUnifyOnly = 0;
            int pairCausalUnifyTwinOnly = 0, pairCausalUnifyLineOnly = 0, pairCausalUnifySplitOnly = 0;
            int pairHasAnyUnifyOnlyTarget = 0, pairOnlyBoolTargets = 0, pairNoSnapMoveFound = 0;
            int noUnifyChunksStillFail = 0, noUnifyCutsStillFail = 0, noUnifyPairsTot = 0, noUnifyKaSame = 0, noUnifyKbCorner = 0, noUnifyKbOff = 0;

            try {
                foreach (ulong seed in seeds) {
                    var w = LigniteCutFuzzTests.World();
                    int idx = -1;
                    foreach (var c in LigniteCutFuzz.Sequence(CutClass.Seam, seed, 24, w)) {
                        ++idx;
                        var bag = new List<ExactDigWorld.DiagChunkTrace>();
                        ExactDigWorld.DiagCollector = bag;
                        var verdict = LigniteCutOracle.Run(w.Store, w.FA.Apply(c));
                        ExactDigWorld.DiagCollector = null;
                        var r = verdict.Record;
                        string cat = r == null ? "norecord"
                            : r.Refused ? "refused"
                            : !r.FellBack ? "exact"
                            : r.Reason.StartsWith("seam mismatch") ? "seam-mismatch"
                            : r.Reason.Contains("crossing pairs") ? "crossing-pairs"
                            : "other";
                        if (cat == "exact") ++cntExact;
                        else if (cat == "refused") ++cntRefused;
                        else if (cat == "seam-mismatch") ++cntSeamMis;
                        else if (cat == "crossing-pairs") ++cntCross;

                        allCutC.Add((seed, idx, cat,
                            bag.Sum(d => d.UnifyTwinSnaps),
                            bag.Sum(d => d.UnifyLineSnaps),
                            bag.Sum(d => d.UnifySplitsExact),
                            bag.Sum(d => d.UnifySplitsNear),
                            bag.Sum(d => d.SnapNearMoved),
                            bag.Sum(d => d.MergeCoincCollapses),
                            bag.Sum(d => d.MergeCoincRefusedEdges),
                            bag.Sum(d => d.CoincUnconnectedPairs)));

                        // ---- Follow-up (3): Inspect clean exact cuts with SnapNearSeam > 0 ----
                        if (cat == "exact") {
                            bool anySnap = false;
                            foreach (var dt in bag) {
                                if (dt.SnapNearMoved <= 0) continue;
                                anySnap = true;
                                ++cleanSnapChunks;
                                cleanSnapMovesTot += dt.SnapNearMoved;
                                cleanMergeOk += dt.MergeCoincCollapses;
                                cleanMergeRefused += dt.MergeCoincRefusedEdges;
                                cleanUnconnected += dt.CoincUnconnectedPairs;
                                if (dt.MergeCoincRefusedEdges > 0) ++cleanChunksWithRefused;
                                if (dt.CoincUnconnectedPairs > 0) ++cleanChunksWithUnconnected;
                                if (dt.SnapMoves != null) {
                                    foreach (var sm in dt.SnapMoves) {
                                        if (sm.HadDirectEdgeToTarget) ++cleanMoveHadEdge; else ++cleanMoveNoEdge;
                                        if (sm.TargetInBoolSeam) ++cleanSnapTargetInBool; else ++cleanSnapTargetUnifyOnly;
                                        cleanSnapDist.Add(sm.OldPos.Distance(sm.NewPos));
                                    }
                                }
                                var pl = dt.Planes;
                                var preFaces = new (List<(double, double)> verts, double area2)[pl.Length];
                                for (int i = 0; i < pl.Length; ++i) preFaces[i] = ExactDigWorld.SeamFace(dt.AfterDropEmpty, pl[i].xAxis, pl[i].v);
                                if (CompareSeamFaces(dt.AfterMergeCoinc, preFaces, pl).areaChanged) ++cleanChunksSeamAreaChangedBySnap;

                                var s3a = FindPairsNoEdits(dt.AfterSnapOnly, pl);
                                var s3b = FindPairsNoEdits(dt.AfterMergeCoinc, pl);
                                if (s3a.Count > 0) {
                                    ++cleanChunksWithS3aPairs;
                                    cleanS3aPairsTot += s3a.Count;
                                    foreach (var p in s3a) {
                                        if (p.SharedPlane >= 0) ++cleanS3aKaSame;
                                        else if (p.AllSixOnSeam) ++cleanS3aKbCorner;
                                        else ++cleanS3aKbOff;
                                    }
                                }
                                if (s3b.Count > 0) {
                                    ++cleanChunksWithS3bPairs;
                                    cleanS3bPairsTot += s3b.Count;
                                    var cs0 = FindPairsNoEdits(dt.AfterBool, pl);
                                    var cs1 = FindPairsNoEdits(dt.AfterUnify, pl);
                                    var cs2 = FindPairsNoEdits(dt.AfterDropEmpty, pl);
                                    cleanS3bInS2Pairs += cs2.Count;
                                    if (dt.SnapMoves != null && dt.SnapMoves.Any(x => !x.HadDirectEdgeToTarget)) ++cleanS3bHasNoEdgeSnap;
                                    foreach (var p in s3b) {
                                        if (HasPairMatch(cs0, p, 0.0)) ++cleanS3bBornInS0;
                                        else if (HasPairMatch(cs1, p, 0.0)) ++cleanS3bBornInS1;
                                        else ++cleanS3bBornInS3a;
                                        if (p.AllSixOnSeam) ++cleanS3bPairsBothTrisAllSeam; else ++cleanS3bPairsWithOffSeamCorner;
                                        if (p.SharedPlane >= 0) {
                                            ++cleanS3bKaSame;
                                            if (p.Orient0 == 0 || p.Orient1 == 0) ++cleanS3bKaZeroArea;
                                            else if ((p.Orient0 > 0 && p.Orient1 < 0) || (p.Orient0 < 0 && p.Orient1 > 0)) {
                                                ++cleanS3bKaOutIn;
                                                cleanS3bInwardAreas.Add(p.Orient0 < 0 ? p.Area0 : p.Area1);
                                            } else if (p.Orient0 > 0 && p.Orient1 > 0) ++cleanS3bKaOutOut;
                                            else ++cleanS3bKaInIn;
                                        }
                                        else if (p.AllSixOnSeam) ++cleanS3bKbCorner;
                                        else ++cleanS3bKbOff;
                                    }
                                    // Replay stage 1 on clean chunk to see which repair ops cleared its S3b pairs
                                    var cmc = new DMesh3(dt.AfterMergeCoinc, false, MeshComponents.None);
                                    var rmc = new MeshRoundingRepair(cmc) {
                                        SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                                        FixedVertexF = v => OnPlanes(cmc.GetVertex(v), pl),
                                        LockedEdgeF = (a, b) => OnPlanes(cmc.GetVertex(a), pl) && OnPlanes(cmc.GetVertex(b), pl),
                                        AllowZeroAreaLockedFlips = true, AllowZeroVolumePocketRemoval = true, RejectFoldingEdits = true
                                    };
                                    rmc.Apply();
                                    cleanS3bStage1Collapses += rmc.Collapses; cleanS3bStage1Flips += rmc.Flips; cleanS3bStage1Moves += rmc.Moves;
                                    cleanS3bStage1Pockets += rmc.Zips;
                                    if (CompareSeamFaces(cmc, preFaces, pl).anyChanged) ++cleanS3bStage1SeamFaceChanged;
                                    if (dt.FinalStage == "stage1") ++cleanS3bClearedStage1;
                                    else if (dt.FinalStage == "stage2_deg") ++cleanS3bClearedStage2Deg;
                                    else ++cleanS3bClearedStage2Plain;
                                }
                            }
                            if (anySnap) ++cleanSnapCuts;
                        }

                        // ---- Traces (a)-(f) & Follow-up (1)-(3) on the 15 crossing-pair fall-backs ----
                        if (cat == "crossing-pairs") {
                            var fails = bag.Where(d => d.FinalRemInt > 0).OrderBy(d => d.IsExtra).ThenBy(d => d.Cx).ThenBy(d => d.Cy).ToList();
                            int cutKaSame = 0, cutNonCoplanar = 0;
                            var cutModeAllCleared = eModes.ToDictionary(m => m, _ => true);
                            bool cutNoUnifyStillFail = false;

                            foreach (var dt in fails) {
                                ++totalFailChunks;
                                if (dt.FinalStage == "stage2_deg") ++f_stage2DegChunks; else ++f_stage2PlainChunks;
                                bool pinDeg = (dt.FinalStage == "stage2_deg");
                                var before = dt.AfterMergeCoinc;
                                var pl = dt.Planes;
                                bool OnSeamId(DMesh3 m, int v) => OnPlanes(m.GetVertex(v), pl);

                                failMergeOk += dt.MergeCoincCollapses;
                                failMergeRefused += dt.MergeCoincRefusedEdges;
                                failUnconnected += dt.CoincUnconnectedPairs;
                                if (dt.MergeCoincRefusedEdges > 0) ++failChunksWithRefused;
                                if (dt.CoincUnconnectedPairs > 0) ++failChunksWithUnconnected;

                                var snapByVid = new Dictionary<int, ExactDigWorld.SnapMoveRecord>();
                                if (dt.SnapMoves != null) {
                                    foreach (var sm in dt.SnapMoves) {
                                        snapByVid[sm.Vid] = sm;
                                        ++allFailMoves;
                                        if (sm.HadDirectEdgeToTarget) ++failMoveHadEdge; else ++failMoveNoEdge;
                                        failSnapDist.Add(sm.OldPos.Distance(sm.NewPos));
                                        if (sm.TargetInBoolSeam) {
                                            ++allFailTargetInBool;
                                            if (sm.TargetWrittenByUnifyTwin || sm.TargetWrittenByUnifyLine || sm.TargetWrittenByUnifySplit) ++allFailTargetBoolAndUnify;
                                        } else {
                                            ++allFailTargetUnifyOnly;
                                            if (sm.TargetWrittenByUnifyTwin) ++allFailTargetUnifyTwinOnly;
                                            if (sm.TargetWrittenByUnifyLine) ++allFailTargetUnifyLineOnly;
                                            if (sm.TargetWrittenByUnifySplit) ++allFailTargetUnifySplitOnly;
                                        }
                                    }
                                }

                                var preSnapFaces = new (List<(double, double)> verts, double area2)[pl.Length];
                                for (int i = 0; i < pl.Length; ++i) preSnapFaces[i] = ExactDigWorld.SeamFace(dt.AfterDropEmpty, pl[i].xAxis, pl[i].v);
                                var beforeFaces = new (List<(double, double)> verts, double area2)[pl.Length];
                                for (int i = 0; i < pl.Length; ++i) beforeFaces[i] = ExactDigWorld.SeamFace(before, pl[i].xAxis, pl[i].v);
                                bool snapChangedArea = CompareSeamFaces(before, preSnapFaces, pl).areaChanged;
                                if (snapChangedArea) ++failChunksSeamAreaChangedBySnap;

                                // Pinned replay
                                var lk = new DMesh3(before, false, MeshComponents.None);
                                var lr = new MeshRoundingRepair(lk) {
                                    SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                                    FixedVertexF = v => OnSeamId(lk, v),
                                    LockedEdgeF = (a, b) => OnSeamId(lk, a) || OnSeamId(lk, b),
                                    AllowZeroAreaLockedFlips = pinDeg, AllowZeroVolumePocketRemoval = pinDeg,
                                    RejectFoldingEdits = true, CollectDiagnostics = true
                                };
                                lr.Apply();
                                Assert.Equal(dt.FinalRemInt, lr.RemainingIntersections);
                                ++pinnedMatchedChunks;

                                var s0 = FindPairsNoEdits(dt.AfterBool, pl);
                                var s1 = FindPairsNoEdits(dt.AfterUnify, pl);
                                var s2 = FindPairsNoEdits(dt.AfterDropEmpty, pl);
                                var s3a = FindPairsNoEdits(dt.AfterSnapOnly, pl);
                                var s3b = FindPairsNoEdits(dt.AfterMergeCoinc, pl);
                                var s5 = InspectPairs(lk, pl, lr);
                                Assert.Equal(dt.RepairInitialInt, s3b.Count);

                                var stages = new (string name, List<PairInfo> list)[] {
                                    ("S0_bool", s0), ("S1_unify", s1), ("S2_dropEmpty", s2),
                                    ("S3a_snapOnly", s3a), ("S3b_afterMerge", s3b), ("S5_final", s5)
                                };
                                foreach (var st in stages) {
                                    stageTot[st.name] += st.list.Count;
                                    stageKaSame[st.name] += st.list.Count(x => x.SharedPlane >= 0);
                                    stageKbCorner[st.name] += st.list.Count(x => x.SharedPlane < 0 && x.AllSixOnSeam);
                                    stageKbOff[st.name] += st.list.Count(x => !x.AllSixOnSeam);
                                }

                                foreach (var p in s5) {
                                    string bEx = "S5_repair";
                                    foreach (var st in stages.Take(5))
                                        if (bEx == "S5_repair" && HasPairMatch(st.list, p, 0.0)) bEx = st.name;

                                    // Match p back to s3a to find exact snapped vertices (IDs match S2_dropEmpty -> S3a_snapOnly)
                                    var causalMoves = new List<ExactDigWorld.SnapMoveRecord>();
                                    PairInfo? s3aMatch = null;
                                    foreach (var sp in s3a) {
                                        if ((TriClose(sp.V0, p.V0, 0.0) && TriClose(sp.V1, p.V1, 0.0))
                                            || (TriClose(sp.V0, p.V1, 0.0) && TriClose(sp.V1, p.V0, 0.0))) {
                                            s3aMatch = sp;
                                            foreach (int tid in new[] { sp.T0, sp.T1 }) {
                                                if (!dt.AfterSnapOnly.IsTriangle(tid)) continue;
                                                var tv = dt.AfterSnapOnly.GetTriangle(tid);
                                                foreach (int vid in new[] { tv.a, tv.b, tv.c })
                                                    if (snapByVid.TryGetValue(vid, out var sm)) causalMoves.Add(sm);
                                            }
                                            break;
                                        }
                                    }
                                    if (causalMoves.Count == 0) ++pairNoSnapMoveFound;
                                    else {
                                        bool anyUnifyOnly = false;
                                        foreach (var sm in causalMoves) {
                                            ++pairCausalMoves;
                                            if (sm.TargetInBoolSeam) ++pairCausalInBool;
                                            else {
                                                anyUnifyOnly = true;
                                                ++pairCausalUnifyOnly;
                                                if (sm.TargetWrittenByUnifyTwin) ++pairCausalUnifyTwinOnly;
                                                if (sm.TargetWrittenByUnifyLine) ++pairCausalUnifyLineOnly;
                                                if (sm.TargetWrittenByUnifySplit) ++pairCausalUnifySplitOnly;
                                            }
                                        }
                                        if (anyUnifyOnly) ++pairHasAnyUnifyOnlyTarget; else ++pairOnlyBoolTargets;
                                    }

                                    if (p.SharedPlane >= 0) {
                                        ++f_kaSame; ++cutKaSame;
                                        Inc(bornExactStrictKa, bEx);
                                        string bKey = (p.Orient0 == 0 || p.Orient1 == 0) ? "has_zero_area"
                                            : ((p.Orient0 > 0 && p.Orient1 < 0) || (p.Orient0 < 0 && p.Orient1 > 0)) ? "outward+inward"
                                            : (p.Orient0 > 0 && p.Orient1 > 0) ? "outward+outward" : "inward+inward";
                                        Inc(bOrient, bKey);
                                    } else if (p.AllSixOnSeam) {
                                        ++f_kbCorner; ++cutNonCoplanar;
                                        Inc(bornExactCorner, bEx);
                                        // Follow-up (1a): Exact Orient3d on the 30 corner pairs!
                                        string dc = ClassifyNonCoplanarExact(lk, p, pl, out int onSp, out int onOther, out double distFromSp);
                                        Inc(dCornerClass, $"{dc}(onSp={onSp},onAdj={onOther})");
                                        dCornerDistFromPlane.Add(distFromSp);
                                        string so = p.P0 >= 0 ? (p.Orient0 > 0 ? "outward" : p.Orient0 < 0 ? "inward" : "zero")
                                                  : p.P1 >= 0 ? (p.Orient1 > 0 ? "outward" : p.Orient1 < 0 ? "inward" : "zero")
                                                  : "neither_seam";
                                        Inc(dCornerSeamOrient, so);
                                        dCornerShared[p.SharedPos] = dCornerShared.TryGetValue(p.SharedPos, out int sv) ? sv + 1 : 1;

                                        // Count cross-plane corner chords on the corner-spanning triangle
                                        int cornerTid = p.P0 < 0 ? p.T0 : p.T1;
                                        int seamPlaneIdx = p.P0 >= 0 ? p.P0 : p.P1;
                                        Index3i ct = lk.GetTriangle(cornerTid);
                                        Vector3d[] cv = { lk.GetVertex(ct.a), lk.GetVertex(ct.b), lk.GetVertex(ct.c) };
                                        bool hasChord = false;
                                        for (int e = 0; e < 3; ++e) {
                                            Vector3d ea = cv[e], eb = cv[(e + 1) % 3];
                                            if (OnPlanes(ea, pl) && OnPlanes(eb, pl)) {
                                                if (!SameSeamPlane(ea, eb, pl)) { hasChord = true; ++cornerCrossPlaneChordEdges; }
                                                else ++cornerSamePlaneEdges;
                                            }
                                        }
                                        if (hasChord) ++cornerPairsWithCrossPlaneChord;

                                        // Inspect T_corner in S2_dropEmpty (before SnapNearSeam) to see which plane each moved vertex snapped onto!
                                        if (s3aMatch.HasValue && dt.AfterDropEmpty != null) {
                                            var sm = s3aMatch.Value;
                                            int s3aCornerTid = (TriSeamPlane(dt.AfterSnapOnly, sm.T0, pl) < 0) ? sm.T0 : sm.T1;
                                            int s3aSeamPlane = (TriSeamPlane(dt.AfterSnapOnly, sm.T0, pl) >= 0) ? TriSeamPlane(dt.AfterSnapOnly, sm.T0, pl) : TriSeamPlane(dt.AfterSnapOnly, sm.T1, pl);
                                            if (dt.AfterDropEmpty.IsTriangle(s3aCornerTid) && s3aSeamPlane >= 0) {
                                                var tv = dt.AfterDropEmpty.GetTriangle(s3aCornerTid);
                                                int preOnSp = 0, preOnAdj = 0, preOff = 0, snappedToSp = 0, snappedToAdj = 0;
                                                foreach (int vid in new[] { tv.a, tv.b, tv.c }) {
                                                    var q0 = dt.AfterDropEmpty.GetVertex(vid);
                                                    var q1 = dt.AfterSnapOnly.GetVertex(vid);
                                                    if (OnPlane(q0, pl[s3aSeamPlane])) ++preOnSp;
                                                    else if (OnPlanes(q0, pl)) ++preOnAdj;
                                                    else {
                                                        ++preOff;
                                                        if (OnPlane(q1, pl[s3aSeamPlane])) ++snappedToSp;
                                                        else if (OnPlanes(q1, pl)) ++snappedToAdj;
                                                    }
                                                }
                                                Inc(dCornerOriginInS2, $"pre(sp={preOnSp},adj={preOnAdj},off={preOff})->snap(toSp={snappedToSp},toAdj={snappedToAdj})");
                                            }
                                        }
                                    } else {
                                        ++f_kbOff; ++cutNonCoplanar;
                                        Inc(bornExactOffKb, bEx);
                                        string dc = ClassifyNonCoplanarExact(lk, p, pl, out _, out _, out _);
                                        Inc(dOffClass, dc);
                                        string so = p.P0 >= 0 ? (p.Orient0 > 0 ? "outward" : p.Orient0 < 0 ? "inward" : "zero")
                                                  : p.P1 >= 0 ? (p.Orient1 > 0 ? "outward" : p.Orient1 < 0 ? "inward" : "zero")
                                                  : "neither_seam";
                                        Inc(dOffSeamOrient, so);
                                        dOffShared[p.SharedPos] = dOffShared.TryGetValue(p.SharedPos, out int sv) ? sv + 1 : 1;
                                    }
                                }

                                // Follow-up (2): No-UnifySeams counterfactual on copy of S0_bool
                                string nuStage = RunNoUnifyCounterfactual(dt, out int nuRem, out int nuKa, out int nuCo, out int nuOff);
                                if (nuRem > 0) {
                                    ++noUnifyChunksStillFail;
                                    cutNoUnifyStillFail = true;
                                    noUnifyPairsTot += nuRem; noUnifyKaSame += nuKa; noUnifyKbCorner += nuCo; noUnifyKbOff += nuOff;
                                }
                                // Log every chunk where No-Unify differs from real run (to explain the 5 chunks!)
                                if (nuRem != dt.FinalRemInt) {
                                    // Also check S3a pairs on S0_bool without UnifySeams, and whether SnapNearSeam chose a DIFFERENT target vertex/pos without UnifySeams!
                                    var mNu = new DMesh3(dt.AfterBool, false, MeshComponents.None);
                                    ExactDigWorld.DropEmptyShells(mNu, q => OnPlanes(q, pl));
                                    var nuPrePos = new Dictionary<int, Vector3d>();
                                    foreach (int vid in mNu.VertexIndices()) nuPrePos[vid] = mNu.GetVertex(vid);
                                    int nuNear = ExactDigWorld.SnapNearSeam(mNu, q => OnPlanes(q, pl));
                                    int sameTarget = 0, diffTarget = 0;
                                    if (dt.SnapMoves != null)
                                        foreach (var sm in dt.SnapMoves) {
                                            if (mNu.IsVertex(sm.Vid)) {
                                                if (mNu.GetVertex(sm.Vid) == sm.NewPos) ++sameTarget; else ++diffTarget;
                                            }
                                        }
                                    // Also check if UnifySeams moved any seam vertex of AfterBool onto a different position
                                    int unifyMovedVerts = 0;
                                    foreach (int vid in dt.AfterBool.VertexIndices())
                                        if (dt.AfterUnify.IsVertex(vid) && dt.AfterBool.GetVertex(vid) != dt.AfterUnify.GetVertex(vid)) ++unifyMovedVerts;
                                    var nuS3b = FindPairsNoEdits(mNu, pl);
                                    _out.WriteLine($"  NO_UNIFY_DIFF seed={seed} idx={idx} chunk=({dt.Cx},{dt.Cy}) real(stage={dt.FinalStage} rem={dt.FinalRemInt} s3b={s3b.Count} tw={dt.UnifyTwinSnaps} ln={dt.UnifyLineSnaps} spEx={dt.UnifySplitsExact} near={dt.SnapNearMoved}) vs noUnify(stage={nuStage} rem={nuRem} s3b={nuS3b.Count} near={nuNear}) | unifyMovedVerts={unifyMovedVerts} sameSnapTarget={sameTarget} diffSnapTarget={diffTarget}");
                                }

                                // Check stage1 edit counts & causes on failing chunks
                                {
                                    var c1 = new DMesh3(before, false, MeshComponents.None);
                                    var r1 = new MeshRoundingRepair(c1) {
                                        SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                                        FixedVertexF = v => OnSeamId(c1, v),
                                        LockedEdgeF = (a, b) => OnSeamId(c1, a) && OnSeamId(c1, b),
                                        AllowZeroAreaLockedFlips = true, AllowZeroVolumePocketRemoval = true, RejectFoldingEdits = true,
                                        CollectDiagnostics = true
                                    };
                                    r1.Apply();
                                    failStage1Collapses += r1.Collapses; failStage1Flips += r1.Flips; failStage1Moves += r1.Moves; failStage1Pockets += r1.Zips;
                                    if (r1.Diagnostics != null)
                                        foreach (var en in r1.Diagnostics.Remaining)
                                            if (en.Kind == RepairDiagnostics.DefectKind.Intersection)
                                                Inc(failStage1Causes, RepairDiagnostics.CauseNames[(int)en.Cause]);
                                }

                                // Follow-up (1b) & Trace (e): 6 modes with FULL validity checks (overhang, defects, SeamFace vs before & vs preSnap)
                                foreach (var em in eModes) {
                                    var cm = new DMesh3(before, false, MeshComponents.None);
                                    Func<int, bool> fixF = (em == "locked" || em == "stage1_union" || em == "stage1_sameplane" || em == "fixed_only")
                                        ? (v => OnSeamId(cm, v)) : null;
                                    Func<int, int, bool> lockF = em switch {
                                        "locked" or "locks_only" => (a, b) => OnSeamId(cm, a) || OnSeamId(cm, b),
                                        "stage1_union" => (a, b) => OnSeamId(cm, a) && OnSeamId(cm, b),
                                        "stage1_sameplane" => (a, b) => SameSeamPlane(cm.GetVertex(a), cm.GetVertex(b), pl),
                                        _ => null
                                    };
                                    var mr = new MeshRoundingRepair(cm) {
                                        SharedPositionsTouch = true, FixedHard = true, RemoveTinyComponents = false,
                                        FixedVertexF = fixF, LockedEdgeF = lockF,
                                        AllowZeroAreaLockedFlips = pinDeg, AllowZeroVolumePocketRemoval = pinDeg,
                                        RejectFoldingEdits = true, CollectDiagnostics = true
                                    };
                                    mr.Apply();
                                    bool ovOk = ExactDigWorld.OverhangArea(cm, dt.ZBottom) <= dt.FoldBefore + ExactDigWorld.OverhangToleranceM2;
                                    bool defOk = (MeshRobustRepair.FindDefects(cm, false) & ~MeshRobustRepair.Defects.DegenerateTriangles) == MeshRobustRepair.Defects.None;
                                    bool sfBeforeIntact = !CompareSeamFaces(cm, beforeFaces, pl).anyChanged;
                                    bool sfPreSnapIntact = !CompareSeamFaces(cm, preSnapFaces, pl).anyChanged;

                                    eRemIntSum[em] += mr.RemainingIntersections;
                                    if (mr.RemainingIntersections > 0) {
                                        cutModeAllCleared[em] = false;
                                        foreach (var rp in InspectPairs(cm, pl, mr)) {
                                            if (rp.SharedPlane >= 0) ++eRemKaSame[em];
                                            else if (rp.AllSixOnSeam) ++eRemKbCorner[em];
                                            else ++eRemKbOff[em];
                                        }
                                    } else {
                                        ++eCleared[em];
                                        if (mr.RemainingDegenerate == 0) ++eZeroDeg[em];
                                    }
                                    if (ovOk) ++eOverhangOk[em];
                                    if (defOk) ++eDefectsOk[em];
                                    if (sfBeforeIntact) ++eSeamIntactBefore[em];
                                    if (sfPreSnapIntact) ++eSeamIntactPreSnap[em];
                                    if (mr.RemainingIntersections == 0 && ovOk && defOk && sfBeforeIntact) ++eFullValidBefore[em];
                                    if (mr.RemainingIntersections == 0 && ovOk && defOk && sfPreSnapIntact) ++eFullValidPreSnap[em];
                                }
                            }
                            if (cutKaSame > 0 && cutNonCoplanar == 0) ++f_cutsKaSameOnly;
                            else if (cutNonCoplanar > 0 && cutKaSame == 0) ++f_cutsNonCoplanarOnly;
                            else if (cutKaSame > 0 && cutNonCoplanar > 0) ++f_cutsMixedStrict;
                            foreach (var em in eModes) if (cutModeAllCleared[em]) ++eCutCleared[em];
                            if (cutNoUnifyStillFail) ++noUnifyCutsStillFail;
                        }

                        // Release heavy DMesh3 snapshots after each cut
                        foreach (var dt in bag) dt.AfterBool = dt.AfterUnify = dt.AfterDropEmpty = dt.AfterSnapOnly = dt.AfterMergeCoinc = dt.FinalMesh = null;
                    }
                }
            } finally {
                ExactDigWorld.DiagCollector = null;
            }

            _out.WriteLine($"CANARY totals: exact={cntExact} refused={cntRefused} seam-mismatch={cntSeamMis} crossing-pairs={cntCross}");
            Assert.Equal(80, cntExact); Assert.Equal(42, cntRefused); Assert.Equal(7, cntSeamMis); Assert.Equal(15, cntCross);

            _out.WriteLine($"=== STRICT K-a (coplanar same-plane) vs K-b (non-coplanar = corner + off-seam) on 15 cuts ({totalFailChunks} chunks, pinned={pinnedMatchedChunks}/{totalFailChunks}) ===");
            _out.WriteLine($"  stages: stage2_deg={f_stage2DegChunks} stage2_plain={f_stage2PlainChunks}");
            _out.WriteLine($"  pairs={f_kaSame + f_kbCorner + f_kbOff}: Ka_samePlane={f_kaSame} Kb_corner={f_kbCorner} Kb_offSeam={f_kbOff} (total non-coplanar Kb={f_kbCorner + f_kbOff})");
            _out.WriteLine($"  cuts: KaSameOnly={f_cutsKaSameOnly} NonCoplanarOnly={f_cutsNonCoplanarOnly} Mixed={f_cutsMixedStrict}");
            foreach (var sn in stageNames)
                _out.WriteLine($"  stage {sn}: total={stageTot[sn]} (Ka_same={stageKaSame[sn]} Kb_corner={stageKbCorner[sn]} Kb_off={stageKbOff[sn]})");
            _out.WriteLine($"  born(exact): Ka_same=[{string.Join(",", bornExactStrictKa.Select(kv => $"{kv.Key}={kv.Value}"))}] Kb_corner=[{string.Join(",", bornExactCorner.Select(kv => $"{kv.Key}={kv.Value}"))}] Kb_off=[{string.Join(",", bornExactOffKb.Select(kv => $"{kv.Key}={kv.Value}"))}]");
            _out.WriteLine($"  Trace B (Ka_samePlane orient): {string.Join(", ", bOrient.Select(kv => $"{kv.Key}={kv.Value}"))}");

            _out.WriteLine($"=== FOLLOW-UP (1a): Exact Orient3d on the {f_kbCorner} corner pairs ===");
            _out.WriteLine($"  corner Orient3d class: {string.Join(", ", dCornerClass.Select(kv => $"{kv.Key}={kv.Value}"))}");
            _out.WriteLine($"  corner seamTriOrient: {string.Join(", ", dCornerSeamOrient.Select(kv => $"{kv.Key}={kv.Value}"))}");
            _out.WriteLine($"  corner sharedPos: {string.Join(", ", dCornerShared.OrderBy(kv => kv.Key).Select(kv => $"{kv.Key}={kv.Value}"))}");
            if (dCornerDistFromPlane.Count > 0) {
                dCornerDistFromPlane.Sort();
                _out.WriteLine($"  corner 3rd-vert dist from seam plane (m): min={dCornerDistFromPlane[0]:G4} med={dCornerDistFromPlane[dCornerDistFromPlane.Count / 2]:G4} max={dCornerDistFromPlane[dCornerDistFromPlane.Count - 1]:G4}");
            }
            _out.WriteLine($"  corner origin S2->S3a: {string.Join(" | ", dCornerOriginInS2.Select(kv => $"{kv.Key}={kv.Value}"))}");
            _out.WriteLine($"  corner cross-plane chord edges: pairsWithChord={cornerPairsWithCrossPlaneChord}/{f_kbCorner} crossPlaneEdges={cornerCrossPlaneChordEdges} samePlaneEdges={cornerSamePlaneEdges}");
            _out.WriteLine($"  off-seam Kb ({f_kbOff}) Orient3d class: {string.Join(", ", dOffClass.Select(kv => $"{kv.Key}={kv.Value}"))} | seamOrient: {string.Join(", ", dOffSeamOrient.Select(kv => $"{kv.Key}={kv.Value}"))} | shared: {string.Join(", ", dOffShared.OrderBy(kv => kv.Key).Select(kv => $"{kv.Key}={kv.Value}"))}");

            _out.WriteLine($"=== FOLLOW-UP (1b) & TRACE (e): 6-mode lock/validity comparison on {totalFailChunks} failing chunks ===");
            foreach (var em in eModes)
                _out.WriteLine($"  {em,-17}: cleared={eCleared[em],2}/{totalFailChunks} (cuts={eCutCleared[em],2}/15 zeroDeg={eZeroDeg[em],2}) remInt={eRemIntSum[em],3} (Ka={eRemKaSame[em],2} Crn={eRemKbCorner[em],2} Off={eRemKbOff[em],2}) ovOk={eOverhangOk[em],2} defOk={eDefectsOk[em],2} sfBeforeOk={eSeamIntactBefore[em],2} sfPreSnapOk={eSeamIntactPreSnap[em],2} fullValidBefore={eFullValidBefore[em],2} fullValidPreSnap={eFullValidPreSnap[em],2}");

            _out.WriteLine($"=== FOLLOW-UP (2): UnifySeams-supplied snap targets vs S0_bool targets & No-Unify counterfactual ===");
            _out.WriteLine($"  all SnapNearSeam moves on 17 failing chunks: total={allFailMoves} inBoolSeam={allFailTargetInBool} (of which alsoWrittenByUnify={allFailTargetBoolAndUnify}) unifyOnlyNewTarget={allFailTargetUnifyOnly} (twin={allFailTargetUnifyTwinOnly} line={allFailTargetUnifyLineOnly} split={allFailTargetUnifySplitOnly})");
            _out.WriteLine($"  moves directly touching the 117 failing pairs: moves={pairCausalMoves} inBoolSeam={pairCausalInBool} unifyOnlyNewTarget={pairCausalUnifyOnly} (twin={pairCausalUnifyTwinOnly} line={pairCausalUnifyLineOnly} split={pairCausalUnifySplitOnly})");
            _out.WriteLine($"  per-pair target provenance (n=117): onlyBoolTargets={pairOnlyBoolTargets} hasAnyUnifyOnlyTarget={pairHasAnyUnifyOnlyTarget} noSnapMoveFound={pairNoSnapMoveFound}");
            _out.WriteLine($"  COUNTERFACTUAL (skip UnifySeams, run DropEmpty+SnapNearSeam+Repair on S0_bool): chunksStillFail={noUnifyChunksStillFail}/{totalFailChunks} cutsStillFail={noUnifyCutsStillFail}/15 pairs={noUnifyPairsTot} (Ka={noUnifyKaSame} Crn={noUnifyKbCorner} Off={noUnifyKbOff})");

            _out.WriteLine($"=== FOLLOW-UP (3): 58 clean exact cuts with SnapNearSeam > 0 vs 15 crossing-pair fall-backs ===");
            _out.WriteLine($"  clean exact with snap>0: cuts={cleanSnapCuts}/80 chunks={cleanSnapChunks} moves={cleanSnapMovesTot} (hadEdge={cleanMoveHadEdge} noEdge={cleanMoveNoEdge}; inBool={cleanSnapTargetInBool} unifyOnly={cleanSnapTargetUnifyOnly})");
            _out.WriteLine($"    clean merge: ok={cleanMergeOk} refusedEdges={cleanMergeRefused} (chunks={cleanChunksWithRefused}/{cleanSnapChunks}) unconnectedPairs={cleanUnconnected} (chunks={cleanChunksWithUnconnected}/{cleanSnapChunks}) seamAreaChBySnap={cleanChunksSeamAreaChangedBySnap}/{cleanSnapChunks}");
            _out.WriteLine($"    clean S3a pairs: chunksWithPairs={cleanChunksWithS3aPairs}/{cleanSnapChunks} total={cleanS3aPairsTot} (Ka={cleanS3aKaSame} Crn={cleanS3aKbCorner} Off={cleanS3aKbOff})");
            _out.WriteLine($"    clean S3b pairs: chunksWithPairs={cleanChunksWithS3bPairs}/{cleanSnapChunks} total={cleanS3bPairsTot} (Ka={cleanS3bKaSame} [out+in={cleanS3bKaOutIn} zero={cleanS3bKaZeroArea} out+out={cleanS3bKaOutOut} in+in={cleanS3bKaInIn}] Crn={cleanS3bKbCorner} Off={cleanS3bKbOff}) | born(S0={cleanS3bBornInS0} S1={cleanS3bBornInS1} S3a={cleanS3bBornInS3a} inS2={cleanS3bInS2Pairs}) | clearedBy: stage1={cleanS3bClearedStage1} stage2_deg={cleanS3bClearedStage2Deg} stage2_plain={cleanS3bClearedStage2Plain} s1SeamCh={cleanS3bStage1SeamFaceChanged}");
            _out.WriteLine($"    clean S3b stage1 ops: collapses={cleanS3bStage1Collapses} flips={cleanS3bStage1Flips} moves={cleanS3bStage1Moves} zips={cleanS3bStage1Pockets} | noEdgeSnapChunks={cleanS3bHasNoEdgeSnap}/{cleanChunksWithS3bPairs}");
            if (cleanS3bInwardAreas.Count > 0) {
                cleanS3bInwardAreas.Sort();
                _out.WriteLine($"    clean S3b inward sliver areas (n={cleanS3bInwardAreas.Count}): min={cleanS3bInwardAreas[0]:G3} med={cleanS3bInwardAreas[cleanS3bInwardAreas.Count / 2]:G3} max={cleanS3bInwardAreas[cleanS3bInwardAreas.Count - 1]:G3}");
            }
            _out.WriteLine($"    fail  17 stage1 ops: collapses={failStage1Collapses} flips={failStage1Flips} moves={failStage1Moves} zips={failStage1Pockets} | stage1 remaining causes: {string.Join(", ", failStage1Causes.Select(kv => $"{kv.Key}={kv.Value}"))}");
            _out.WriteLine($"  failing 15 cuts (17 failing chunks): moves={allFailMoves} (hadEdge={failMoveHadEdge} noEdge={failMoveNoEdge})");
            _out.WriteLine($"    failing merge: ok={failMergeOk} refusedEdges={failMergeRefused} (chunks={failChunksWithRefused}/{totalFailChunks}) unconnectedPairs={failUnconnected} (chunks={failChunksWithUnconnected}/{totalFailChunks}) seamAreaChBySnap={failChunksSeamAreaChangedBySnap}/{totalFailChunks}");
            if (cleanSnapDist.Count > 0 && failSnapDist.Count > 0) {
                cleanSnapDist.Sort(); failSnapDist.Sort();
                _out.WriteLine($"    snap dist clean (n={cleanSnapDist.Count}): min={cleanSnapDist[0]:G3} med={cleanSnapDist[cleanSnapDist.Count / 2]:G3} p90={cleanSnapDist[(int)(0.9 * cleanSnapDist.Count)]:G3} max={cleanSnapDist[cleanSnapDist.Count - 1]:G3}");
                _out.WriteLine($"    snap dist fail  (n={failSnapDist.Count}): min={failSnapDist[0]:G3} med={failSnapDist[failSnapDist.Count / 2]:G3} p90={failSnapDist[(int)(0.9 * failSnapDist.Count)]:G3} max={failSnapDist[failSnapDist.Count - 1]:G3}");
            }
            foreach (var grpName in new[] { "crossing-pairs", "exact", "seam-mismatch", "refused" }) {
                var g = allCutC.Where(x => x.cat == grpName).ToList();
                _out.WriteLine($"  TRACE_C_FULL [{grpName} n={g.Count}]: unifyTwin={g.Sum(x => x.tw)} unifyLine={g.Sum(x => x.ln)} splitsExact={g.Sum(x => x.spEx)}(nz={g.Count(x => x.spEx > 0)}) splitsNear={g.Sum(x => x.spNr)}(nz={g.Count(x => x.spNr > 0)}) snapNear={g.Sum(x => x.near)}(nz={g.Count(x => x.near > 0)}) mergeOk={g.Sum(x => x.mrg)} mergeRefused={g.Sum(x => x.refEdg)}(nz={g.Count(x => x.refEdg > 0)}) unconn={g.Sum(x => x.unconn)}(nz={g.Count(x => x.unconn > 0)})");
            }
        }

        [Fact]
        public void Sweep()
        {
            var cnt = new System.Collections.Generic.Dictionary<string, int>();
            var sw = new System.IO.StringWriter(); var oldOut = Console.Out; Console.SetOut(sw);
            try {
            foreach (ulong seed in new ulong[] { 20261001, 20261002, 20261003, 20261217, 20261218, 20261219 }) {
                var w = LigniteCutFuzzTests.World();
                int idx = -1;
                foreach (var c in LigniteCutFuzz.Sequence(CutClass.Seam, seed, 24, w)) {
                    ++idx;
                    var verdict = LigniteCutOracle.Run(w.Store, w.FA.Apply(c));
                    var r = verdict.Record;
                    string k = r == null ? "norecord" : r.Refused ? "refused" : !r.FellBack ? "exact" : (r.Reason.StartsWith("seam mismatch") ? "seam mismatch" : r.Reason.Contains("crossing pairs") ? "crossing pairs after the rounding" : "other: " + r.Reason);
                    if (r != null && r.FellBack) k += $" (crossings={r.RoundingCrossings}, edits={r.RepairEdits})";
                    cnt[k] = cnt.TryGetValue(k, out int n) ? n + 1 : 1;
                    foreach (var ln in sw.ToString().Split('\n')) if (ln.StartsWith("PK ")) _out.WriteLine($"seed={seed} index={idx} " + ln.Trim());
                    sw.GetStringBuilder().Clear();
                    if (r != null && r.FellBack) _out.WriteLine($"cutline: seed={seed} index={idx} kind={(r.Reason.StartsWith("seam mismatch") ? "seam-mismatch" : "crossing-pairs")} crossings={r.RoundingCrossings} edits={r.RepairEdits} seamMismatches={r.SeamMismatches} reason='{r.Reason}' cut={c}");
                }
            }
            } finally { Console.SetOut(oldOut); }
            foreach (var kv in cnt) _out.WriteLine("sweep: " + kv.Value + " x " + kv.Key);
        }
        [Fact]
        public void Probe()
        {
            var w = LigniteCutFuzzTests.World();
            double v = 22 * 16 + 0.5;
            foreach (double dx in new[] { 0.0, 1e-9, 1e-6, 1e-3 }) {
                var w2 = LigniteCutFuzzTests.World();
                var c = w2.FA.Apply(new LigniteCut("seam-face", 20 * 16 + 0.75 + dx, v, Math.PI / 2, Math.PI / 2, Math.PI / 2, 3, 20, LigniteCutFuzz.GroundAt(w2, 20 * 16 + 0.75, v) - 4, 10, 1.0));
                var verdict = LigniteCutOracle.Run(w2.Store, c);
                var r = verdict.Record;
                _out.WriteLine($"dx={dx}: mode={r?.UsedMode} fellBack={r?.FellBack} reason='{r?.Reason}' seamMismatches={r?.SeamMismatches} chunksChanged={r?.ChunksChanged} crossings={r?.RoundingCrossings} edits={r?.RepairEdits} seamSnaps={r?.SeamSnaps} seamSplits={r?.SeamSplits}");
            }
        }
    }
}

