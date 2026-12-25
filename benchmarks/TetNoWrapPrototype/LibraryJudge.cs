using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

namespace TetNoWrapPrototype
{
    /// <summary>
    /// Strict evaluation harness using ONLY geometry3Sharp's own final checks:
    ///   1. TetMeshQuality.NotValidReason(result) == null
    ///   2. MeshRepairMetrics.HasSelfIntersections(result.ToSurfaceMesh()) == false
    ///   3. Exact volume error via TetMeshFidelity.MeasureVolumesExactly (closed) or Judge+SampleVolume up to 64k mixed samples (open)
    ///   4. Topology via TetMeshFidelity.Judge (+ shell-count check for closed cavities when FillEnclosedCavities == false)
    ///   5. Angles via TetMeshQuality.Measure & CheckTargets
    /// </summary>
    internal static class LibraryJudge
    {
        public sealed class EvalReport
        {
            public string Label;
            public string Status;
            public bool PassedAllChecks;
            public string FailReason;
            public string NotValidReason;
            public bool BoundarySelfIntersects;
            public double VolumeError;
            public bool VolumeExact;
            public TetMeshFidelity.TopologyResult Topology;
            public bool CavityShellCountOk;
            public int Tets;
            public int Vertices;
            public double MinDihedral;
            public double P1Dihedral;
            public double MedianDihedral;
            public int TetsBelow5;
            public int TetsBelow10;
            public double TimeSeconds;
        }

        public static EvalReport EvaluateMesh(
            string label,
            TetMesh3 result,
            DMesh3 rawInput,
            bool fillEnclosedCavities,
            double elapsedSec,
            double maxVolumeError = 0.05,
            bool requireAngles = false,
            double minP1Degrees = 5.0,
            Func<bool> cancelF = null)
        {
            var r = new EvalReport { Label = label, TimeSeconds = elapsedSec, VolumeError = double.NaN, CavityShellCountOk = true };
            if (result == null || result.Tets.Count == 0) {
                r.Status = "Empty";
                r.FailReason = "no tets produced";
                return r;
            }
            r.Tets = result.Tets.Count;
            r.Vertices = result.Vertices.Count;

            // 1. Exact validity (Orient3d > 0, matched facets, closed 2-manifold boundary)
            r.NotValidReason = TetMeshQuality.NotValidReason(result);
            if (r.NotValidReason != null) {
                r.Status = "Invalid";
                r.FailReason = "NotValidReason: " + r.NotValidReason;
                return r;
            }

            // 2. Exact boundary self-intersection check (embeddedness!)
            DMesh3 boundary = result.ToSurfaceMesh();
            r.BoundarySelfIntersects = MeshRepairMetrics.HasSelfIntersections(boundary);
            if (r.BoundarySelfIntersects) {
                r.Status = "SelfIntersecting";
                r.FailReason = "boundary self-intersects";
                return r;
            }

            // 3. Determine solid to judge against (respecting FillEnclosedCavities exactly like MeshTetrahedralization.SolidToFollow)
            var welded = new DMesh3(rawInput, true);
            new MergeCoincidentEdges(welded) { MergeDistance = 0 }.Apply();
            welded = new DMesh3(welded, true);
            List<(int[] Cavity, int[] Encloser)> cavities = MeshPostRepairCleanup.FindEnclosedCavities(welded);
            DMesh3 solid = welded;
            if (fillEnclosedCavities && cavities.Count > 0) {
                var drop = new HashSet<int>();
                foreach (var c in cavities) drop.UnionWith(c.Cavity);
                var keep = new List<int>();
                foreach (int t in welded.TriangleIndices()) if (!drop.Contains(t)) keep.Add(t);
                solid = new DSubmesh3(welded, keep.ToArray()).SubMesh;
            }
            bool closed = EnvelopeSizing.CountOpenEdges(solid) == 0;

            // 4. Dihedral & quality stats via TetMeshQuality.Measure (fast, <0.05s)
            TetQualityStatistics stats = TetMeshQuality.Measure(result);
            r.MinDihedral = stats.MinDihedral.Worst;
            r.P1Dihedral = stats.MinDihedral.Worst1Percent;
            r.MedianDihedral = stats.MinDihedral.Median;
            r.TetsBelow5 = stats.MinDihedralBelow5;
            r.TetsBelow10 = stats.MinDihedralBelow10;

            // 5. Library TetMeshFidelity.Measure + Judge
            var shared = new TetInputStructures();
            TetMeshFidelity fid = TetMeshFidelity.Measure(result, solid, shared);
            fid.Judge(result, solid, shared);
            r.Topology = fid.Topology;

            // 6. Cavity preservation check when FillEnclosedCavities == false
            if (!fillEnclosedCavities && closed && cavities.Count > 0) {
                var inParts = new MeshConnectedComponents(solid); inParts.FindConnectedT();
                var outParts = new MeshConnectedComponents(boundary); outParts.FindConnectedT();
                if (outParts.Count < inParts.Count) {
                    r.CavityShellCountOk = false;
                }
            }

            bool alreadyFailed = r.Topology == TetMeshFidelity.TopologyResult.Different
                || !r.CavityShellCountOk
                || (requireAngles && !(r.P1Dihedral >= minP1Degrees));

            if (closed) {
                // ALWAYS measure exact symmetric volume difference on closed inputs (never trust |VolumeDrift| alone!)
                // Cap at 15s ONLY if mesh already failed topology/angles so bad runs don't stall for 120s;
                // keep full cancelF budget on every potential PASS!
                var exactSw = Stopwatch.StartNew();
                Func<bool> exactCancel = alreadyFailed
                    ? (() => (cancelF != null && cancelF()) || exactSw.Elapsed.TotalSeconds > 15.0)
                    : cancelF;
                var exactFid = new TetMeshFidelity();
                if (exactFid.MeasureVolumesExactly(result, solid, exactCancel) && !double.IsNaN(exactFid.VolumeError)) {
                    r.VolumeError = exactFid.VolumeError;
                    r.VolumeExact = true;
                } else {
                    r.VolumeError = double.NaN;
                    r.VolumeExact = false;
                }
            } else {
                // Open input: refine mixed samples up to 64k when in doubt, identical to MeshTetrahedralization.Judge()
                for (int times = 4; times <= TetMeshFidelity.MostSampleTimes && fid.VolumeInDoubt(maxVolumeError); times *= 4)
                    fid.SampleVolume(result, solid, shared, times);
                r.VolumeError = fid.VolumeError;
                r.VolumeExact = false;
            }

            // 7. Strict verdict
            var fails = new List<string>();
            if (!(r.VolumeError <= maxVolumeError))
                fails.Add(double.IsNaN(r.VolumeError) ? "vol=NaN" : $"vol={r.VolumeError * 100:F2}%>{maxVolumeError * 100:F0}%");
            if (r.Topology == TetMeshFidelity.TopologyResult.Different)
                fails.Add("topology=Different");
            if (!r.CavityShellCountOk)
                fails.Add("cavity_lost");
            if (requireAngles && !(r.P1Dihedral >= minP1Degrees))
                fails.Add($"p1={r.P1Dihedral:F2}deg<{minP1Degrees:F0}deg");

            r.PassedAllChecks = fails.Count == 0;
            r.Status = r.PassedAllChecks ? "PASS" : "FAIL";
            r.FailReason = fails.Count == 0 ? "" : string.Join("; ", fails);
            return r;
        }

        public static EvalReport RunLibraryBaseline(string label, DMesh3 input, double surfaceTolerance, double timeoutSec, bool fillCavities = false)
        {
            var sw = Stopwatch.StartNew();
            Func<bool> cancel = () => sw.Elapsed.TotalSeconds > timeoutSec;
            var tet = new MeshTetrahedralization(input) {
                SurfaceTolerance = surfaceTolerance,
                FillEnclosedCavities = fillCavities,
                CancelF = cancel
            };
            bool ok = tet.Compute();
            sw.Stop();

            if (!ok || tet.Result == null) {
                return new EvalReport {
                    Label = label,
                    Status = tet.Status.ToString(),
                    PassedAllChecks = false,
                    FailReason = tet.Error ?? tet.Status.ToString(),
                    TimeSeconds = sw.Elapsed.TotalSeconds,
                    VolumeError = tet.Fidelity != null ? tet.Fidelity.VolumeError : double.NaN,
                    Topology = tet.Fidelity != null ? tet.Fidelity.Topology : TetMeshFidelity.TopologyResult.NotComparable,
                    Tets = tet.Result != null ? tet.Result.Tets.Count : 0
                };
            }

            // Re-verify with exact library checks (so baseline is held to the exact same bar!)
            EvalReport rep = EvaluateMesh(label, tet.Result, input, fillCavities, sw.Elapsed.TotalSeconds, 0.05, false, 5.0);
            if (surfaceTolerance > 0 && tet.Counts != null && tet.Counts.TryGetValue("surface_tolerance_fallback", out long fb) && fb == 1)
                rep.Label += "(wrap-fb)";
            return rep;
        }
    }
}
