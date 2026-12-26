using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveAIndependentChecker;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveASolidFactory;

namespace geometry3Sharp.Tests.BugHuntG6.WaveA.Confirmed
{
    /// <summary>
    /// Independently doubter-confirmed RED regression tests for Wave A (MeshRobustRepair default settings).
    /// Checked against open PRs #4168, #4025, #4221, #4230 and open issues #3719, #3494.
    /// Ordered by everyday likelihood.
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveA_Confirmed")]
    public class WaveAConfirmedRedTests
    {
        readonly ITestOutputHelper _out;
        public WaveAConfirmedRedTests(ITestOutputHelper output) { _out = output; }

        // F01 (Medium): Clean closed inward hollow cavity (34% volume) inside a 2-piece cracked outer shell
        // is flipped outward by OrientedCopy and skipped by MeshRobustRepairHollows.HasInnerShell because both
        // OpenBodies.Enclosing and Hollows.inside_another test AABB containment against one component at a time.
        // Returns Apply() == true, ResultPath = ExactResolve, ResultLosses = None, all marks zero, cavity 100% filled.
        [Fact]
        public void F01_MeshRobustRepair_SplitOuterShellWithHollowCavity_SilentlyFillsHollow()
        {
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var cav = new Box(-0.7, -0.7, -0.7, 0.7, 0.7, 0.7);
            DMesh3 outerMesh = BuildCleanBox(outer, 5); // edge len ~0.4 -> WeldedOriented tol ~0.004

            // Split outer box into two open halves separated by a 0.01 seam crack (clamshell / 2-patch export)
            var left = new DMesh3();
            var right = new DMesh3();
            var mapL = new Dictionary<int, int>();
            var mapR = new Dictionary<int, int>();
            static int GetAdd(DMesh3 dst, Dictionary<int, int> map, int v, Vector3d p)
            {
                if (!map.TryGetValue(v, out int nv)) { nv = dst.AppendVertex(p); map[v] = nv; }
                return nv;
            }
            foreach (int tid in outerMesh.TriangleIndices())
            {
                Index3i t = outerMesh.GetTriangle(tid);
                Vector3d va = outerMesh.GetVertex(t.a), vb = outerMesh.GetVertex(t.b), vc = outerMesh.GetVertex(t.c);
                double cx = (va.x + vb.x + vc.x) / 3.0;
                if (cx < 0)
                    left.AppendTriangle(
                        GetAdd(left, mapL, t.a, va - new Vector3d(0.005, 0, 0)),
                        GetAdd(left, mapL, t.b, vb - new Vector3d(0.005, 0, 0)),
                        GetAdd(left, mapL, t.c, vc - new Vector3d(0.005, 0, 0)));
                else
                    right.AppendTriangle(
                        GetAdd(right, mapR, t.a, va + new Vector3d(0.005, 0, 0)),
                        GetAdd(right, mapR, t.b, vb + new Vector3d(0.005, 0, 0)),
                        GetAdd(right, mapR, t.c, vc + new Vector3d(0.005, 0, 0)));
            }

            DMesh3 cavMesh = BuildCleanBox(cav, 2);
            cavMesh.ReverseOrientation(); // clean closed inward cavity

            var input = new DMesh3();
            MeshEditor.Append(input, left);
            MeshEditor.Append(input, right);
            MeshEditor.Append(input, cavMesh);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var topo = CheckTopology(raw);
            string marks = DescribeRobustMarks(r);
            double expectedVol = outer.Volume - cav.Volume; // 8.0 - 2.744 = 5.256

            _out.WriteLine($"F01: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' losses={r.ResultLosses} marks='{marks}' vol={raw.SignedVolume:F3} (exp={expectedVol:F3}) shells={topo.OuterShellCount} hollows={topo.HollowShellCount}");
            Assert.True(ok, $"Expected repair result or refusal; refused with '{r.ResultReason}'");
            Assert.True(
                !string.IsNullOrEmpty(marks) || (topo.HollowShellCount >= 1 && Math.Abs(raw.SignedVolume - expectedVol) / expectedVol < 0.05),
                $"Hollow cavity (34% vol) silently filled solid without any mark: vol={raw.SignedVolume:F3} vs exp={expectedVol:F3}, hollows={topo.HollowShellCount}, ResultLosses={r.ResultLosses}");
        }

        // F02 (Low): MeshRobustRepair.accept_as_given trusts corrupted raw input over WeldedOriented's clean reading
        // on a single-component open pocket (27% volume) with mixed-orientation unwelded pocket triangles (55% right, 45% flipped)
        // because LosesAPartOrCavity only detects separate-component cavities (without = all - byPart = 0 on 1 component).
        // Returns Apply() == true, ResultPath = Repair, ResultLosses = None, LostSurfaceShare = 0, pocket 100% filled.
        [Fact]
        public void F02_MeshRobustRepair_AcceptAsGiven_MixedOrientationOpenPocket_SilentlyFills27PctPocket()
        {
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var pocket = new Box(-0.6, -0.6, -0.5, 0.6, 0.6, 1.0);
            DMesh3 cleanHousing = BuildBoxCsgMesh(new[] { outer }, new[] { pocket }, 2);
            double expectedVol = outer.Volume - pocket.Volume; // 8.0 - 2.16 = 5.84

            var outerPart = new DMesh3();
            var pocketPart = new DMesh3();
            var vmapOut = new Dictionary<int, int>();
            int GetOut(int v)
            {
                if (!vmapOut.TryGetValue(v, out int nv)) { nv = outerPart.AppendVertex(cleanHousing.GetVertex(v)); vmapOut[v] = nv; }
                return nv;
            }

            int pocketBottomSkipped = 0;
            int pocketIdx = 0;
            foreach (int tid in cleanHousing.TriangleIndices())
            {
                Index3i t = cleanHousing.GetTriangle(tid);
                Vector3d a = cleanHousing.GetVertex(t.a), b = cleanHousing.GetVertex(t.b), c = cleanHousing.GetVertex(t.c);
                Vector3d ctr = (a + b + c) / 3.0;
                bool isPocket = Math.Abs(ctr.x) < 0.601 && Math.Abs(ctr.y) < 0.601 && ctr.z > -0.501 && ctr.z < 0.999;
                if (!isPocket)
                {
                    outerPart.AppendTriangle(GetOut(t.a), GetOut(t.b), GetOut(t.c));
                }
                else
                {
                    if (pocketBottomSkipped == 0 && Math.Abs(ctr.z - (-0.5)) < 1e-4)
                    {
                        pocketBottomSkipped++;
                        continue; // 1 missing triangle at pocket bottom -> ExactResolve(reference) sees open mesh
                    }
                    // Unwelded pocket liner with 1e-5 shrink (welded cleanly by WeldedOriented, ignored by MeshAutoRepair)
                    // Mixed orientation: 3/4 flipped, 1/4 outward-consistent (still corrupts raw asGiven winding > 0.5 across the pocket!)
                    bool flip = (pocketIdx % 4) != 0;
                    pocketIdx++;
                    int ia = pocketPart.AppendVertex(ctr + (a - ctr) * (1.0 - 1e-5));
                    int ib = pocketPart.AppendVertex(ctr + (b - ctr) * (1.0 - 1e-5));
                    int ic = pocketPart.AppendVertex(ctr + (c - ctr) * (1.0 - 1e-5));
                    pocketPart.AppendTriangle(ia, flip ? ic : ib, flip ? ib : ic);
                }
            }

            var input = new DMesh3();
            MeshEditor.Append(input, outerPart);
            MeshEditor.Append(input, pocketPart);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var grid = new UniformTriGrid(raw);
            bool pocketFilled = grid.IsInsideParity(new V3(0, 0, 0.25));

            _out.WriteLine($"F02: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' losses={r.ResultLosses} lostSurf={r.LostSurfaceShare:P2} AcceptedAsGiven={r.AcceptedAsGiven} vol={raw.SignedVolume:F3} (exp={expectedVol:F3}) pocketFilled={pocketFilled}");
            Assert.True(ok, $"Expected repair result or refusal; refused with '{r.ResultReason}'");
            Assert.True(
                r.ResultLosses != MeshRobustRepair.Losses.None || !pocketFilled,
                $"27% open pocket silently filled solid with ResultLosses=None: vol={raw.SignedVolume:F3} vs exp={expectedVol:F3}, AcceptedAsGiven={r.AcceptedAsGiven}");
        }
    }
}
