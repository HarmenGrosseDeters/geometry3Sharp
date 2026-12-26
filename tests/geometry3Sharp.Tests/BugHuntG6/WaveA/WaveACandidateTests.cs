using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveAIndependentChecker;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveASolidFactory;

namespace geometry3Sharp.Tests.BugHuntG6.WaveA
{
    /// <summary>
    /// Candidate reproducer probes for Wave A repair defects (to be verified RED and audited by a fresh doubter
    /// and checked against open PRs #4168, #4025, #4221, #4230 and open issues #3719, #3494).
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveA_Candidates")]
    public class WaveACandidateTests
    {
        readonly ITestOutputHelper _out;
        public WaveACandidateTests(ITestOutputHelper output) { _out = output; }

        static DMesh3 ShrinkTrianglesToSoup(DMesh3 src, double shrinkFrac)
        {
            var soup = new DMesh3();
            foreach (int tid in src.TriangleIndices())
            {
                Index3i t = src.GetTriangle(tid);
                Vector3d a = src.GetVertex(t.a), b = src.GetVertex(t.b), c = src.GetVertex(t.c);
                Vector3d ctr = (a + b + c) / 3.0;
                int ia = soup.AppendVertex(ctr + (a - ctr) * (1.0 - shrinkFrac));
                int ib = soup.AppendVertex(ctr + (b - ctr) * (1.0 - shrinkFrac));
                int ic = soup.AppendVertex(ctr + (c - ctr) * (1.0 - shrinkFrac));
                soup.AppendTriangle(ia, ib, ic);
            }
            return soup;
        }

        // H01: Hollow cavity inside a 2-piece cracked outer shell -> flipped outward by OrientedCopy & missed by Hollows -> silently filled solid!
        [Fact]
        public void H01_Robust_SplitOuterShellWithHollowCavity_SilentlyFillsHollow()
        {
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var cav = new Box(-0.7, -0.7, -0.7, 0.7, 0.7, 0.7);
            DMesh3 outerMesh = BuildCleanBox(outer, 5); // edge len ~0.4 -> 0.01*0.4 = 0.004
            // Split outerMesh cleanly at x = 0 into two open halves separated by 0.01 (crack wider than weld tol 0.004)
            var left = new DMesh3(); var right = new DMesh3();
            var mapL = new Dictionary<int, int>(); var mapR = new Dictionary<int, int>();
            int GetAdd(DMesh3 dst, Dictionary<int, int> map, int v, Vector3d p)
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
                    left.AppendTriangle(GetAdd(left, mapL, t.a, va - new Vector3d(0.005, 0, 0)),
                                        GetAdd(left, mapL, t.b, vb - new Vector3d(0.005, 0, 0)),
                                        GetAdd(left, mapL, t.c, vc - new Vector3d(0.005, 0, 0)));
                else
                    right.AppendTriangle(GetAdd(right, mapR, t.a, va + new Vector3d(0.005, 0, 0)),
                                         GetAdd(right, mapR, t.b, vb + new Vector3d(0.005, 0, 0)),
                                         GetAdd(right, mapR, t.c, vc + new Vector3d(0.005, 0, 0)));
            }
            // Inward-oriented closed cavity cube
            DMesh3 cavMesh = BuildCleanBox(cav, 2);
            cavMesh.ReverseOrientation();

            var input = new DMesh3();
            MeshEditor.Append(input, left);
            MeshEditor.Append(input, right);
            MeshEditor.Append(input, cavMesh);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var topo = CheckTopology(raw);
            string marks = DescribeRobustMarks(r);
            double expectedVol = outer.Volume - cav.Volume; // 8 - 2.744 = 5.256
            _out.WriteLine($"H01: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' vol={raw.SignedVolume:F3} (exp={expectedVol:F3}, filled={outer.Volume:F3}) shells={topo.OuterShellCount} hollows={topo.HollowShellCount}");
            Assert.True(ok, "Expected success or refusal");
            // Assert cavity was NOT silently filled without a mark
            Assert.True(!string.IsNullOrEmpty(marks) || (topo.HollowShellCount >= 1 && Math.Abs(raw.SignedVolume - expectedVol) / expectedVol < 0.05),
                $"Silently filled hollow: vol={raw.SignedVolume:F3} vs expected={expectedVol:F3}, hollows={topo.HollowShellCount}, marks='{marks}'");
        }

        // H02: Two overlapping inward cavities (>20% overlap) inside cracked box -> Solidify fills BOTH with HollowSpacesFilled=0 and all marks empty!
        [Fact]
        public void H02_Robust_OverlappingInwardCavities_SilentlyFilledWithZeroMarks()
        {
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var c1 = new Box(-0.6, -0.6, -0.008, 0.2, 0.6, 0.008);
            var c2 = new Box(-0.2, -0.6, -0.008, 0.6, 0.6, 0.008);
            // Force solidify by creating an unresolvable hairline gap on the outer box
            DMesh3 outerMesh = BuildCleanBox(outer, 4);
            // Crack the outer box open with a 0.015 gap along one vertical seam so Repair/ExactResolve fall back to Solidify
            outerMesh = ApplyMissingTriangles(outerMesh, new Random(42), 1);
            // Also make outer non-clean for ExactResolve via a tiny self-crossing flap on outer
            DMesh3 m1 = BuildCleanBox(c1, 2); m1.ReverseOrientation();
            DMesh3 m2 = BuildCleanBox(c2, 2); m2.ReverseOrientation();
            var input = new DMesh3();
            MeshEditor.Append(input, outerMesh);
            MeshEditor.Append(input, m1);
            MeshEditor.Append(input, m2);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var topo = CheckTopology(raw);
            var grid = new UniformTriGrid(raw);
            bool centerFilled = grid.IsInsideParity(new V3(0, 0, 0));
            bool leftCavFilled = grid.IsInsideParity(new V3(-0.4, 0, 0));
            bool rightCavFilled = grid.IsInsideParity(new V3(0.4, 0, 0));
            string marks = DescribeRobustMarks(r);
            _out.WriteLine($"H02: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' vol={raw.SignedVolume:F4} hollows={topo.HollowShellCount} filled(c,l,r)=({centerFilled},{leftCavFilled},{rightCavFilled})");
            if (ok)
                Assert.True(!string.IsNullOrEmpty(marks) || (!leftCavFilled && !rightCavFilled),
                    $"Silently filled overlapping cavities: path={r.ResultPath}, hollows={topo.HollowShellCount}, marks='{marks}'");
        }

        // H03: Disjoint solid cube inside L-bracket AABB (cracked triangles) silently deleted in Repair with Apply()==true & zero marks!
        [Fact]
        public void H03_Robust_DisjointPartInLBracketAABB_SilentlyDeletedWithZeroMarks()
        {
            var leg1 = new Box(0, 0, 0, 10, 2, 10);
            var leg2 = new Box(0, 0, 0, 2, 10, 10);
            var partB = new Box(5, 5, 5, 5.8, 5.8, 5.8); // vol=0.512 (0.14% of 360), area=3.84 (0.79% < 1% of 480)
            DMesh3 meshA = BuildBoxCsgMesh(new[] { leg1, leg2 }, Array.Empty<Box>(), 2);
            DMesh3 meshB = ShrinkTrianglesToSoup(BuildCleanBox(partB, 1), 1e-5);

            var input = new DMesh3();
            MeshEditor.Append(input, meshA);
            MeshEditor.Append(input, meshB);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var topo = CheckTopology(raw);
            var grid = new UniformTriGrid(raw);
            bool partBKept = grid.IsInsideParity(partB.Center);
            string marks = DescribeRobustMarks(r);
            _out.WriteLine($"H03: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' shells={topo.OuterShellCount} partBKept={partBKept} vol={raw.SignedVolume:F4}");
            Assert.True(ok);
            Assert.True(!string.IsNullOrEmpty(marks) || (partBKept && topo.OuterShellCount == 2),
                $"Part B silently deleted: path={r.ResultPath}, shells={topo.OuterShellCount}, partBKept={partBKept}, marks='{marks}'");
        }

        // H04: Unwelded STL of outer box + small inward cavity (<1% vol): stale givenStamp check skips cavity re-orientation!
        [Fact]
        public void H04_Robust_UnweldedStlWithSmallCavity_StaleStampLeavesOutwardInnerShell()
        {
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var c1 = new Box(-0.2, -0.15, -0.15, 0.05, 0.15, 0.15);
            var c2 = new Box(-0.05, -0.15, -0.15, 0.2, 0.15, 0.15);
            DMesh3 mOut = BuildCleanBox(outer, 2);
            DMesh3 mC1 = BuildCleanBox(c1, 1); mC1.ReverseOrientation();
            DMesh3 mC2 = BuildCleanBox(c2, 1); mC2.ReverseOrientation();
            var combined = new DMesh3();
            MeshEditor.Append(combined, mOut); MeshEditor.Append(combined, mC1); MeshEditor.Append(combined, mC2);
            DMesh3 stl = ApplySplitVertices(combined, new Random(7), 0.0);

            var r = new MeshRobustRepair(stl);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var topo = CheckTopology(raw);
            var grid = new UniformTriGrid(raw);
            bool centerEmpty = !grid.IsInsideParity(new V3(0, 0, 0));
            string marks = DescribeRobustMarks(r);
            _out.WriteLine($"H04: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' vol={raw.SignedVolume:F4} shells={topo.OuterShellCount} hollows={topo.HollowShellCount} centerEmpty={centerEmpty}");
            if (ok)
                Assert.True(!string.IsNullOrEmpty(marks) || (topo.HollowShellCount >= 1 && centerEmpty),
                    $"Unwelded cavity silently filled: path={r.ResultPath}, vol={raw.SignedVolume:F4}, hollows={topo.HollowShellCount}, marks='{marks}'");
        }

        // H05: Open inside-out compact sphere inside thin-walled L-bracket AABB -> Solidify erases the sphere (>4% vol lost, zero marks)!
        [Fact]
        public void H05_Robust_OpenInsideOutPartInThinLBracket_SilentlyErasedWithZeroMarks()
        {
            // Thin-walled L-bracket in [0,20]^3, thickness 0.1 -> vol ~ 79.6, area ~ 1600
            var leg1 = new Box(0, 0, 0, 20, 0.2, 20);
            var leg2 = new Box(0, 0, 0, 0.2, 20, 20);
            DMesh3 meshA = BuildBoxCsgMesh(new[] { leg1, leg2 }, Array.Empty<Box>(), 2);
            meshA = ApplyMissingTriangles(meshA, new Random(19), 1);

            // Compact inside-out cube B (side 1.6 -> vol = 4.096 = 5.1% of 79.6, area = 15.36 = 0.96% < 1% of 1600) with 1 missing triangle
            var boxB = new Box(10, 10, 10, 11.6, 11.6, 11.6);
            DMesh3 meshB = BuildCleanBox(boxB, 2);
            meshB.ReverseOrientation();
            meshB = ApplyMissingTriangles(meshB, new Random(23), 1);

            var input = new DMesh3();
            MeshEditor.Append(input, meshA);
            MeshEditor.Append(input, meshB);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var topo = CheckTopology(raw);
            var grid = new UniformTriGrid(raw);
            bool partBKept = grid.IsInsideParity(boxB.Center);
            string marks = DescribeRobustMarks(r);
            _out.WriteLine($"H05: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' vol={raw.SignedVolume:F3} shells={topo.OuterShellCount} partBKept={partBKept}");
            if (ok)
                Assert.True(!string.IsNullOrEmpty(marks) || partBKept,
                    $"Open inside-out part B silently erased: path={r.ResultPath}, vol={raw.SignedVolume:F3}, shells={topo.OuterShellCount}, marks='{marks}'");
        }

        // H06: accept_as_given trusts corrupted raw input over welded/oriented reading -> fills 27% pocket solid with zero marks!
        [Fact]
        public void H06_Robust_AcceptAsGiven_SilentlyFills27PctPocket()
        {
            // Outer cube [-1,1]^3 with open top pocket [-0.6,0.6]^2 x [-0.5, 1.0]
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var pocket = new Box(-0.6, -0.6, -0.5, 0.6, 0.6, 1.0);
            DMesh3 cleanHousing = BuildBoxCsgMesh(new[] { outer }, new[] { pocket }, 2);
            double expectedVol = outer.Volume - pocket.Volume; // 8 - 2.16 = 5.84

            // Separate outer shell triangles from pocket-liner triangles:
            // Any triangle whose centroid lies inside [-0.601,0.601]^2 x [-0.501, 0.999] is a pocket-liner triangle
            var outerPart = new DMesh3();
            var pocketPart = new DMesh3();
            var vmapOut = new Dictionary<int, int>();
            int GetOut(int v) { if (!vmapOut.TryGetValue(v, out int nv)) { nv = outerPart.AppendVertex(cleanHousing.GetVertex(v)); vmapOut[v] = nv; } return nv; }
            int pocketBottomSkipped = 0;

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
                    // Skip 1 triangle at pocket bottom (z = -0.5) so reference has a tiny hole and ExactResolve fails
                    if (pocketBottomSkipped == 0 && Math.Abs(ctr.z - (-0.5)) < 1e-4)
                    {
                        pocketBottomSkipped++;
                        continue;
                    }
                    // Flip winding and unweld with 1e-5 shrink (welded by WeldedOriented, ignored by MeshAutoRepair)
                    int ia = pocketPart.AppendVertex(ctr + (a - ctr) * (1.0 - 1e-5));
                    int ib = pocketPart.AppendVertex(ctr + (b - ctr) * (1.0 - 1e-5));
                    int ic = pocketPart.AppendVertex(ctr + (c - ctr) * (1.0 - 1e-5));
                    pocketPart.AppendTriangle(ia, ic, ib);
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
            string marks = DescribeRobustMarks(r);
            _out.WriteLine($"H06: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' AcceptedAsGiven={r.AcceptedAsGiven} vol={raw.SignedVolume:F3} (exp={expectedVol:F3}, full=8.0) pocketFilled={pocketFilled}");
            if (ok)
                Assert.True(!string.IsNullOrEmpty(marks) || !pocketFilled,
                    $"27% pocket silently filled: vol={raw.SignedVolume:F3} vs {expectedVol:F3}, marks='{marks}'");
        }

        // H07: LostBodies.points_below can never reach MinPoints=20 on 4-tri tetrahedron -> erased by Solidify with BodiesLost=0 and zero marks!
        [Fact]
        public void H07_Robust_RotatedTetrahedronInLBracket_SolidifyErasesWithZeroMarks()
        {
            var leg1 = new Box(0, 0, 0, 10, 2, 10);
            var leg2 = new Box(0, 0, 0, 2, 10, 10);
            DMesh3 meshA = BuildBoxCsgMesh(new[] { leg1, leg2 }, Array.Empty<Box>(), 2);
            // Force Solidify on A via a small unwelded/missing patch + crossing
            meshA = ApplyMissingTriangles(meshA, new Random(31), 3);
            meshA = ApplySmallGap(meshA, 17.3, new Random(32));

            // Closed 4-triangle slender tetrahedron strictly inside A's empty AABB corner [5..7]^3
            var tet = new DMesh3();
            int v0 = tet.AppendVertex(new Vector3d(5.0, 5.0, 5.0));
            int v1 = tet.AppendVertex(new Vector3d(6.5, 5.05, 5.05));
            int v2 = tet.AppendVertex(new Vector3d(5.05, 6.5, 5.05));
            int v3 = tet.AppendVertex(new Vector3d(5.2, 5.2, 5.08));
            tet.AppendTriangle(v0, v2, v1);
            tet.AppendTriangle(v0, v1, v3);
            tet.AppendTriangle(v1, v2, v3);
            tet.AppendTriangle(v2, v0, v3);
            var rawTet = ExtractRaw(tet);
            if (rawTet.SignedVolume < 0) tet.ReverseOrientation();
            V3 tetCenter = new V3((5.0 + 6.5 + 5.05 + 5.2) / 4.0, (5.0 + 5.05 + 6.5 + 5.2) / 4.0, (5.0 + 5.05 + 5.05 + 5.08) / 4.0);

            var input = new DMesh3();
            MeshEditor.Append(input, meshA);
            MeshEditor.Append(input, tet);

            var r = new MeshRobustRepair(input);
            bool ok = r.Apply();
            var raw = ExtractRaw(r.Mesh);
            var grid = new UniformTriGrid(raw);
            bool tetKept = grid.IsInsideParity(tetCenter);
            string marks = DescribeRobustMarks(r);
            _out.WriteLine($"H07: ok={ok} path={r.ResultPath} reason='{r.ResultReason}' marks='{marks}' BodiesLost={r.BodiesLost} BodiesPutBack={r.BodiesPutBack} tetKept={tetKept}");
            if (ok)
                Assert.True(!string.IsNullOrEmpty(marks) || tetKept,
                    $"Slender closed tetrahedron silently erased: path={r.ResultPath}, BodiesLost={r.BodiesLost}, marks='{marks}'");
        }

        // H08: MeshAutoRepair on clean hollow cube flips inner cavity outward (destroys hollow, adds 2x cavity volume)!
        [Fact]
        public void H08_AutoRepair_CleanHollowCube_FlipsCavityOutward()
        {
            var outer = new Box(-1, -1, -1, 1, 1, 1);
            var cav = new Box(-0.6, -0.6, -0.6, 0.6, 0.6, 0.6);
            DMesh3 clean = BuildBoxCsgMesh(new[] { outer }, new[] { cav }, 2);
            double expectedVol = outer.Volume - cav.Volume; // 8 - 1.728 = 6.272

            var ar = new MeshAutoRepair(new DMesh3(clean));
            bool ok = ar.Apply();
            var raw = ExtractRaw(ar.Mesh);
            var topo = CheckTopology(raw);
            _out.WriteLine($"H08: ok={ok} vol={raw.SignedVolume:F3} (exp={expectedVol:F3}) shells={topo.OuterShellCount} hollows={topo.HollowShellCount}");
            Assert.True(ok);
            Assert.Equal(1, topo.HollowShellCount);
        }

        // H09: MeshAutoRepair on cube with 6 slightly-cracked outward quad faces (1e-5 gap) caps each face back-to-back -> 100% VOLUME LOSS (vol=0.0, IsClosed=true, Apply=true)!
        [Fact]
        public void H09_AutoRepair_SlightlyCrackedCubeFaces_CollapsesToZeroVolumePancakes()
        {
            var b = new Box(0, 0, 0, 1, 1, 1);
            // Build 6 separate welded quad faces (2 triangles each = 12 triangles), each shrunk inward by 1e-5 toward its face center
            var m = new DMesh3();
            void AddFace(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3)
            {
                Vector3d c = (p0 + p1 + p2 + p3) * 0.25;
                Vector3d S(Vector3d p) => c + (p - c) * (1.0 - 1e-5);
                int i0 = m.AppendVertex(S(p0)), i1 = m.AppendVertex(S(p1)), i2 = m.AppendVertex(S(p2)), i3 = m.AppendVertex(S(p3));
                m.AppendTriangle(i0, i1, i2);
                m.AppendTriangle(i0, i2, i3);
            }
            AddFace(new Vector3d(0,0,0), new Vector3d(0,1,0), new Vector3d(1,1,0), new Vector3d(1,0,0)); // -Z
            AddFace(new Vector3d(0,0,1), new Vector3d(1,0,1), new Vector3d(1,1,1), new Vector3d(0,1,1)); // +Z
            AddFace(new Vector3d(0,0,0), new Vector3d(1,0,0), new Vector3d(1,0,1), new Vector3d(0,0,1)); // -Y
            AddFace(new Vector3d(0,1,0), new Vector3d(0,1,1), new Vector3d(1,1,1), new Vector3d(1,1,0)); // +Y
            AddFace(new Vector3d(0,0,0), new Vector3d(0,0,1), new Vector3d(0,1,1), new Vector3d(0,1,0)); // -X
            AddFace(new Vector3d(1,0,0), new Vector3d(1,1,0), new Vector3d(1,1,1), new Vector3d(1,0,1)); // +X

            var ar = new MeshAutoRepair(m);
            bool ok = ar.Apply();
            var raw = ExtractRaw(ar.Mesh);
            _out.WriteLine($"H09: ok={ok} closed={ar.Mesh.IsClosed()} tris={ar.Mesh.TriangleCount} vol={raw.SignedVolume:G6} (exp=1.0)");
            Assert.True(ok);
            Assert.True(raw.SignedVolume > 0.9, $"Cracked cube collapsed to vol={raw.SignedVolume:G6}");
        }

        // H10: MeshAutoRepair erosion wipes out a whole open component beside a closed component (rollback only triggers when total TriangleCount==0)!
        [Fact]
        public void H10_AutoRepair_ErosionWipesOutDamagedComponentBesideCleanComponent()
        {
            // Clean component 1 at [5,6]^3
            DMesh3 cleanPart = BuildCleanBox(new Box(5, 5, 5, 6, 6, 6), 2);
            // Component 2 at [0,1]^3 with a 1-edge orientation seam ending at an interior vertex beside a boundary hole
            DMesh3 part2 = BuildCleanBox(new Box(0, 0, 0, 1, 1, 1), 1); // 12 tris
            // Flip 1 triangle on part2 to create an orientation seam, and remove 1 neighbor to create a hole touching the seam
            var soup2 = new DMesh3();
            var tids = part2.TriangleIndices().ToList();
            var vmap = new Dictionary<int, int>();
            int Map(int v) { if (!vmap.TryGetValue(v, out int nv)) { nv = soup2.AppendVertex(part2.GetVertex(v)); vmap[v] = nv; } return nv; }
            for (int i = 0; i < tids.Count; ++i)
            {
                if (i == 0) continue; // missing triangle
                Index3i t = part2.GetTriangle(tids[i]);
                if (i == 1)
                {
                    // Flipped triangle glued at two vertices (creates orientation seam)
                    int a = Map(t.a), b = Map(t.b), c = Map(t.c);
                    if (soup2.AppendTriangle(a, c, b) < 0)
                        soup2.AppendTriangle(soup2.AppendVertex(part2.GetVertex(t.a)), soup2.AppendVertex(part2.GetVertex(t.c)), soup2.AppendVertex(part2.GetVertex(t.b)));
                }
                else
                    soup2.AppendTriangle(Map(t.a), Map(t.b), Map(t.c));
            }
            var input = new DMesh3();
            MeshEditor.Append(input, cleanPart);
            MeshEditor.Append(input, soup2);

            var ar = new MeshAutoRepair(input);
            bool ok = ar.Apply();
            var raw = ExtractRaw(ar.Mesh);
            var topo = CheckTopology(raw);
            var grid = new UniformTriGrid(raw);
            bool part2Kept = grid.IsInsideParity(new V3(0.5, 0.5, 0.5));
            _out.WriteLine($"H10: ok={ok} closed={ar.Mesh.IsClosed()} tris={ar.Mesh.TriangleCount} vol={raw.SignedVolume:F4} (exp=2.0) shells={topo.OuterShellCount} part2Kept={part2Kept}");
            Assert.True(ok);
            Assert.True(part2Kept && raw.SignedVolume > 1.8, $"Damaged component wiped out: vol={raw.SignedVolume:F4}, shells={topo.OuterShellCount}");
        }

        // H11: MeshAutoRepair crushes a clean small solid far from a large solid because EffectiveMinEdgeLength scales with whole-scene diagonal!
        [Fact]
        public void H11_AutoRepair_FarCleanSmallSolid_CrushedBySceneDiagonalMinEdgeLength()
        {
            var b1 = new Box(0, 0, 0, 10, 10, 10);
            var b2 = new Box(100000, 100000, 100000, 100000.05, 100000.05, 100000.05); // 0.05 cube, 100% clean!
            var input = new DMesh3();
            MeshEditor.Append(input, BuildCleanBox(b1, 1));
            MeshEditor.Append(input, BuildCleanBox(b2, 1));

            var ar = new MeshAutoRepair(input);
            bool ok = ar.Apply();
            var raw = ExtractRaw(ar.Mesh);
            var topo = CheckTopology(raw);
            var grid = new UniformTriGrid(raw);
            bool smallKept = grid.IsInsideParity(b2.Center);
            _out.WriteLine($"H11: ok={ok} effMinEdge={ar.EffectiveMinEdgeLength:G4} shells={topo.OuterShellCount} smallKept={smallKept} tris={ar.Mesh.TriangleCount}");
            Assert.True(ok);
            Assert.True(smallKept && topo.OuterShellCount == 2, $"Clean far small solid crushed: shells={topo.OuterShellCount}, smallKept={smallKept}");
        }

        // H12: Inspect campaign hits Rob case=192, case=293, and Auto case=14, case=24
        [Fact]
        public void H12_InspectCampaignHits()
        {
            foreach (int ci in new[] { 14, 24, 192, 293 })
            {
                var (solid, damaged, dmgDesc) = GenerateDamagedCase(ci, 20261226);
                var r = new MeshRobustRepair(new DMesh3(damaged));
                bool robOk = r.Apply();
                var rChk = CheckAgainstSolid(r.Mesh, solid, requireCleanTopology: true, relVolTol: 0.01, minIoU: 0.96, maxSurfP95Frac: 0.015, maxSurfPeakFrac: 0.05, maxLostSurfaceShare: 0.02);
                _out.WriteLine($"Case {ci} ({solid.Name} {dmgDesc}) ROBUST: ok={robOk} path={r.ResultPath} marks=({DescribeRobustMarks(r)}) volErr={rChk.RelVolError:P2} IoU={rChk.VolumeIoU:F3} outP95={rChk.OutToOracleP95Frac:P2} outMax={rChk.OutToOracleMaxFrac:P2} fail='{rChk.FailureReason}'");

                var ar = new MeshAutoRepair(new DMesh3(damaged));
                bool autoOk = ar.Apply();
                var aChk = CheckAgainstSolid(ar.Mesh, solid, requireCleanTopology: false, relVolTol: 0.05, minIoU: 0.92, maxSurfP95Frac: 0.04, maxSurfPeakFrac: 0.12, maxLostSurfaceShare: 0.08);
                _out.WriteLine($"Case {ci} ({solid.Name} {dmgDesc}) AUTO:   ok={autoOk} bdry={aChk.Topo.BoundaryEdges} volErr={aChk.RelVolError:P2} IoU={aChk.VolumeIoU:F3} outP95={aChk.OutToOracleP95Frac:P2} outMax={aChk.OutToOracleMaxFrac:P2} fail='{aChk.FailureReason}'");
            }
        }
    }
}
