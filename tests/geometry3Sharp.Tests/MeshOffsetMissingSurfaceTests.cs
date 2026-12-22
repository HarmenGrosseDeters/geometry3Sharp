using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.CheckMissingSurface and RefineMissingSurface (#2623): a part (or a gap) thinner than a cell that the grid steps over is reported, and contoured
    /// on finer cells. The known answer: a block with a plate of thickness 2 |d| + w: the inset keeps a sheet of thickness w in the middle of the plate.
    /// </summary>
    public class MeshOffsetMissingSurfaceTests
    {
        const double Ad = 0.25, H = Ad / 4, Z0 = 0.8;
        const double X0 = 2 + 2 * Ad, X1 = 4 - Ad, Y0 = 0.3 + Ad, Y1 = 1.8 - Ad;       // the sheet, away from the block

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => DegenerateFamilies.Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        // the block [0, 2]^3 with the plate x in [1, 4], y in [0.3, 1.8], z from Z0, thickness 2 |d| + wCells cells
        static DMesh3 BlockWithPlate(double wCells)
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2), Box(1, 0.3, Z0, 4, 1.8, Z0 + 2 * Ad + wCells * H), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return u.Result;
        }

        static MeshOffset Run(DMesh3 m, double d, bool check, bool refine, bool parallel = true, Action<MeshOffset> set = null)
        {
            var o = new MeshOffset(m, d) { CheckMissingSurface = check, RefineMissingSurface = refine, UseParallel = parallel };
            set?.Invoke(o);
            o.Compute();
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            return o;
        }

        // the largest distance from the two sides of the known sheet to the result
        static double SheetDistance(MeshOffset o, double wCells)
        {
            var tree = new DMeshAABBTree3(o.Result, true);
            double worst = 0;
            for (int i = 0; i <= 12; ++i)
                for (int j = 0; j <= 12; ++j)
                    foreach (double z in new[] { Z0 + Ad, Z0 + Ad + wCells * H }) {
                        tree.FindNearestTriangle(new Vector3d(X0 + (X1 - X0) * i / 12, Y0 + (Y1 - Y0) * j / 12, z), out double sq);
                        worst = Math.Max(worst, Math.Sqrt(sq));
                    }
            return worst;
        }

        static void AssertClean(MeshOffset o)
        {
            Assert.True(o.SelfIntersectionFree);
            Assert.True(o.BandCertified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        [Theory]
        [InlineData(0.4, 2)]
        [InlineData(0.2, 4)]
        public void SheetThinnerThanACell_IsReported_AndRefinedBack(double w, int maxFactor)
        {
            DMesh3 m = BlockWithPlate(w);
            MeshOffset check = Run(m, -Ad, true, false);
            Assert.True(check.UncertifiedTriangles == 0 && check.BandDeviation <= 0.5 * H);      // where there is a result, it is right
            Assert.False(check.BandCertified);                         // but the certificate needs the whole surface
            Assert.False(check.SurfaceComplete);
            Assert.True(check.MissingBound >= check.MissingDistance && check.MissingBound < check.MissingDistance + H);
            Assert.True(SheetDistance(check, w) > Ad);
            Assert.True(check.MissingPoints > 100);
            Assert.True(check.OffsetPointsChecked > check.MissingPoints);
            Assert.True(check.MissingDistance > 4 * Ad);
            Assert.Equal(1, check.MissingRefineFactor);

            MeshOffset refined = Run(m, -Ad, false, true);
            Assert.Equal(0, refined.MissingPoints);
            Assert.Equal(0, refined.MissingDistance);
            Assert.True(refined.SurfaceComplete && refined.MissingBound <= 0.5 * H);
            Assert.InRange(refined.MissingRefineFactor, 2, maxFactor);
            Assert.True(SheetDistance(refined, w) <= 0.5 * H * (1 + 1e-9));
            AssertClean(refined);
        }

        [Fact]
        public void SheetTooThinForTheFinestCells_StaysReported()
        {
            DMesh3 m = BlockWithPlate(0.06);
            MeshOffset check = Run(m, -Ad, true, false), refined = Run(m, -Ad, false, true);
            Assert.True(check.MissingPoints > 100);
            // (the finer cells show the wider rim where the sheet meets the block, not the sheet)
            Assert.InRange(refined.MissingPoints, check.MissingPoints / 2, check.MissingPoints);
            Assert.True(refined.MissingDistance > 4 * Ad && refined.MissingBound >= refined.MissingDistance);
            Assert.False(refined.SurfaceComplete || refined.BandCertified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refined.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void NothingMissing_IsNotReported()
        {
            foreach (DMesh3 m in new[] { Box(0, 0, 0, 2, 2, 2), BlockWithPlate(3) }) {
                MeshOffset o = Run(m, -Ad, true, true);
                Assert.True(o.OffsetPointsChecked > 100);
                Assert.Equal(0, o.MissingPoints);
                Assert.Equal(1, o.MissingRefineFactor);
                Assert.True(o.BandCertified);
            }
        }

        // a plate of exactly 2 |d|: its sheet has no volume and does not count; only the tip of the wedge towards it, inside the block, is thinner than a cell
        [Fact]
        public void SheetWithoutVolume_IsNotReported()
        {
            MeshOffset o = Run(BlockWithPlate(0), -Ad, true, false);
            Assert.True(o.MissingBound < 0.3 * Ad);
        }

        // the face shared by two touching parts has its offset inside the other part: not offset surface, not missing
        [Fact]
        public void TouchingParts_TheirContactIsNotReported()
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(m, Box(1, 0, 0, 2, 1, 1));
            foreach (double d in new[] { 0.1, -0.1 }) {
                MeshOffset o = Run(m, d, true, false);
                Assert.Equal(0, o.MissingPoints);
                Assert.True(o.BandCertified);
            }
        }

        [Fact]
        public void OutwardGapThinnerThanACell_IsReported_AndRefinedBack()
        {
            // two boxes 2 d + 0.4 cells apart: the outward offset leaves a slit between them
            DMesh3 m = Box(0, 0, 0, 1, 2, 2);
            MeshEditor.Append(m, Box(1 + 2 * Ad + 0.4 * H, 0, 0, 3, 2, 2));
            MeshOffset check = Run(m, Ad, true, false), refined = Run(m, Ad, true, true);
            Assert.True(check.MissingPoints > 100);
            Assert.True(check.MissingDistance > 2 * Ad);
            Assert.Equal(0, refined.MissingPoints);
            AssertClean(refined);
            var tree = new DMeshAABBTree3(refined.Result, true);
            Assert.False(tree.IsInside(new Vector3d(1 + Ad + 0.2 * H, 1, 1)));      // the middle of the slit
            Assert.True(new DMeshAABBTree3(check.Result, true).IsInside(new Vector3d(1 + Ad + 0.2 * H, 1, 1)));
        }

        [Fact]
        public void TheCheckAlone_AndTheDefault_GiveTheSameMesh()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset off = Run(m, -Ad, false, false), check = Run(m, -Ad, true, false);
            Assert.Equal("", Invariance.Difference(off.Result, check.Result));
            Assert.Equal(off.BandDeviation, check.BandDeviation);
            Assert.Equal(0, off.OffsetPointsChecked);
            Assert.Equal(0, off.MissingPoints);
            Assert.False(off.BandCertified);                           // unchecked is not certified
            Assert.True(double.IsPositiveInfinity(off.MissingBound));
            var defaults = new MeshOffset(m, -Ad);
            Assert.True(defaults.CheckMissingSurface);
            Assert.False(defaults.RefineMissingSurface);
            Assert.False(off.PhaseMilliseconds.ContainsKey("missing"));
        }

        [Fact]
        public void Serial_Parallel_AndReuse_GiveTheSame()
        {
            DMesh3 m = BlockWithPlate(0.2);
            MeshOffset a = Run(m, -Ad, true, true), b = Run(m, -Ad, true, true, parallel: false);
            Assert.Equal("", Invariance.Difference(a.Result, b.Result));
            Assert.Equal(a.OffsetPointsChecked, b.OffsetPointsChecked);
            DMesh3 first = a.Result;
            Assert.True(a.Compute());
            Assert.Equal("", Invariance.Difference(first, a.Result));
            Assert.Equal(b.MissingRefineFactor, a.MissingRefineFactor);
            a.CheckMissingSurface = a.RefineMissingSurface = false;
            Assert.True(a.Compute());
            Assert.Equal(0, a.OffsetPointsChecked);
            Assert.Equal(1, a.MissingRefineFactor);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset o = Run(Invariance.Transformed(m, s), -Ad * s.Scale, true, true);
            Assert.Equal(0, o.MissingPoints);
            Assert.True(o.OffsetPointsChecked > 1000);
            Assert.True(o.SelfIntersectionFree);
            Assert.True(o.BandDeviation <= 0.5 * H * s.Scale * 1.001);      // (the rounding of the far frames comes on top of the tolerance)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            // (the rounding of the way back from a far frame is in the bound: complete, it is the tolerance)
            Assert.True(!o.SurfaceComplete || o.MissingBound >= 0.5 * H * s.Scale * (1 - 1e-13));
            double v = Invariance.Volume(Run(m, -Ad, true, true).Result);
            Assert.InRange(Invariance.Volume(o.Result) / Math.Pow(s.Scale, 3), 0.97 * v, 1.03 * v);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                MeshOffset one = Run(m, -Ad, true, true);
                Assert.Equal("", Invariance.Difference(one.Result, Invariance.MappedBack(o.Result, s)));
                Assert.Equal(one.OffsetPointsChecked, o.OffsetPointsChecked);
                MeshOffset c1 = Run(m, -Ad, true, false), cs = Run(Invariance.Transformed(m, s), -Ad * s.Scale, true, false);
                Assert.Equal(c1.MissingPoints, cs.MissingPoints);
                Assert.Equal(c1.MissingDistance, cs.MissingDistance / s.Scale);
            }
        }

        [Fact]
        public void NodeLimit_KeepsTheFirstResult_AndTheReport()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset check = Run(m, -Ad, true, false), o = Run(m, -Ad, true, true, set: x => x.MaxStoredNodes = 1000);
            Assert.Equal("node limit", o.RefineRejectReason);
            Assert.Equal(check.MissingPoints, o.MissingPoints);
            Assert.Equal(check.MissingDistance, o.MissingDistance);
            Assert.Equal("", Invariance.Difference(check.Result, o.Result));
        }

        [Fact]
        public void TheFinerAndCoarserRuns_CarryTheCheck()
        {
            DMesh3 m = BlockWithPlate(0.2);
            // outward (round edges), the tolerance below the bound of the first grid: the finer run certifies and replaces it
            MeshOffset plain = Run(m, Ad, true, false);
            MeshOffset f = Run(m, Ad, true, false, set: x => { x.FallbackToFinerCell = true; x.BandTolerance = 0.2 * plain.BandDeviation; });
            Assert.True(f.FinerCellUsed);
            Assert.True(f.OffsetPointsChecked > 3 * plain.OffsetPointsChecked);      // about one per (finer) cell
            MeshOffset c = Run(m, -Ad, true, false, set: x => { x.AllowCoarserCell = true; x.MaxGridNodes = 100000; x.MaxStoredNodes = 20000; });
            Assert.True(c.CoarserCellUsed);
            Assert.True(c.OffsetPointsChecked > 0);
        }

        static DMesh3 Rotated(DMesh3 m, double angle)
        {
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle));
            return m;
        }

        // the sheet is back at half the cell, but with a larger band deviation than before: that round is not kept, and the next one refines the cells of its
        // uncertified triangles too, which certifies the whole result
        [Fact]
        public void ARoundWithAWorseBand_IsNotKept_AndItsUncertifiedCellsJoinTheNext()
        {
            DMesh3 m = Rotated(new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2), Box(1, 0.3, Z0, 3, 1.8, Z0 + 2 * Ad + 0.6 * H), ExactMeshBoolean.Operations.Union) is var u && u.Compute() ? u.Result : null, 50);
            MeshOffset check = Run(m, -Ad, true, false, set: x => x.BandTolerance = 0.09 * Ad), o = Run(m, -Ad, true, true, set: x => x.BandTolerance = 0.09 * Ad);
            Assert.False(check.BandCertified);
            Assert.True(check.MissingPoints > 100);
            Assert.Equal(4, o.MissingRefineFactor);
            Assert.Equal(0, o.MissingPoints);
            Assert.Equal("", o.RefineRejectReason);
            AssertClean(o);
        }

        static DMesh3 Cylinder(int slices) => new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 1, Slices = slices, NoSharedVertices = false }.Generate().MakeDMesh();
        static DMesh3 LBlock()
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 1), Box(1, 1, -1, 3, 3, 2), ExactMeshBoolean.Operations.Difference);
            Assert.True(u.Compute());
            return u.Result;
        }

        // The bound holds for every point of the offset surface, whatever mesh is given as the result: random points over the faces, the edges and the vertices of
        // the input that are on the offset surface are within it. The results here are the offset itself, moved, of another distance, and that of a part only
        [Theory]
        [InlineData(0, -1)] [InlineData(0, 1)] [InlineData(1, -1)] [InlineData(1, 1)] [InlineData(2, -1)] [InlineData(2, 1)]
        public void TheBound_HoldsForRandomPointsOfTheOffsetSurface(int shape, int sign)
        {
            DMesh3 m = Rotated(shape == 0 ? BlockWithPlate(0.4) : shape == 1 ? Cylinder(9) : LBlock(), 20);
            double d = sign * Ad;
            var tree = new DMeshAABBTree3(m, true);
            var random = new Random(7);
            var points = new List<Vector3d>();
            var tids = new List<int>(m.TriangleIndices());
            var eids = new List<int>(m.EdgeIndices());
            int faces = 0, edges = 0, vertices = 0;
            for (int i = 0; i < 24000; ++i) {
                int kind = i % 3;
                Vector3d p, n;
                if (kind == 0) {
                    int t = tids[random.Next(tids.Count)];
                    double u = random.NextDouble(), v = random.NextDouble();
                    if (u + v > 1) { u = 1 - u; v = 1 - v; }
                    p = m.GetTriBaryPoint(t, u, v, 1 - u - v); n = sign * m.GetTriNormal(t);
                } else {
                    Index2i ev = m.GetEdgeV(eids[random.Next(eids.Count)]);
                    double t = kind == 1 ? random.NextDouble() : 0;
                    p = (1 - t) * m.GetVertex(ev.a) + t * m.GetVertex(ev.b);
                    n = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                    if (kind == 1) { Vector3d e = (m.GetVertex(ev.b) - m.GetVertex(ev.a)).Normalized; n -= n.Dot(e) * e; }
                    n = n.Normalized;
                }
                Vector3d y = p + Ad * n;
                tree.FindNearestTriangle(y, out double sq);
                tree.FindNearestTriangle(p + (Ad + 0.02 * H) * n, out double deep);
                if (Math.Sqrt(sq) < Ad * (1 - 1e-12) || Math.Sqrt(deep) < Ad + 0.0101 * H || tree.IsInside(y) != d < 0) continue;
                points.Add(y);
                if (kind == 0) ++faces; else if (kind == 1) ++edges; else ++vertices;
            }
            Assert.True(faces > 1000);
            if (sign > 0) Assert.True(edges > 100 && vertices > 100);      // (inward only reflex edges have an arc: none on the cylinder)

            DMesh3 own = Run(m, d, true, false).Result, moved = new DMesh3(own), other = Run(m, 0.9 * d, true, false).Result;
            MeshTransforms.Translate(moved, new Vector3d(0.3 * H, 0.4 * H, -0.2 * H));
            DMesh3 part = Box(-0.5, -0.5, -0.5, 0.5, 0.5, 0.5);
            foreach (DMesh3 result in new[] { own, moved, other, part }) {
                MeshOffset.Cover cover = MeshOffset.cover_offset(m, tree, result, d, H, 0.5 * H, true, () => false);
                var rt = new DMeshAABBTree3(result, true);
                double worst = 0;
                foreach (Vector3d y in points) { rt.FindNearestTriangle(y, out double sq); worst = Math.Max(worst, Math.Sqrt(sq)); }
                Assert.True(worst <= cover.Bound, $"{worst} > {cover.Bound}");
                Assert.True(cover.Bound <= Math.Max(0.5 * H, worst) + H, $"{cover.Bound} against {worst}");       // and it is tight, within a cell
                foreach (Vector3d y in cover.Missing) {
                    tree.FindNearestTriangle(y, out double sq);
                    Assert.InRange(Math.Sqrt(sq), Ad * (1 - 2e-9), Ad * (1 + 2e-9));
                    Assert.Equal(d < 0, tree.IsInside(y));
                }
                if (result == part) Assert.True(cover.Missing.Count > 1000);
            }
        }

        // an offset much smaller than a patch: the centres of the first patches over the box are no points of it, but it lies in their balls
        [Fact]
        public void OffsetSmallerThanAPatch_IsNotOverlooked()
        {
            int k = 0;
            foreach (Vector3d w in new[] { new Vector3d(0.1, 0.11, 0.12), new Vector3d(0.15, 0.09, 0.13), new Vector3d(0.08, 0.17, 0.1), new Vector3d(0.2, 0.12, 0.09) }) {
                DMesh3 m = Rotated(Box(0, 0, 0, 2 * Ad + w.x * H, 2 * Ad + w.y * H, 2 * Ad + w.z * H), 30 * k++), far = Box(5, 5, 5, 6, 6, 6);
                Vector3d middle = m.CachedBounds.Center;
                MeshOffset.Cover cover = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), far, -Ad, H, 0.5 * H, true, () => false);
                new DMeshAABBTree3(far, true).FindNearestTriangle(middle, out double sq);
                Assert.True(cover.Missing.Count > 0);
                Assert.InRange(cover.Bound, Math.Sqrt(sq), Math.Sqrt(sq) + H);
            }
        }

        // needles and slits of no width in the triangulation do not break the cover: the same solid with an extra, degenerate, strip of triangles
        [Fact]
        public void NeedleTriangles_AreCovered()
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2);
            int e = m.EdgeIndices().First(i => m.GetEdgeV(i) is var v && m.GetVertex(v.a).Distance(m.GetVertex(v.b)) > 2.5);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo split, 0.5));
            Assert.Equal(MeshResult.Ok, m.SplitEdge(m.FindEdge(split.vNew, m.GetEdgeV(split.eNewBN).a == split.vNew ? m.GetEdgeV(split.eNewBN).b : m.GetEdgeV(split.eNewBN).a), out DMesh3.EdgeSplitInfo s2, 1e-13));
            foreach (double d in new[] { -Ad, Ad }) {
                MeshOffset o = Run(m, d, true, false);
                Assert.True(o.SurfaceComplete);
                Assert.True(o.BandCertified);
                Assert.Equal(0, o.MissingPoints);
            }
        }

        // the blocks of the parallel loop share out the patches and lose none: the same number for blocks of every size
        [Fact]
        public void Blocks_HoldEveryPatchOnce()
        {
            DMesh3 m = Rotated(LBlock(), 20), own = Run(m, Ad, true, false).Result;
            var tree = new DMeshAABBTree3(m, true);
            Func<double, MeshOffset.Cover> run = (block) => MeshOffset.cover_offset(m, tree, own, Ad, H, 0.5 * H, true, () => false, block);
            long whole = run(1e9).Patches;
            Assert.True(whole > 10000);
            foreach (double block in new[] { 1.0, 50, 512, 5000 }) Assert.Equal(whole, run(block).Patches);
        }

        // a hole in the result, and a tolerance that only its middle exceeds: a patch is covered only if all of its ball is within the tolerance, not its centre
        [Fact]
        public void HoleJustAboveTheTolerance_IsSeen()
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2), own = Run(m, Ad, true, false).Result;
            var tree = new DMeshAABBTree3(m, true);
            foreach (Vector2d q in new[] { new Vector2d(0.61, 1.13), new Vector2d(1.27, 0.83), new Vector2d(1.51, 1.42), new Vector2d(0.43, 0.52) }) {
                var y = new Vector3d(q.x, q.y, 2 + Ad);
                var holed = new DMesh3(own);
                int v = own.VertexIndices().OrderBy(i => own.GetVertex(i).DistanceSquared(y)).First();
                foreach (int t in own.VtxTrianglesItr(v).ToList()) holed.RemoveTriangle(t, true, false);
                var rt = new DMeshAABBTree3(holed, true);
                double widest = 0;
                for (int i = -100; i <= 100; ++i)
                    for (int j = -100; j <= 100; ++j) {
                        rt.FindNearestTriangle(own.GetVertex(v) + 0.015 * H * new Vector3d(i, j, 0), out double sq);
                        widest = Math.Max(widest, Math.Sqrt(sq));
                    }
                Assert.True(widest > 0.4 * H);
                MeshOffset.Cover cover = MeshOffset.cover_offset(m, tree, holed, Ad, H, 0.98 * widest, true, () => false);
                Assert.True(cover.Bound >= widest, $"{widest} > {cover.Bound}");
                Assert.True(cover.Missing.Count > 0);
            }
        }

        // the mesh with a dent of a cell around y, towards p
        static DMesh3 Dented(DMesh3 mesh, Vector3d y, Vector3d p)
        {
            var m = new DMesh3(mesh);
            Vector3d to = (p - y).Normalized;
            foreach (int v in mesh.VertexIndices()) {
                double t = m.GetVertex(v).Distance(y) / (1.9 * H);
                if (t < 1) m.SetVertex(v, m.GetVertex(v) + H * Math.Min(1, 2 * (1 - t)) * to);
            }
            return m;
        }

        // the round parts are covered by themselves, not only next to the faces: a dent in the middle of the sphere at a corner, or of the arc along an edge, also
        // where a needle of no width lies between the edge's two faces
        [Theory]
        [InlineData("corner")]
        [InlineData("edge")]
        [InlineData("edge with a needle")]
        public void DentInARoundPart_IsSeen(string where)
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2);
            DMesh3 result = Run(m, Ad, true, false).Result;
            Vector3d p = where == "corner" ? new Vector3d(2, 2, 2) : new Vector3d(2, 2, 1), y = p + Ad * (where == "corner" ? new Vector3d(1, 1, 1) : new Vector3d(1, 1, 0)).Normalized;
            if (where == "edge with a needle") {
                int e = m.EdgeIndices().First(i => { Vector3d c = m.GetEdgePoint(i, 0.5); return c.Distance(p) < 1e-9; });
                int t = m.GetEdgeT(e).a;
                Index3i tri = m.GetTriangle(t);
                Index2i ev = m.GetEdgeV(e);
                int c3 = IndexUtil.find_tri_other_vtx(ev.a, ev.b, tri), k = tri.a == c3 ? 0 : tri.b == c3 ? 1 : 2, a = tri[(k + 1) % 3], b = tri[(k + 2) % 3];
                Assert.Equal(MeshResult.Ok, m.RemoveTriangle(t, false, false));
                int q = m.AppendVertex(p);
                Assert.True(m.AppendTriangle(a, q, c3) >= 0 && m.AppendTriangle(q, b, c3) >= 0 && m.AppendTriangle(a, b, q) >= 0);
                Assert.True(m.IsClosed());
            }
            var tree = new DMeshAABBTree3(m, true);
            MeshOffset.Cover whole = MeshOffset.cover_offset(m, tree, result, Ad, H, 0.5 * H, true, () => false), dented = MeshOffset.cover_offset(m, tree, Dented(result, y, p), Ad, H, 0.5 * H, true, () => false);
            Assert.Equal(0.5 * H, whole.Bound);
            Assert.True(dented.Missing.Count > 0);
            Assert.True(dented.Missing.All(x => x.Distance(y) < 2 * H));
            Assert.InRange(dented.Bound, 0.6 * H, 1.8 * H);
        }

        // the pruned search finds the same cells as testing every fine cell
        [Fact]
        public void CrossedFineCells_AreThoseOfTheFullSearch()
        {
            DMesh3 m = Rotated(BlockWithPlate(0.4), 20);
            var tree = new DMeshAABBTree3(m, true);
            const int F = 8;
            double h = 4 * H, hf = h / F;
            var origin = new Vector3d(-2.01, -2.02, -2.03);
            var cache = new Dictionary<Vector3i, double>();
            Func<Vector3i, double> field = (n) => {
                if (cache.TryGetValue(n, out double val)) return val;
                Vector3d q = origin + hf * new Vector3d(n.x, n.y, n.z);
                tree.FindNearestTriangle(q, out double sq);
                return cache[n] = -Ad + (tree.IsInside(q) ? 1 : -1) * Math.Sqrt(sq);
            };
            int total = 0;
            for (int c = 0; c < 20 * 20 * 20; ++c) {
                var lo = new Vector3i(F * (c % 20), F * (c / 20 % 20), F * (c / 400));
                Vector3d mid = origin + hf * (new Vector3d(lo.x, lo.y, lo.z) + 0.5 * F * Vector3d.One);
                tree.FindNearestTriangle(mid, out double d2);
                if (Math.Abs(Math.Sqrt(d2) - Ad) > h) continue;
                var found = new List<Vector3i>();
                long evaluations = 0;
                MeshOffset.crossed_fine_cells(tree, field, origin, h, Ad, lo, F, F, found, ref evaluations);
                var full = new HashSet<Vector3i>();
                for (int o = 0; o < F * F * F; ++o) {
                    var fc = new Vector3i(lo.x + o % F, lo.y + o / F % F, lo.z + o / (F * F));
                    int inside = 0;
                    for (int q = 0; q < 8; ++q) if (field(new Vector3i(fc.x + (q & 1), fc.y + ((q >> 1) & 1), fc.z + (q >> 2))) > 0) ++inside;
                    if (inside > 0 && inside < 8) full.Add(fc);
                }
                Assert.True(full.SetEquals(found) && full.Count == found.Count);
                total += found.Count;
            }
            Assert.True(total > 1000);
        }

        // a face of the cell (0,0,0) at F = 4: the finer surface is hidden from the coarse grid if the corners agree and a node between them does not, or an edge has two crossings
        [Fact]
        public void HiddenCrossing_OnAFace()
        {
            const int F = 4;
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side)
                    foreach (int sign in new[] { 1, -1 }) {
                        int u = (axis + 1) % 3, v = (axis + 2) % 3;
                        Func<Func<int, int, bool>, bool> hidden = (inside) => {
                            Func<Vector3i, double> fine = (n) => (n[axis] == F * side && inside(n[u], n[v]) ? 1 : -1) * sign;
                            Func<Vector3i, double> coarse = (n) => fine(new Vector3i(F * n.x, F * n.y, F * n.z));
                            var cells = new List<Vector3i>();
                            for (int o = 0; o < F * F * F; ++o) cells.Add(new Vector3i(o % F, o / F % F, o / (F * F)));
                            return MeshOffset.hidden_crossing(coarse, fine, cells, Vector3i.Zero, axis, side, F);
                        };
                        Assert.False(hidden((a, b) => false));
                        Assert.False(hidden((a, b) => true));
                        Assert.False(hidden((a, b) => a < 2));                  // one line across: the corners see it
                        Assert.True(hidden((a, b) => a == 2 && b == 1));        // an island
                        Assert.True(hidden((a, b) => a == 2));                  // a strip between the corners
                        Assert.True(hidden((a, b) => a < 2 || (a == 3 && b == 0)));     // the corners see a line, one edge has more
                        Assert.True(hidden((a, b) => b < 2 || (b == 3 && a == F)));
                    }
        }

        // where the finer triangles do not survive the way back to a far position on any grid (hook), the coarse mesh is returned, with its report
        [Fact]
        public void NoCleanAttemptWithFinerCells_ReturnsTheCoarseMesh()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset check = Run(m, -Ad, true, false), o = Run(m, -Ad, true, true, set: x => x.ForceRetryForTests = true);
            Assert.Equal(4, o.Attempts);
            Assert.True(o.SelfIntersectionFree);
            Assert.Equal(check.MissingPoints, o.MissingPoints);
            Assert.Equal(1, o.MissingRefineFactor);
            Assert.Equal("", Invariance.Difference(check.Result, o.Result));
        }

        [Fact]
        public void Cancel_DuringTheCheck_IsCancelled()
        {
            DMesh3 m = BlockWithPlate(0.4);
            var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true };
            o.CancelF = () => o.PhaseMilliseconds.ContainsKey("missing");
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, o.ResultStatus);
            Assert.Null(o.Result);
            Assert.Equal(0, o.MissingPoints);
        }
    }
}
