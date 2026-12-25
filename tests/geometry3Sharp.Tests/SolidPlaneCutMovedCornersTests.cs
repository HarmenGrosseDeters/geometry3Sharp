using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3922: MeshPlaneCut joins points of the cut that are closer than 1e-6 of the diagonal, which moved corners of an earlier cut face without a word
    public class SolidPlaneCutMovedCornersTests
    {
        static readonly Vector3d O = Vector3d.Zero;

        // a prism along y over a convex outline in xz
        static DMesh3 Prism(double length, params Vector2d[] outline)
        {
            var mesh = new DMesh3();
            int n = outline.Length;
            foreach (double y in new[] { 0, length })
                foreach (Vector2d p in outline)
                    mesh.AppendVertex(new Vector3d(p.x, y, p.y));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                mesh.AppendTriangle(i, n + i, n + j);
                mesh.AppendTriangle(i, n + j, j);
                if (i > 1) {
                    mesh.AppendTriangle(0, i - 1, i);
                    mesh.AppendTriangle(n, n + i, n + i - 1);
                }
            }
            if (Invariance.Volume(mesh) < 0)
                mesh.ReverseOrientation();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            return mesh;
        }

        // the largest distance from a point of points to the nearest vertex of the half
        static double Missed(DMesh3 half, IEnumerable<Vector3d> points)
            => points.Max(p => half.VertexIndices().Min(v => half.GetVertex(v).Distance(p)));

        static SolidPlaneCut Cut(DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            var cut = new SolidPlaneCut(mesh, origin, normal);
            Assert.True(cut.Compute(), cut.Error);
            return cut;
        }

        // a chamfer much narrower than 1e-6 of the diagonal, cut across: all triangles are long, so nothing has to be moved
        [Theory]
        [InlineData(0, 1, 0)]
        [InlineData(0.1, 1, 0.2)]
        public void ANarrowChamferCutAcross_KeepsItsCorners(double nx, double ny, double nz)
        {
            const double w = 5e-5;
            DMesh3 bar = Prism(300, new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 80 - w), new Vector2d(100 - w, 80), new Vector2d(0, 80));
            var n = new Vector3d(nx, ny, nz).Normalized;
            var on = new Vector3d(50, 140, 40);
            string[] first = null;
            foreach (Similarity f in Similarity.All()) {
                DMesh3 mesh = Invariance.Transformed(bar, f);
                if (MeshRobustRepair.NotCleanReason(mesh) != "")        // (the chamfer is lost in the rounding)
                    continue;
                var cut = new SolidPlaneCut(mesh, f.Apply(on), f.ApplyDirection(n));
                var expected = new[] { new Vector2d(100, 80 - w), new Vector2d(100 - w, 80) }.Select(p => f.Apply(new Vector3d(p.x, on.y - ((p.x - on.x) * n.x + (p.y - on.z) * n.z) / n.y, p.y))).ToArray();
                for (int run = 0; run < 2; ++run) {
                    Assert.True(cut.Compute(), f + ": " + cut.Error);
                    Assert.True(cut.CutFacesMatch);
                    Assert.False(cut.IsExact);
                    Assert.Equal(0, cut.LargestMove);
                    foreach (DMesh3 half in new[] { cut.Kept, cut.Removed }) {
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(half));
                        Assert.True(half.IsClosed() && Invariance.AllFinite(half));
                        Assert.InRange(Missed(half, expected), 0, 0.01 * f.ApplyLength(w) + 4 * MathUtil.Epsilon * f.Apply(on).MaxAbs);
                    }
                }
                if (f.IsExact) {
                    string[] now = new[] { cut.Kept, cut.Removed }.SelectMany(m => m.VertexIndices().Select(v => (m.GetVertex(v) / f.Scale).ToString("R"))
                        .Concat(m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()))).ToArray();
                    if (first != null && f.Translation == O && f.Rotation.Equals(Matrix3d.Identity))
                        Assert.Equal(first, now);
                    first = first ?? now;
                }
            }
            Assert.NotNull(first);
        }

        // the sheared box of the report, cut at z = 100 and y = 100, then beside the corner x = 250 of the first cut face. Removed is a rod whose ends are smaller
        // than the smallest triangle of a clean solid, so the short edges must go: the move is named
        // (other diagonals: the halves are joined in different ways, so their cut faces do not fit)
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void APlaneBesideACornerOfAnEarlierCut_NamesTheMove(bool otherDiagonals)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(O, new Vector3d(200, 200, 200))) }.Generate().MakeDMesh();
            foreach (int v in box.VertexIndices()) {
                Vector3d p = box.GetVertex(v);
                box.SetVertex(v, new Vector3d(p.x + 0.5 * p.z, p.y, p.z));
            }
            if (otherDiagonals)
                box = Prism(200, new Vector2d(0, 0), new Vector2d(200, 0), new Vector2d(300, 200), new Vector2d(100, 200));
            SolidPlaneCut z = Cut(box, new Vector3d(0, 0, 100), Vector3d.AxisZ), y = Cut(z.Kept, new Vector3d(0, 100, 0), Vector3d.AxisY);
            Assert.Equal((0.0, 0.0), (z.LargestMove, y.LargestMove));
            const double d = 1e-4;
            double diagonal = y.Kept.CachedBounds.DiagonalLength;
            var x = new SolidPlaneCut(y.Kept, new Vector3d(250 - d, 0, 0), Vector3d.AxisX);
            for (int run = 0; run < 2; ++run) {
                Assert.True(x.Compute(), x.Error);
                Assert.Equal((!otherDiagonals, false), (x.CutFacesMatch, x.IsExact));
                // (the corners of the cut face are all sharp: how far the farthest is from what is left)
                var corners = new[] { 0.0, 100.0 }.SelectMany(q => new[] { new Vector3d(250 - d, q, 100), new Vector3d(250 - d, q, 100 - 2 * d) }).ToArray();
                double missed = Math.Max(Missed(x.Kept, corners), Missed(x.Removed, corners));
                Assert.InRange(x.LargestMove, missed * (1 - 1e-6), 1e-6 * diagonal * 1.001);
                Assert.True(missed > 1e-5);
            }

            // farther beside the corner, and through it, nothing moves
            foreach (double far in new[] { 1e-1, 0 })
                Assert.Equal(0, Cut(y.Kept, new Vector3d(250 - far, 0, 0), Vector3d.AxisX).LargestMove);

            // the fast way fails, and then the exact way too, or not
            if (!otherDiagonals) {
                var refused = new SolidPlaneCut(z.Kept, new Vector3d(250 - d, 0, 0), Vector3d.AxisX);
                Assert.False(refused.Compute());
                Assert.True(double.IsNaN(refused.LargestMove));
                SolidPlaneCut exact = Cut(z.Kept, new Vector3d(250 - 0.01 * d, 0, 0), Vector3d.AxisX);
                Assert.True(exact.IsExact && double.IsNaN(exact.LargestMove));
            }
        }

        // planes a tiny distance beside a corner of boxes, sheared and cut before: no point of the outline is farther from its half than LargestMove says
        [Fact]
        public void PlanesBesideACorner_NoCornerMovesFartherThanNamed()
        {
            int moved = 0, still = 0;
            for (int seed = 0; seed < 400; ++seed) {
                var random = new Random(seed);
                Vector3d Direction() => new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized;
                DMesh3 mesh = SolidPlaneCutSeamTests.Box(100, 80 + 40 * random.NextDouble(), 90, O, 0);
                double shear = random.NextDouble() - 0.5;
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(v);
                    mesh.SetVertex(v, new Vector3d(p.x + shear * p.z, p.y + 0.3 * shear * p.x, p.z));
                }
                if (seed % 2 == 0)
                    mesh = Cut(mesh, mesh.CachedBounds.Center + 10 * Direction(), Direction()).Kept;
                double diagonal = mesh.CachedBounds.DiagonalLength;
                Vector3d n = seed % 3 == 0 ? Vector3d.AxisX : Direction();
                int[] ids = mesh.VertexIndices().ToArray();
                Vector3d on = mesh.GetVertex(ids[random.Next(ids.Length)]) + n * (random.Next(2) * 2 - 1) * diagonal * Math.Pow(10, -9 + 4 * random.NextDouble());
                var cut = new SolidPlaneCut(mesh, on, n);
                if (!cut.Compute() || cut.IsExact)
                    continue;
                double missed = 0;
                foreach (int side in new[] { 1, -1 }) {
                    DMesh3 half = side == 1 ? cut.Kept : cut.Removed;
                    var points = new List<Vector3d>();
                    foreach (int eid in mesh.EdgeIndices()) {
                        Index2i t = mesh.GetEdgeT(eid);
                        if (mesh.GetTriNormal(t.a).Dot(mesh.GetTriNormal(t.b)) > 1 - 1e-9)       // (inside a flat face)
                            continue;
                        Index2i ev = mesh.GetEdgeV(eid);
                        Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
                        double fa = side * (a - on).Dot(n), fb = side * (b - on).Dot(n);
                        if (fa * fb < 0)
                            points.Add(a + fa / (fa - fb) * (b - a));
                        if (fa < 0)
                            points.Add(a);
                        if (fb < 0)
                            points.Add(b);
                    }
                    if (half.TriangleCount > 0)
                        missed = Math.Max(missed, Missed(half, points));
                }
                Assert.True(missed <= cut.LargestMove + 1e-12 * diagonal, "seed " + seed + ": " + missed + " of " + cut.LargestMove);
                Assert.InRange(cut.LargestMove, 0, 3e-6 * diagonal);
                if (cut.LargestMove > 0)
                    ++moved;
                else
                    ++still;
            }
            Assert.True(moved > 50 && still > 50, moved + " moved, " + still + " not");
        }

        // the layer above the plane counts as empty, and the other half is cut alone
        [Fact]
        public void ANarrowChamferCutAtItsEnd_NamesTheMove()
        {
            const double w = 5e-5, at = 300 - 1e-9;
            DMesh3 bar = Prism(300, new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 80 - w), new Vector2d(100 - w, 80), new Vector2d(0, 80));
            SolidPlaneCut cut = Cut(bar, new Vector3d(50, at, 40), -Vector3d.AxisY);
            Assert.Equal((SolidPlaneCut.HalfKind.Empty, SolidPlaneCut.HalfKind.Solid, false), (cut.KeptKind, cut.RemovedKind, cut.IsExact));
            double missed = Missed(cut.Removed, new[] { new Vector3d(100, at, 80 - w), new Vector3d(100 - w, at, 80) });
            Assert.InRange(missed, w, 2 * w);
            Assert.InRange(cut.LargestMove, missed * (1 - 1e-6), 2 * w);
            // (nothing is returned that has moved)
            cut.ComputeRemoved = false;
            Assert.True(cut.Compute());
            Assert.Equal((0, 0.0), (cut.Kept.TriangleCount, cut.LargestMove));
        }

        // the layer above the plane counts as empty. The other half is clean with its corners in place, so the attempt that joins them is not taken for it (review of PR 4062)
        [Fact]
        public void AHalfThatIsCleanInPlace_IsKept()
        {
            double[] v = {
                0, 0, 0,
                100, 17.25049282761779, 0,
                62.977352928601334, 62.268274041548565, 36.05957180060512,
                0, 142.69189035431407, 36.05957180060512,
                85.28651725560555, 157.4042348964173, 36.05957180060512,
                100, 159.94238318193186, 36.05957180060512,
                109.05337497642361, 49.03879412637619, 36.05957180060512,
                10.490435434632522, 14.18435106801809, 36.05957180060512,
                11.648344300428326, 0, 36.05957180060512,
                67.08700667902666, 9.563442477347348, 36.05957180060512,
                111.64834430042833, 17.25049282761779, 36.05957180060512,
                71.58215341086708, 10.338877441914375, 36.05957180060512 };
            int[] t = { 7, 3, 0, 9, 8, 1, 2, 3, 7, 2, 10, 6, 2, 4, 3, 4, 0, 3, 4, 1, 0, 5, 1, 4, 6, 1, 5, 2, 7, 8, 2, 8, 9, 2, 9, 11, 8, 0, 1, 8, 7, 0, 2, 11, 10, 2, 6, 5, 10, 1, 6, 2, 5, 4, 11, 1, 10, 11, 9, 1 };
            var mesh = new DMesh3();
            for (int i = 0; i < v.Length; i += 3)
                mesh.AppendVertex(new Vector3d(v[i], v[i + 1], v[i + 2]));
            for (int i = 0; i < t.Length; i += 3)
                mesh.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            SolidPlaneCut cut = Cut(mesh, new Vector3d(109.05337497642361, 49.03879412637619, 36.05957178958164), Vector3d.AxisZ);
            Assert.Equal((0.0, false), (cut.LargestMove, cut.IsExact));
        }

        // no point on the plane for an edge with an end that is not finite: no new vertex that is not finite, the finite ones stay on their side
        [Theory]
        [InlineData(double.NaN)] [InlineData(double.PositiveInfinity)] [InlineData(double.NegativeInfinity)]
        public void AnEdgeWithAnEndThatIsNotFinite_IsNotSplit(double bad)
        {
            DMesh3 box = SolidPlaneCutSeamTests.Box(10, 10, 10, O, 0);
            int corner = box.VertexIndices().First(v => box.GetVertex(v).x > 0);
            box.SetVertex(corner, new Vector3d(bad, 5, 5));
            int max = box.MaxVertexID;
            var cut = new MeshPlaneCut(box, O, Vector3d.AxisX);
            Assert.True(cut.Cut());
            foreach (int v in box.VertexIndices())
                Assert.True(v == corner || (box.GetVertex(v).IsFinite && box.GetVertex(v).x <= 0 && (v < max || box.GetVertex(v).x == 0)));
        }

        [Fact]
        public void LargestMove_IsUnknownForTheExactWayAndAfterAFailure()
        {
            DMesh3 box = SolidPlaneCutSeamTests.Box(10, 10, 10, O, 0);
            var cut = new SolidPlaneCut(box, O, Vector3d.AxisZ);
            Assert.True(double.IsNaN(cut.LargestMove));
            Assert.True(cut.Compute());
            Assert.Equal(0, cut.LargestMove);
            cut.SkipFastPath = true;
            Assert.True(cut.Compute() && cut.IsExact);
            Assert.True(double.IsNaN(cut.LargestMove));
            cut.SkipFastPath = false;
            Assert.True(cut.Compute());
            box.RemoveTriangle(box.TriangleIndices().First());
            Assert.False(cut.Compute());
            Assert.True(double.IsNaN(cut.LargestMove));
        }

        // the collapse in several steps: the distance is counted from where each point was at first
        [Fact]
        public void LargestCollapseMove_AddsUpOverSteps()
        {
            // (an edge rounded off with a radius much smaller than the length that is joined)
            const double r = 5e-5;
            Vector2d[] arc = Enumerable.Range(0, 7).Select(i => new Vector2d(100 - r + r * Math.Cos(i * Math.PI / 12), 80 - r + r * Math.Sin(i * Math.PI / 12))).ToArray();
            DMesh3 ridge = Prism(200, new[] { O.xy, new Vector2d(100, 0) }.Concat(arc).Concat(new[] { new Vector2d(0, 80) }).ToArray());
            foreach (bool collapse in new[] { true, false }) for (int seed = 0; seed < 20; ++seed) {
                // (the order of the edges decides which points are joined first)
                var random = new Random(seed);
                var mesh = new DMesh3();
                foreach (int v in ridge.VertexIndices())
                    mesh.AppendVertex(ridge.GetVertex(v));
                foreach (int t in ridge.TriangleIndices().OrderBy(t => random.Next()).ToArray())
                    mesh.AppendTriangle(ridge.GetTriangle(t));
                var cut = new MeshPlaneCut(mesh, new Vector3d(0, 70, 0), Vector3d.AxisY) { CollapseDegenerateEdgesOnCut = collapse };
                Assert.True(cut.Cut());
                Assert.True(cut.HasShortCutEdges);
Vector3d[] points = arc.Select(p => new Vector3d(p.x, 70, p.y)).ToArray();
                double missed = Missed(mesh, points);
                if (collapse)
                    Assert.InRange(cut.LargestCollapseMove, missed * (1 - 1e-9), missed * (1 + 1e-9));
                else
                    Assert.Equal((0.0, true), (cut.LargestCollapseMove, missed < 1e-12));
                Assert.Equal(collapse, missed > 0.5 * r);
            }
        }

        // #3930 F02: the edges that a split makes to a corner beside the plane were joined too, where that corner is as near: the cap was left open. In all frames
        [Fact]
        public void ABevelCutAtItsWidthAboveTheBase_IsClosed()
        {
            const double w = 1e-6;
            DMesh3 bar = Prism(1, new Vector2d(0, 1), O.xy, new Vector2d(w, 0), new Vector2d(1, 0), new Vector2d(1, 1));
            int cuts = 0;
            foreach (Similarity f in Similarity.All()) {
                DMesh3 mesh = Invariance.Transformed(bar, f);
                if (MeshRobustRepair.NotCleanReason(mesh) != "" || MathUtil.Epsilon * f.Translation.MaxAbs > 0.01 * f.ApplyLength(w))      // (the bevel is lost in the rounding)
                    continue;
                foreach (double h in new[] { 0.3 * w, w, 1.6 * w }) {
                    var cut = new MeshPlaneCut(new DMesh3(mesh), f.Apply(new Vector3d(0.5, h, 0.5)), f.ApplyDirection(Vector3d.AxisY));
                    Assert.True(cut.Cut());
                    Assert.False(cut.FoundOpenSpans, f + " " + h);
                    cut.FillHoles();
                    Assert.True(cut.Mesh.IsClosed(), f + " " + h);
                    // (the corners below the plane are where they were)
                    Assert.InRange(Missed(cut.Mesh, new[] { O, new Vector3d(1, 0, 0), new Vector3d(1, 0, 1), new Vector3d(0, 0, 1) }.Select(f.Apply)), 0, 0);
                    ++cuts;
                }
            }
            Assert.InRange(cuts, 9, 1000);
        }

        // #3930 F03: a vertex without triangles is no part of the solid; F11: a negative volume is no thin solid
        [Fact]
        public void LooseVerticesAreLeftOut_AndANegativeVolumeIsNamed()
        {
            DMesh3 box = SolidPlaneCutSeamTests.Box(2, 2, 2, O, 0), inside = SolidPlaneCutSeamTests.Box(2.5, 1.8, 1.8, new Vector3d(0.35, 0, 0), 0);
            var loose = new DMesh3(box);
            loose.AppendVertex(new Vector3d(double.NaN, 0, 0));
            loose.AppendVertex(new Vector3d(50, 50, 50));
            foreach (bool exact in new[] { false, true }) {
                var cut = new SolidPlaneCut(loose, O, Vector3d.AxisZ) { SkipFastPath = exact };
                Assert.True(cut.Compute(), cut.Error);
                foreach (DMesh3 half in new[] { cut.Kept, cut.Removed })
                    Assert.True(Invariance.AllFinite(half) && half.VertexIndices().All(v => half.GetVtxEdgeCount(v) > 0));
            }
            Assert.Equal(box.VertexCount + 2, loose.VertexCount);

            inside.ReverseOrientation();
            new MeshEditor(box).AppendMesh(inside);
            var refused = new SolidPlaneCut(box, O, Vector3d.AxisZ);
            Assert.False(refused.Compute());
            Assert.Equal(SolidPlaneCut.CutStatus.InconsistentOrientation, refused.Status);
            Assert.Contains("negative", refused.Error);
        }
    }
}
