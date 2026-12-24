using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2749: SmoothedHoleFill.RefineAndFair, the refined and faired triangulation in place of the remeshed fill
    public class SmoothedHoleFillFairTests
    {
        static readonly Vector3d Axes = new Vector3d(10, 9, 8);

        static SmoothedHoleFill Fill(DMesh3 m, EdgeLoop l, bool fair = true, bool inner = true)
            => new SmoothedHoleFill(m, l) { KeepSurroundings = false, TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(l), ConstrainToHoleInterior = inner, RefineAndFair = fair };

        static DMesh3 UnevenBox(int seed, out EdgeLoop loop) => SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out loop);

        // an ellipsoid with a hole: the surface that was removed is known everywhere
        static DMesh3 Ellipsoid(Vector3d towards, double size, out EdgeLoop loop)
        {
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 18, Radius = 1 }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            Vector3d c = towards.Normalized;
            foreach (int t in m.TriangleIndices().ToList()) if (m.GetTriCentroid(t).Distance(c) < size) m.RemoveTriangle(t, true, false);
            foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, m.GetVertex(v) * Axes);
            loop = new MeshBoundaryLoops(m).Loops.Single();
            return m;
        }

        // the mean distance of the triangles' centres to the ellipsoid (first order: the value of the implicit function over the length of its gradient)
        static double Deviation(DMesh3 m, IEnumerable<int> tris) => tris.Average(t => {
            Vector3d p = m.GetTriCentroid(t), q = p / Axes;
            return Math.Abs(q.LengthSquared - 1) / (2 * (q / Axes).Length);
        });

        static void SameMesh(DMesh3 a, DMesh3 b, Func<Vector3d, Vector3d> map = null)
        {
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            foreach (int t in a.TriangleIndices()) { Assert.Equal(a.GetTriangle(t), b.GetTriangle(t)); Assert.Equal(a.GetTriangleGroup(t), b.GetTriangleGroup(t)); }
            foreach (int v in a.VertexIndices()) Assert.Equal(map == null ? a.GetVertex(v) : map(a.GetVertex(v)), b.GetVertex(v));
            if (a.HasVertexNormals && map == null) foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertexNormal(v), b.GetVertexNormal(v));
        }

        // (no comparison with the remeshed fill: on such round shapes that one is often closer, on the holes of real models it was less often, see #2749)
        [Theory]
        [InlineData(1, 0.2, 0.3, 0.45)] [InlineData(0.2, 1, 0.1, 0.45)] [InlineData(0.3, 0.2, 1, 0.45)] [InlineData(1, 0.2, 0.3, 0.7)] [InlineData(0.2, 1, 0.1, 0.7)]
        public void TheFairing_BringsTheTriangulationToTheRemovedSurface(double x, double y, double z, double size)
        {
            DMesh3 b = Ellipsoid(new Vector3d(x, y, z), size, out EdgeLoop lb), c = Ellipsoid(new Vector3d(x, y, z), size, out EdgeLoop lc);
            SmoothedHoleFill fair = Fill(b, lb);
            var flat = new LiepaHoleFill(c, lc);
            Assert.True(fair.Apply() && flat.Apply());
            Assert.True(fair.RefinedAndFaired);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            double df = Deviation(b, fair.FillTriangles), dl = Deviation(c, flat.FillTriangles);
            Assert.True(df < 0.45 * dl, "triangulation " + dl + ", faired " + df);
            // about as fine as the mesh around it
            double edge = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(lc);
            foreach (int t in fair.FillTriangles) for (int j = 0; j < 3; ++j) Assert.True(b.GetTriVertex(t, j).Distance(b.GetTriVertex(t, (j + 1) % 3)) < 2.5 * edge);
        }

        // boxes with a hole across edges and corners, with uneven triangles: a clean mesh, the input as it was, and the outputs say what was added
        [Fact]
        public void TheFill_IsClean_AndLeavesTheInputAlone()
        {
            int faired = 0;
            for (int seed = 0; seed < 90; ++seed) {
                DMesh3 m;
                EdgeLoop l;
                try { m = UnevenBox(seed, out l); } catch (Exception) { continue; }     // (the removed triangles left no single hole)
                var input = new DMesh3(m);
                SmoothedHoleFill f = Fill(m, l);
                if (!f.Apply()) { SameMesh(input, m); Assert.False(f.RefinedAndFaired); continue; }
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                foreach (int t in input.TriangleIndices()) Assert.Equal(input.GetTriangle(t), m.GetTriangle(t));
                foreach (int v in input.VertexIndices()) Assert.Equal(input.GetVertex(v), m.GetVertex(v));
                Assert.Equal(m.TriangleIndices().Where(t => !input.IsTriangle(t)), f.FillTriangles.OrderBy(t => t));
                if (!f.RefinedAndFaired) continue;
                ++faired;
                Assert.Equal(m.VertexIndices().Where(v => !input.IsVertex(v)), f.FillVertices);
                Assert.NotEmpty(f.FillVertices);
                Assert.Equal(0, f.FlatTriangleCount);
                Assert.Single(f.FillTriangles.Select(t => m.GetTriangleGroup(t)).Distinct());
                Assert.False(f.RestoreIncomplete);
            }
            Assert.True(faired > 40, "faired " + faired);
        }

        // where the option has nothing to replace (the fill has no new vertices, or there is none), or its fill is given up, the result is the one without it, bit for bit
        [Theory]
        [InlineData(1, false)] [InlineData(4, false)] [InlineData(8, false)] [InlineData(14, false)] [InlineData(34, false)]        // no new vertices
        [InlineData(10, true)] [InlineData(13, true)] [InlineData(16, true)] [InlineData(20, true)] [InlineData(38, true)]          // given up
        [InlineData(11, true)] [InlineData(33, true)] [InlineData(50, true)] [InlineData(208, true)] [InlineData(1198, true)] [InlineData(2314, true)]                                // given up, and a triangle of both fills has the same id
        public void WhereItMakesNoFill_NothingChanges(int seed, bool newVertices)
        {
            DMesh3 a = UnevenBox(seed, out EdgeLoop la), b = UnevenBox(seed, out EdgeLoop lb);
            foreach (DMesh3 m in new[] { a, b }) { m.EnableVertexNormals(Vector3f.AxisZ); MeshNormals.QuickCompute(m); }
            SmoothedHoleFill off = Fill(a, la, false), on = Fill(b, lb);
            Assert.True(off.Apply() && on.Apply());
            Assert.False(on.RefinedAndFaired);
            Assert.Equal(newVertices, off.FillVertices.Length > 0);
            SameMesh(a, b);
            Assert.Equal(off.FillTriangles, on.FillTriangles);
            Assert.Equal(off.FillVertices, on.FillVertices);
            Assert.Equal(off.AttemptCount, on.AttemptCount);
            Assert.False(on.RestoreIncomplete);
            Assert.Equal(lb.Edges, lb.Vertices.Select((v, i) => b.FindEdge(v, lb.Vertices[(i + 1) % lb.Vertices.Length])));
        }

        // an offset, the default mode and a loop of three vertices are not the inner fill
        [Fact]
        public void OtherFills_AreAsWithoutIt()
        {
            for (int k = 0; k < 3; ++k) {
                DMesh3 a = k == 2 ? OneTriangleOut(out EdgeLoop la) : Ellipsoid(Vector3d.AxisX, 0.45, out la), b = k == 2 ? OneTriangleOut(out EdgeLoop lb) : Ellipsoid(Vector3d.AxisX, 0.45, out lb);
                SmoothedHoleFill off = Fill(a, la, false, k != 1), on = Fill(b, lb, true, k != 1);
                if (k == 1) { off.VolumeGuard = on.VolumeGuard = 0; off.FallBackToConstrained = on.FallBackToConstrained = false; }
                if (k == 0) { off.OffsetDirection = on.OffsetDirection = Vector3d.AxisX; off.OffsetDistance = on.OffsetDistance = 1; }
                Assert.True(off.Apply() && on.Apply());
                Assert.False(on.RefinedAndFaired);
                SameMesh(a, b);
            }
        }

        static DMesh3 OneTriangleOut(out EdgeLoop loop)
        {
            DMesh3 m = Ellipsoid(Vector3d.AxisX, 0.45, out loop);
            Assert.True(new LiepaHoleFill(m, loop).Apply());
            m.RemoveTriangle(m.TriangleIndices().First(), true, false);
            loop = new MeshBoundaryLoops(m).Loops.Single();
            Assert.Equal(3, loop.Vertices.Length);
            return m;
        }

        // the default mode where it falls back to the inner fill
        [Fact]
        public void TheFallbackOfTheDefaultMode_UsesIt()
        {
            int used = 0;
            foreach (int seed in new[] { 73, 190, 265, 303, 352, 1057, 1187, 39, 349, 370, 1010, 1246, 2, 3, 6 }) {
                DMesh3 m = UnevenBox(seed, out EdgeLoop l), n = UnevenBox(seed, out EdgeLoop ln);
                SmoothedHoleFill f = Fill(m, l, true, false), inner = Fill(n, ln);
                inner.declineSlivers = true;
                Assert.True(f.Apply() && inner.Apply());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                Assert.True(f.ConstrainedFallbackUsed || f.VolumeGuardRetried);
                Assert.Equal(inner.RefinedAndFaired, f.RefinedAndFaired);
                if (f.RefinedAndFaired) ++used;
            }
            Assert.True(used >= 3, "used " + used);
        }

        [Fact]
        public void TheNormals_FitTheNewFill()
        {
            DMesh3 m = Ellipsoid(Vector3d.AxisX, 0.45, out EdgeLoop l);
            m.EnableVertexNormals(Vector3f.AxisZ);          // (deliberately wrong, so a change outside the loop shows)
            var input = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, l);
            Assert.True(f.Apply() && f.RefinedAndFaired);
            var changed = new HashSet<int>(f.FillVertices.Concat(l.Vertices));
            foreach (int v in m.VertexIndices())
                Assert.Equal(changed.Contains(v) ? (Vector3f)MeshNormals.QuickCompute(m, v) : input.GetVertexNormal(v), m.GetVertexNormal(v));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().SelectMany(s => new[] { new object[] { s.Name, -1 }, new object[] { s.Name, 2 }, new object[] { s.Name, 15 } });

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariantUnderSimilarities(string name, int seed)
        {
            Similarity s = Similarity.ByName(name);
            EdgeLoop la, lb;
            DMesh3 a = seed < 0 ? Ellipsoid(Vector3d.AxisX, 0.45, out la) : UnevenBox(seed, out la), b = seed < 0 ? Ellipsoid(Vector3d.AxisX, 0.45, out lb) : UnevenBox(seed, out lb);
            double edge = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(la);
            foreach (int v in b.VertexIndices().ToList()) b.SetVertex(v, s.Apply(b.GetVertex(v)));
            SmoothedHoleFill fa = Fill(a, la), fb = Fill(b, lb);
            fb.TargetEdgeLength = s.ApplyLength(edge);
            Assert.True(fa.Apply() && fb.Apply());
            Assert.True(fa.RefinedAndFaired && fb.RefinedAndFaired);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            if (s.Name.StartsWith("scale 2^") || s.Name == "identity") SameMesh(a, b, s.Apply);
            else if (seed < 0) {        // (on the boxes the edge that the triangulation follows can change with the rounding)
                double k = s.ApplyLength(1), area = fa.FillTriangles.Sum(t => a.GetTriArea(t));
                Assert.InRange(fb.FillTriangles.Sum(t => b.GetTriArea(t)) / (k * k), 0.98 * area, 1.02 * area);
            }
        }

        // one instance for a second hole, and the same fill from a new instance
        [Fact]
        public void AnInstanceUsedAgain_FillsTheNewHole()
        {
            DMesh3 a = UnevenBox(2, out EdgeLoop la), b = Ellipsoid(Vector3d.AxisY, 0.45, out EdgeLoop lb), b2 = Ellipsoid(Vector3d.AxisY, 0.45, out EdgeLoop lb2), c = UnevenBox(1, out EdgeLoop lc);
            SmoothedHoleFill f = Fill(a, la);
            Assert.True(f.Apply() && f.RefinedAndFaired);
            f.Mesh = b; f.FillLoop = lb; f.TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(lb);
            Assert.True(f.Apply() && f.RefinedAndFaired);
            Assert.True(Fill(b2, lb2).Apply());
            SameMesh(b2, b);
            f.Mesh = c; f.FillLoop = lc; f.TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(lc);
            Assert.True(f.Apply());
            Assert.False(f.RefinedAndFaired);
        }

        // a fill with flat triangles is replaced by one without: the count is that of the new one
        [Theory]
        [InlineData(21)] [InlineData(207)] [InlineData(470)]
        public void TheFlatTriangles_AreCountedInTheNewFill(int seed)
        {
            DMesh3 a = UnevenBox(seed, out EdgeLoop la), b = UnevenBox(seed, out EdgeLoop lb);
            SmoothedHoleFill off = Fill(a, la, false), on = Fill(b, lb);
            off.mendSlivers = on.mendSlivers = false;
            Assert.True(off.Apply() && on.Apply() && on.RefinedAndFaired);
            Assert.True(off.FlatTriangleCount > 0);
            Assert.Equal(0, on.FlatTriangleCount);
        }

        // intersections that the input has next to the hole are not the fill's
        [Fact]
        public void AnInputThatCrossesItself_NextToTheHole_IsStillFaired()
        {
            DMesh3 m = Ellipsoid(Vector3d.AxisX, 0.45, out EdgeLoop l);
            Vector3d p = m.GetVertex(l.Vertices[0]), c = new Vector3d(p.x, 1.12 * p.y, 1.12 * p.z);
            const double r = 0.7;
            int a = m.AppendVertex(c + new Vector3d(r, 0, 0)), b = m.AppendVertex(c + new Vector3d(-r, r, 0)), d = m.AppendVertex(c + new Vector3d(-r, -r, r)), e = m.AppendVertex(c + new Vector3d(-r, -r, -r));
            m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, e); m.AppendTriangle(a, e, b); m.AppendTriangle(b, e, d);
            int before = MeshRepairMetrics.SelfIntersections(m);
            Assert.True(before > 0);
            SmoothedHoleFill f = Fill(m, l);
            Assert.True(f.Apply() && f.RefinedAndFaired);
            Assert.Equal(before, MeshRepairMetrics.SelfIntersections(m));
        }

        // --- the refinement and fairing itself (HoleFillFairing)

        static HoleFillFairing Fairing(DMesh3 m, EdgeLoop l, out bool ok, out int[] flat)
        {
            var t = new LiepaHoleFill(m, l) { CheckFill = false };
            Assert.True(t.Apply());
            flat = t.FillTriangles;
            var f = new HoleFillFairing();
            ok = f.Apply(m, l.Vertices, flat);
            return f;
        }

        // what makes a fill unsound, computed here on its own
        static string Unsound(DMesh3 m, int[] tris)
        {
            double fold = 0;
            foreach (int t in tris) foreach (int nb in m.TriTrianglesItr(t)) if (nb >= 0) fold = Math.Max(fold, Vector3d.AngleD(m.GetTriNormal(t), m.GetTriNormal(nb)));
            var set = new HashSet<int>(tris);
            return (fold > 160.001 ? "fold " : "") + (MeshRepairMetrics.SelfIntersectionPairs(m).Any(p => set.Contains(p.a) || set.Contains(p.b)) ? "cut " : "") + (tris.Any(t => m.GetTriArea(t) == 0) ? "flat " : "");
        }

        // the vertices go only a part of the way (or not at all, the last three), where all of it folds the fill or drives it into the mesh
        [Theory]
        [InlineData(49)] [InlineData(100)] [InlineData(205)] [InlineData(17490)] [InlineData(20892)] [InlineData(255)] [InlineData(474)] [InlineData(553)] [InlineData(2173)] [InlineData(79)] [InlineData(253)] [InlineData(2404)]
        public void WhereTheSmoothSurfaceIsNotSound_TheVerticesGoBack(int seed)
        {
            DMesh3 m = UnevenBox(seed, out EdgeLoop l);
            HoleFillFairing f = Fairing(m, l, out bool ok, out _);
            Assert.True(ok);
            Assert.InRange(f.StepBacks, 1, 11);
            Assert.Equal("", Unsound(m, f.FillTriangles));
            if (seed == 79 || seed == 253 || seed == 2404) Assert.All(f.Steps, s => Assert.Equal(0, s));
            else Assert.Contains(f.Steps, s => s > 0);
        }

        // not sound on the triangulation either: refused
        [Theory]
        [InlineData(1138)] [InlineData(1168)] [InlineData(1198)] [InlineData(1417)] [InlineData(703)] [InlineData(487)]
        public void AFillThatDoesNotGetSound_IsRefused(int seed)
        {
            DMesh3 m = UnevenBox(seed, out EdgeLoop l);
            HoleFillFairing f = Fairing(m, l, out bool ok, out _);
            Assert.False(ok);
            Assert.NotEmpty(f.FillVertices);
            Assert.NotEqual("", Unsound(m, f.FillTriangles));
        }

        // a small part of the mesh sits where the smooth surface would be, and above the triangulation: only the vertices near it go back
        [Fact]
        public void APartInTheWay_IsAvoided()
        {
            DMesh3 free = Ellipsoid(Vector3d.AxisX, 0.7, out EdgeLoop lf), m = Ellipsoid(Vector3d.AxisX, 0.7, out EdgeLoop l);
            HoleFillFairing f0 = Fairing(free, lf, out bool ok0, out int[] flat);
            Assert.True(ok0);
            Assert.Equal(0, f0.StepBacks);
            Assert.All(f0.Steps, s => Assert.Equal(1, s));
            // (where the smooth surface is highest)
            Vector3d top = f0.FillVertices.Select(v => free.GetVertex(v)).OrderByDescending(p => p.x).First();
            Assert.True(top.x > l.Vertices.Max(v => m.GetVertex(v).x) + 0.5);
            const double r = 0.3;
            int a = m.AppendVertex(top + new Vector3d(r, 0, 0)), b = m.AppendVertex(top + new Vector3d(-r, r, 0)), c = m.AppendVertex(top + new Vector3d(-r, -r, r)), d = m.AppendVertex(top + new Vector3d(-r, -r, -r));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); m.AppendTriangle(a, d, b); m.AppendTriangle(b, d, c);
            HoleFillFairing f = Fairing(m, l, out bool ok, out _);
            Assert.True(ok);
            Assert.True(f.StepBacks > 0);
            Assert.Equal("", Unsound(m, f.FillTriangles));
            Assert.Contains(f.Steps, s => s < 1);
            Assert.True(f.Steps.Average() > 0.3, "mean step " + f.Steps.Average());
            // the step changes gradually from vertex to vertex
            var step = f.FillVertices.Select((v, i) => (v, s: f.Steps[i])).ToDictionary(x => x.v, x => x.s);
            foreach (int v in f.FillVertices) foreach (int w in m.VtxVerticesItr(v)) if (step.ContainsKey(w)) Assert.True(step[v] <= 1.5 * step[w] + 0.1, step[v] + " next to " + step[w]);
        }

        // a triangle of three points on one side of the loop, too short to be split: the vertices that move cannot mend it
        [Fact]
        public void AFlatTriangleOfTheLoop_IsRefused()
        {
            foreach (double y in new[] { 0.0, -1e-9, -0.4 }) {         // (the short edge at the corner in line with the side, nearly so, or bent)
                var m = new DMesh3();
                Vector3d[] hole = { new Vector3d(0, 0, 0), new Vector3d(5.8, y, 0), new Vector3d(6, 0, 0), new Vector3d(6, 6, 0), new Vector3d(0, 6, 0) };
                Vector3d mid = new Vector3d(3, 3, 0);
                foreach (Vector3d p in hole) m.AppendVertex(p);
                foreach (Vector3d p in hole) m.AppendVertex(mid + 2 * (p - mid));
                for (int i = 0; i < 5; ++i) { int k = (i + 1) % 5; m.AppendTriangle(5 + i, 5 + k, k); m.AppendTriangle(5 + i, k, i); }
                int[] fan = { m.AppendTriangle(0, 1, 2), m.AppendTriangle(0, 2, 3), m.AppendTriangle(0, 3, 4) };
                Assert.All(fan, t => Assert.True(t >= 0));
                var f = new HoleFillFairing();
                Assert.Equal(y < -0.1, f.Apply(m, new[] { 0, 1, 2, 3, 4 }, fan));
                Assert.NotEmpty(f.FillVertices);
            }
        }

        // the refinement does not move the surface: the area of the triangulation, piece by piece on it, and no edge much longer than the ones of the loop
        [Fact]
        public void TheRefinement_StaysOnTheTriangulation()
        {
            int refined = 0;
            for (int seed = 0; seed < 150; ++seed) {
                DMesh3 m;
                EdgeLoop l;
                try { m = UnevenBox(seed, out l); } catch (Exception) { continue; }     // (the removed triangles left no single hole)
                var t = new LiepaHoleFill(m, l) { CheckFill = false };
                if (!t.Apply()) continue;
                double area = t.FillTriangles.Sum(x => m.GetTriArea(x));
                var fill = new HashSet<int>(t.FillTriangles);
                var added = new List<int>();
                Assert.True(new HoleFillFairing().Refine(m, l.Vertices, fill, added));
                Assert.Equal(t.FillTriangles.Length + 2 * added.Count, fill.Count);
                Assert.InRange(fill.Sum(x => m.GetTriArea(x)), area * (1 - 1e-9), area * (1 + 1e-9));
                if (added.Count > 0) ++refined;
            }
            Assert.True(refined > 60, "refined " + refined);
        }

        [Fact]
        public void AFillWithTooManyTriangles_IsRefused()
        {
            DMesh3 m = Ellipsoid(Vector3d.AxisX, 0.7, out EdgeLoop l), n = new DMesh3(m);
            HoleFillFairing f = Fairing(m, l, out bool ok, out int[] flat);
            Assert.True(ok);
            int size = f.FillTriangles.Length;
            foreach (int cap in new[] { size, flat.Length + 1 }) {
                var c = new DMesh3(n);
                var t = new LiepaHoleFill(c, new MeshBoundaryLoops(c).Loops.Single()) { CheckFill = false };
                Assert.True(t.Apply());
                Assert.Equal(cap == size, new HoleFillFairing { MaxFillTriangles = cap }.Apply(c, t.FillLoop.Vertices, t.FillTriangles));
            }
        }

        // far from the origin the solve is as accurate as near it
        [Fact]
        public void FarFromTheOrigin_TheFillIsTheSame()
        {
            var far = new Vector3d(1 << 22, -(1 << 23), 1 << 10);
            DMesh3 a = Ellipsoid(Vector3d.AxisX, 0.7, out EdgeLoop la), b = Ellipsoid(Vector3d.AxisX, 0.7, out EdgeLoop lb);
            foreach (DMesh3 m in new[] { a, b }) foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, (Vector3d)(Vector3f)m.GetVertex(v));     // (few bits, so that the shift is exact)
            foreach (int v in b.VertexIndices().ToList()) b.SetVertex(v, b.GetVertex(v) + far);
            HoleFillFairing fa = Fairing(a, la, out bool oka, out _), fb = Fairing(b, lb, out bool okb, out _);
            Assert.True(oka && okb);
            Assert.Equal(fa.FillVertices, fb.FillVertices);
            double worst = fa.FillVertices.Max(v => (b.GetVertex(v) - far).Distance(a.GetVertex(v)));
            Assert.True(worst < 1e-7, "worst " + worst);
        }
    }
}
