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
            m.EnableVertexNormals(Vector3f.AxisZ);          // (deliberately wrong, so any change to an old vertex shows)
            var input = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, l);
            Assert.True(f.Apply() && f.RefinedAndFaired);
            Assert.NotEmpty(f.FillVertices);
            var added = new HashSet<int>(f.FillVertices);
            foreach (int v in m.VertexIndices()) {
                if (added.Contains(v)) {
                    Vector3f actual = m.GetVertexNormal(v);
                    Vector3f expected = (Vector3f)MeshNormals.QuickCompute(m, v);
                    Assert.True(actual.IsFinite && actual.Length > 0.99f);
                    Assert.True(actual.Dot(expected) > 0.99f);
                } else {
                    Assert.Equal(input.GetVertexNormal(v), m.GetVertexNormal(v));
                }
            }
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

        [Fact]
        public void SmoothedHoleFillToAttributeBaker_BottomFaceHole_ProducesOutwardNormalsAndOpenAO()
        {
            // Subdivided unit cube [0,1]^3 with outward unit normals (exact (0,-1,0) on y = 0):
            var gen = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 7
            };
            DMesh3 high = gen.Generate().MakeDMesh();
            Assert.True(high.HasVertexNormals);

            var toRemove = new List<int>();
            foreach (int tid in high.TriangleIndices()) {
                Vector3d c = high.GetTriCentroid(tid);
                if (Math.Abs(c.y) < 1e-6 && c.x > 1.0 / 6.0 && c.x < 5.0 / 6.0 && c.z > 1.0 / 6.0 && c.z < 5.0 / 6.0)
                    toRemove.Add(tid);
            }
            Assert.Equal(32, toRemove.Count);
            foreach (int tid in toRemove)
                high.RemoveTriangle(tid);

            var oldNormals = new Dictionary<int, Vector3f>();
            foreach (int v in high.VertexIndices())
                oldNormals[v] = high.GetVertexNormal(v);

            var loops = new MeshBoundaryLoops(high);
            Assert.Equal(1, loops.Count);

            var filler = new SmoothedHoleFill(high, loops[0]);
            Assert.True(filler.Apply());
            Assert.False(filler.SmoothingFailed);
            Assert.True(high.IsClosed());
            Assert.NotEmpty(filler.FillVertices);

            var fillSet = new HashSet<int>(filler.FillVertices);
            foreach (int v in high.VertexIndices()) {
                Vector3f n = high.GetVertexNormal(v);
                Assert.True(n.IsFinite && Math.Abs(n.Length - 1.0f) < 1e-3f);
                if (fillSet.Contains(v))
                    Assert.True(n.y < -0.95f, $"Expected outward -Y normal on new vertex {v}, got {n}");
                else if (oldNormals.TryGetValue(v, out Vector3f oldN))
                    Assert.Equal(oldN, n);
            }

            // UV-mapped low-poly quad on y = 0 facing outward -Y:
            var low = new DMesh3(MeshComponents.VertexNormals | MeshComponents.VertexUVs);
            int l0 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(0, 0) });
            int l1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(1, 0) });
            int l2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 1)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(1, 1) });
            int l3 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 1)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(0, 1) });
            low.AppendTriangle(l0, l1, l2);
            low.AppendTriangle(l0, l2, l3);

            var baker = new MeshAttributeBaker {
                HighPoly = high,
                LowPoly = low,
                Width = 16,
                Height = 16,
                DilationPixels = 0,
                AoMaxDistance = 1.5,
                Channels = BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion
            };
            Assert.True(baker.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);

            int px = 8 * 16 + 8;
            float ny = baker.ObjectSpaceNormals[px * 3 + 1];
            float ao = baker.AmbientOcclusion[px];
            Assert.True(ny < -0.9f && ao > 0.9f,
                $"Expected outward normal (0,-1,0) and open AO=1.0 on filled bottom face, got normal.y={ny}, AO={ao}");
        }

        static DMesh3 SlantedOpenCube(int edgeVertices, bool withNormals, Vector3f sentinel, out Vector3d planeOrigin, out Vector3d planeNormal, out Quaterniond rot)
        {
            rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, -1).Normalized, 37.0);
            planeNormal = (rot * Vector3d.AxisZ).Normalized;
            planeOrigin = rot * new Vector3d(0.5, 0.5, 1.0);

            DMesh3 m;
            if (edgeVertices <= 2) {
                m = new TrivialBox3Generator {
                    Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                    NoSharedVertices = false
                }.Generate().MakeDMesh();
                foreach (int tid in m.TriangleIndices().ToList())
                    if (m.GetTriCentroid(tid).z > 0.99)
                        m.RemoveTriangle(tid);
            } else {
                m = new GridBox3Generator {
                    Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                    EdgeVertices = edgeVertices
                }.Generate().MakeDMesh();
                double step = 1.0 / (edgeVertices - 1);
                foreach (int tid in m.TriangleIndices().ToList()) {
                    Vector3d c = m.GetTriCentroid(tid);
                    if (Math.Abs(c.z - 1.0) < 1e-6 && c.x > step && c.x < 1.0 - step && c.y > step && c.y < 1.0 - step)
                        m.RemoveTriangle(tid);
                }
            }

            if (!withNormals)
                m = new DMesh3(m, false, MeshComponents.None);
            else {
                m.EnableVertexNormals(sentinel);
                foreach (int v in m.VertexIndices())
                    m.SetVertexNormal(v, sentinel);
            }

            foreach (int v in m.VertexIndices().ToList())
                m.SetVertex(v, rot * m.GetVertex(v));
            return m;
        }

        [Fact]
        public void HoleFillers_SlantedFace_SetFilledSurfaceNormalsAndPreserveOldNormals()
        {
            Vector3f sentinel = new Vector3f(0.26726124f, 0.5345225f, 0.8017837f);

            // 1. SimpleHoleFiller on a slanted face
            {
                DMesh3 m = SlantedOpenCube(2, true, sentinel, out _, out Vector3d nSlant, out _);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                var filler = new SimpleHoleFiller(m, new MeshBoundaryLoops(m)[0]);
                Assert.True(filler.Fill());
                Assert.True(m.IsClosed());
                Assert.True(filler.NewVertex != DMesh3.InvalidID);
                Vector3f actual = m.GetVertexNormal(filler.NewVertex);
                Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-4f);
                Assert.True(actual.Dot((Vector3f)nSlant) > 0.999f, $"SimpleHoleFiller normal {actual} vs {nSlant}");
                foreach (int v in oldVerts)
                    Assert.Equal(sentinel, m.GetVertexNormal(v));
            }

            // 2. SmoothedHoleFill (constrained, unconstrained, and offset) on a slanted face
            foreach (int mode in new[] { 0, 1, 2 }) {
                DMesh3 m = SlantedOpenCube(7, true, sentinel, out _, out Vector3d nSlant, out _);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                EdgeLoop loop = new MeshBoundaryLoops(m)[0];
                var filler = new SmoothedHoleFill(m, loop) {
                    ConstrainToHoleInterior = (mode == 0),
                    KeepSurroundings = (mode == 0),
                    OffsetDistance = (mode == 2) ? 0.05 : 0.0,
                    OffsetDirection = nSlant
                };
                Assert.True(filler.Apply());
                Assert.True(m.IsClosed());
                Assert.NotEmpty(filler.FillVertices);
                var addedSet = new HashSet<int>(filler.FillVertices);
                foreach (int v in filler.FillVertices) {
                    Vector3f actual = m.GetVertexNormal(v);
                    Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                    Vector3f local = (Vector3f)MeshNormals.QuickCompute(m, v);
                    Assert.True(actual.Dot(local) > 0.95f, $"SmoothedHoleFill(mode={mode}) normal {actual} vs local {local}");
                    if (mode < 2)
                        Assert.True(actual.Dot((Vector3f)nSlant) > 0.98f, $"SmoothedHoleFill(mode={mode}) normal {actual} vs {nSlant}");
                }
                foreach (int v in oldVerts)
                    if (m.IsVertex(v) && !addedSet.Contains(v))
                        Assert.Equal(sentinel, m.GetVertexNormal(v));
            }

            // 3. BiharmonicHoleFill on a slanted face
            {
                DMesh3 m = SlantedOpenCube(7, true, sentinel, out _, out Vector3d nSlant, out _);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                var filler = new BiharmonicHoleFill(m, new MeshBoundaryLoops(m)[0]);
                Assert.True(filler.Apply());
                Assert.True(m.IsClosed());
                Assert.NotEmpty(filler.FillVertices);
                foreach (int v in filler.FillVertices) {
                    Vector3f actual = m.GetVertexNormal(v);
                    Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                    Assert.True(actual.Dot((Vector3f)nSlant) > 0.98f, $"BiharmonicHoleFill normal {actual} vs {nSlant}");
                }
                foreach (int v in oldVerts)
                    Assert.Equal(sentinel, m.GetVertexNormal(v));
            }

            // 4. HoleFillFairing (via LiepaHoleFill) on a slanted face
            {
                DMesh3 m = SlantedOpenCube(7, true, sentinel, out _, out Vector3d nSlant, out _);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                EdgeLoop loop = new MeshBoundaryLoops(m)[0];
                var liepa = new LiepaHoleFill(m, loop) { CheckFill = false };
                Assert.True(liepa.Apply());
                var fairing = new HoleFillFairing();
                Assert.True(fairing.Apply(m, loop.Vertices, liepa.FillTriangles));
                Assert.True(m.IsClosed());
                Assert.NotEmpty(fairing.FillVertices);
                foreach (int v in fairing.FillVertices) {
                    Vector3f actual = m.GetVertexNormal(v);
                    Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                    Assert.True(actual.Dot((Vector3f)nSlant) > 0.98f, $"HoleFillFairing normal {actual} vs {nSlant}");
                }
                foreach (int v in oldVerts)
                    Assert.Equal(sentinel, m.GetVertexNormal(v));
            }

            // 5. MinimalHoleFill when BackPropropagate splits an existing diagonal (creates interior FillVertex)
            {
                DMesh3 m = new DMesh3(MeshComponents.VertexNormals);
                Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, -1).Normalized, 37.0);
                Vector3d nSlant = (rot * Vector3d.AxisZ).Normalized;
                foreach (Vector3d p in new[] {
                    new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 4, 0),
                    new Vector3d(0, 4, 0), new Vector3d(1, 1, -2), new Vector3d(3, 3, -2)
                }) {
                    m.AppendVertex(new NewVertexInfo(rot * p) { bHaveN = true, n = sentinel });
                }
                // Two pyramids meeting along diagonal 1-3 so MinimalHoleFill's diagonal collides with base edge 1-3:
                foreach (var t in new[] {
                    new Index3i(1, 4, 3), new Index3i(1, 0, 4), new Index3i(3, 4, 0),
                    new Index3i(3, 5, 1), new Index3i(3, 2, 5), new Index3i(1, 5, 2)
                })
                    Assert.True(m.AppendTriangle(t) >= 0);
                // Add an extra triangle on edge 0-2 outside so BOTH diagonals 1-3 and 0-2 exist in base mesh:
                int apex = m.AppendVertex(new NewVertexInfo(rot * new Vector3d(2, 2, -4)) { bHaveN = true, n = sentinel });
                Assert.True(m.AppendTriangle(0, 2, apex) >= 0);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                EdgeLoop hole = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Length == 4);
                var minimal = new MinimalHoleFill(m, hole) { CheckFill = false };
                Assert.True(minimal.Apply());
                Assert.NotEmpty(minimal.FillVertices);
                foreach (int v in minimal.FillVertices) {
                    Vector3f actual = m.GetVertexNormal(v);
                    Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                    Assert.True(actual.Dot((Vector3f)nSlant) > 0.99f, $"MinimalHoleFill normal {actual} vs {nSlant}");
                }
                foreach (int v in oldVerts)
                    Assert.Equal(sentinel, m.GetVertexNormal(v));
            }

            // 6. PlanarSpansFiller on a slanted face
            {
                DMesh3 m = SlantedOpenCube(2, true, sentinel, out Vector3d planePt, out Vector3d nSlant, out _);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                EdgeLoop loop = new MeshBoundaryLoops(m)[0];
                var spanA = new EdgeSpan(m, new[] { loop.Vertices[0], loop.Vertices[1], loop.Vertices[2] }, new[] { loop.Edges[0], loop.Edges[1] }, true);
                var spanB = new EdgeSpan(m, new[] { loop.Vertices[2], loop.Vertices[3], loop.Vertices[0] }, new[] { loop.Edges[2], loop.Edges[3] }, true);
                var filler = new PlanarSpansFiller(m, new List<EdgeSpan> { spanA, spanB }) {
                    MergeFillBoundary = false,
                    FillTargetEdgeLen = 0.4
                };
                filler.SetPlane(planePt, nSlant);
                Assert.True(filler.Fill());
                int newCount = 0;
                foreach (int v in m.VertexIndices()) {
                    if (oldVerts.Contains(v)) {
                        Assert.Equal(sentinel, m.GetVertexNormal(v));
                    } else {
                        ++newCount;
                        Vector3f actual = m.GetVertexNormal(v);
                        Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                        Assert.True(Math.Abs(actual.Dot((Vector3f)nSlant)) > 0.999f, $"PlanarSpansFiller normal {actual} vs {nSlant}");
                    }
                }
                Assert.True(newCount > 4);
            }

            // 7. MeshLoopClosure (Close and CloseStraight) on a slanted opening
            foreach (bool straight in new[] { false, true }) {
                DMesh3 m = SlantedOpenCube(2, true, sentinel, out Vector3d planePt, out Vector3d nSlant, out _);
                var oldVerts = new HashSet<int>(m.VertexIndices());
                EdgeLoop loop = new MeshBoundaryLoops(m)[0];
                Vector3d targetPt = planePt + 0.3 * nSlant;
                var frame = new Frame3f((Vector3f)targetPt, (Vector3f)nSlant, 1);
                var closure = new MeshLoopClosure(m, loop) { FlatClosePlane = frame };
                if (straight)
                    Assert.True(closure.CloseStraight());
                else
                    Assert.True(closure.Close());
                Assert.True(m.IsClosed());
                int newCount = 0;
                foreach (int v in m.VertexIndices()) {
                    if (oldVerts.Contains(v)) {
                        Assert.Equal(sentinel, m.GetVertexNormal(v));
                    } else {
                        ++newCount;
                        Vector3f actual = m.GetVertexNormal(v);
                        Vector3f local = (Vector3f)MeshNormals.QuickCompute(m, v);
                        Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                        Assert.True(actual.Dot(local) > 0.9f, $"MeshLoopClosure(straight={straight}) normal {actual} vs local {local}");
                    }
                }
                Assert.True(newCount > 0);
            }

            // 8. MeshPlaneCut.FillHoles on a slanted plane cut
            {
                var gen = new TrivialBox3Generator {
                    Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                    NoSharedVertices = false
                };
                DMesh3 m = gen.Generate().MakeDMesh();
                Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, -1).Normalized, 37.0);
                Vector3d nSlant = (rot * Vector3d.AxisZ).Normalized;
                foreach (int v in m.VertexIndices().ToList())
                    m.SetVertex(v, rot * m.GetVertex(v));
                m.EnableVertexNormals(sentinel);
                foreach (int v in m.VertexIndices())
                    m.SetVertexNormal(v, sentinel);

                var cut = new MeshPlaneCut(m, rot * new Vector3d(0.5, 0.5, 0.5), nSlant);
                Assert.True(cut.Cut());
                var preFillVerts = new HashSet<int>(m.VertexIndices());
                var preFillNormals = preFillVerts.ToDictionary(v => v, v => m.GetVertexNormal(v));
                Assert.True(cut.FillHoles());
                Assert.True(m.IsClosed());
                int newCount = 0;
                foreach (int v in m.VertexIndices()) {
                    if (preFillNormals.TryGetValue(v, out Vector3f oldN)) {
                        Assert.Equal(oldN, m.GetVertexNormal(v));
                    } else {
                        ++newCount;
                        Vector3f actual = m.GetVertexNormal(v);
                        Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                        Assert.True(actual.Dot((Vector3f)nSlant) > 0.999f, $"MeshPlaneCut normal {actual} vs {nSlant}");
                    }
                }
                Assert.True(newCount > 0);
            }
        }

        [Fact]
        public void HoleFillers_MeshWithoutNormals_LeaveVertexNormalsDisabled()
        {
            // SimpleHoleFiller
            {
                DMesh3 m = SlantedOpenCube(2, false, Vector3f.Zero, out _, out _, out _);
                Assert.False(m.HasVertexNormals);
                Assert.True(new SimpleHoleFiller(m, new MeshBoundaryLoops(m)[0]).Fill());
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }

            // MinimalHoleFill
            {
                DMesh3 m = SlantedOpenCube(2, false, Vector3f.Zero, out _, out _, out _);
                Assert.True(new MinimalHoleFill(m, new MeshBoundaryLoops(m)[0]).Apply());
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }

            // SmoothedHoleFill
            {
                DMesh3 m = SlantedOpenCube(7, false, Vector3f.Zero, out _, out _, out _);
                Assert.True(new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]).Apply());
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }

            // BiharmonicHoleFill
            {
                DMesh3 m = SlantedOpenCube(7, false, Vector3f.Zero, out _, out _, out _);
                Assert.True(new BiharmonicHoleFill(m, new MeshBoundaryLoops(m)[0]).Apply());
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }

            // HoleFillFairing
            {
                DMesh3 m = SlantedOpenCube(7, false, Vector3f.Zero, out _, out _, out _);
                EdgeLoop loop = new MeshBoundaryLoops(m)[0];
                var liepa = new LiepaHoleFill(m, loop) { CheckFill = false };
                Assert.True(liepa.Apply());
                Assert.True(new HoleFillFairing().Apply(m, loop.Vertices, liepa.FillTriangles));
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }

            // PlanarSpansFiller
            {
                DMesh3 m = SlantedOpenCube(2, false, Vector3f.Zero, out Vector3d planePt, out Vector3d nSlant, out _);
                EdgeLoop loop = new MeshBoundaryLoops(m)[0];
                var spanA = new EdgeSpan(m, new[] { loop.Vertices[0], loop.Vertices[1], loop.Vertices[2] }, new[] { loop.Edges[0], loop.Edges[1] }, true);
                var spanB = new EdgeSpan(m, new[] { loop.Vertices[2], loop.Vertices[3], loop.Vertices[0] }, new[] { loop.Edges[2], loop.Edges[3] }, true);
                var filler = new PlanarSpansFiller(m, new List<EdgeSpan> { spanA, spanB }) { MergeFillBoundary = false, FillTargetEdgeLen = 0.5 };
                filler.SetPlane(planePt, nSlant);
                Assert.True(filler.Fill());
                Assert.False(m.HasVertexNormals);
            }

            // MeshLoopClosure
            {
                DMesh3 m = SlantedOpenCube(2, false, Vector3f.Zero, out Vector3d planePt, out Vector3d nSlant, out _);
                var closure = new MeshLoopClosure(m, new MeshBoundaryLoops(m)[0]) {
                    FlatClosePlane = new Frame3f((Vector3f)(planePt + 0.3 * nSlant), (Vector3f)nSlant, 1)
                };
                Assert.True(closure.CloseStraight());
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }

            // MeshPlaneCut
            {
                DMesh3 m = new DMesh3(new TrivialBox3Generator {
                    Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                    NoSharedVertices = false
                }.Generate().MakeDMesh(), false, MeshComponents.None);
                var cut = new MeshPlaneCut(m, new Vector3d(0.5, 0.5, 0.5), Vector3d.AxisZ);
                Assert.True(cut.Cut());
                Assert.True(cut.FillHoles());
                Assert.False(m.HasVertexNormals);
                Assert.True(m.IsClosed());
            }
        }

        [Fact]
        public void HoleFillNormals_PowerOfTwoScaleInvarianceAndDeterminism()
        {
            Vector3f sentinel = Vector3f.AxisX;
            DMesh3 baseMesh = SlantedOpenCube(2, true, sentinel, out _, out _, out _);

            Vector3f RunSimple(double scale)
            {
                var m = new DMesh3(baseMesh);
                foreach (int v in m.VertexIndices().ToList())
                    m.SetVertex(v, m.GetVertex(v) * scale);
                var filler = new SimpleHoleFiller(m, new MeshBoundaryLoops(m)[0]);
                Assert.True(filler.Fill());
                return m.GetVertexNormal(filler.NewVertex);
            }

            Vector3f n1 = RunSimple(1.0);
            Assert.Equal(n1, RunSimple(1.0));
            foreach (double scale in new[] { 1.0 / 1024.0, 1.0 / 16.0, 16.0, 1024.0, 1048576.0 })
                Assert.Equal(n1, RunSimple(scale));
        }
    }
}
