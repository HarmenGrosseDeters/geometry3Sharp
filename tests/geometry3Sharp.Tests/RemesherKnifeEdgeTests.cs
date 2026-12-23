using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.KeepNarrowGaps on knife edges (#2229): where two sides meet at less than about 26 degrees, the edge stays where it is </summary>
    public class RemesherKnifeEdgeTests
    {
        static DMesh3 Sphere(int n = 12) => new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh();

        // a disc with a common rim (x^2 / a^2 + y^2 = 1) under a shallow vault and over one bottom times as high; the rim is the ring of the last 2 * np ids
        static DMesh3 Lens(double height, double bottom = 1, double a = 1, int rings = 8, int np = 32)
        {
            var m = new DMesh3();
            int[,] id = new int[2, rings * np + 1];
            for (int side = 0; side < 2; ++side) {
                double h = side == 0 ? height : -bottom * height;
                id[side, 0] = m.AppendVertex(new Vector3d(0, 0, h));
                for (int i = 1; i <= rings; ++i) for (int k = 0; k < np; ++k) {
                    double s = i / (double)rings, phi = 2 * Math.PI * (k + 0.5 * (i % 2)) / np;
                    id[side, 1 + (i - 1) * np + k] = side == 1 && i == rings ? id[0, 1 + (i - 1) * np + k]
                        : m.AppendVertex(new Vector3d(a * s * Math.Cos(phi), s * Math.Sin(phi), i == rings ? 0 : h * (1 - s * s)));
                }
            }
            for (int side = 0; side < 2; ++side) {
                int at(int i, int k) => id[side, i == 0 ? 0 : 1 + (i - 1) * np + (k + np) % np];
                void tri(int u, int v, int w) { if (side == 0) m.AppendTriangle(u, v, w); else m.AppendTriangle(u, w, v); }
                for (int k = 0; k < np; ++k) tri(at(0, 0), at(1, k), at(1, k + 1));
                for (int i = 1; i < rings; ++i) for (int k = 0; k < np; ++k) {
                    int odd = i % 2;
                    tri(at(i, k), at(i + 1, k), odd == 1 ? at(i + 1, k + 1) : at(i, k + 1));
                    tri(at(i, k + 1), odd == 1 ? at(i, k) : at(i + 1, k), at(i + 1, k + 1));
                }
            }
            Assert.True(m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly));
            return m;
        }

        // a long wedge of 2 x 1 with a square back, whose sides meet at the given angle in the edge x = 0
        static DMesh3 Wedge(double degrees, int n = 8)
        {
            double h = Math.Tan(degrees / 2 * MathUtil.Deg2Rad);
            var m = new DMesh3();
            var id = new int[2, n + 1, n + 1];
            for (int side = 0; side < 2; ++side) for (int i = 0; i <= n; ++i) for (int j = 0; j <= n; ++j)
                id[side, i, j] = side == 1 && i == 0 ? id[0, i, j] : m.AppendVertex(new Vector3d(i / (double)n, 2 * j / (double)n - 1, (side == 0 ? h : -h) * i / n));
            void quad(int u, int v, int w, int x) { if (u != v) m.AppendTriangle(u, v, w); if (w != x) m.AppendTriangle(u, w, x); }
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
                quad(id[0, i, j], id[0, i + 1, j], id[0, i + 1, j + 1], id[0, i, j + 1]);
                quad(id[1, i, j], id[1, i, j + 1], id[1, i + 1, j + 1], id[1, i + 1, j]);
            }
            for (int k = 0; k < n; ++k) {
                quad(id[1, n, k], id[1, n, k + 1], id[0, n, k + 1], id[0, n, k]);
                quad(id[1, k, 0], id[1, k + 1, 0], id[0, k + 1, 0], id[0, k, 0]);
                quad(id[0, k, n], id[0, k + 1, n], id[1, k + 1, n], id[1, k, n]);
            }
            Assert.True(m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly) && Volume(m) > 0);
            return m;
        }

        static DMesh3 Run(DMesh3 input, double edge, bool project = false, int passes = 7, bool parallel = false, Action<Remesher> set = null)
        {
            var m = new DMesh3(input);
            var r = new Remesher(m) { SmoothSpeedT = 0.5, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            if (project) r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(edge);
            set?.Invoke(r);
            for (int k = 0; k < passes; ++k) r.BasicRemeshPass();
            return m;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static int[] KnifeVertices(DMesh3 m) => m.VertexIndices().Where(v => Remesher.on_knife_edge(m, v)).ToArray();

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [InlineData(1e-3, 1, 1)]
        [InlineData(0.01, 1, 1)]
        [InlineData(0.03, 1, 1)]
        [InlineData(0.01, 0.02, 1)]
        [InlineData(0.01, 1, 3)]
        public void FlatLens_KeepsItsRim(double height, double bottom, double a)
        {
            DMesh3 input = Lens(height, bottom, a);
            foreach (double edge in new[] { 0.12, 0.17, 0.25 }) foreach (bool project in new[] { false, true }) {
                DMesh3 m = Run(input, edge, project);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                Assert.InRange(Volume(m) / Volume(input), 0.9, 1.05);
                Assert.True(m.CachedBounds.MaxDim > 0.97 * input.CachedBounds.MaxDim);
            }
        }

        [Fact]
        public void OnlyTheRimOfALensIsAKnifeEdge()
        {
            DMesh3 lens = Lens(0.05);
            Assert.Equal(lens.VertexIndices().Where(v => lens.GetVertex(v).z == 0), KnifeVertices(lens));
            // (products of four edge lengths leave the range of double here)
            foreach (double scale in new[] { Math.Pow(2, -400), Math.Pow(2, 300) }) {
                DMesh3 scaled = new DMesh3(lens);
                foreach (int v in scaled.VertexIndices()) scaled.SetVertex(v, scale * scaled.GetVertex(v));
                Assert.Equal(KnifeVertices(lens), KnifeVertices(scaled));
            }
            Assert.Empty(KnifeVertices(Lens(1)));
            Assert.Empty(KnifeVertices(Sphere()));
        }

        [Theory]
        [InlineData(20, true)]
        [InlineData(25, true)]
        [InlineData(27, false)]
        [InlineData(60, false)]
        [InlineData(90, false)]
        public void SidesMeetBelowTwentySixDegrees(double degrees, bool knife)
        {
            DMesh3 m = Wedge(degrees);
            int[] edge = m.VertexIndices().Where(v => m.GetVertex(v).x == 0).ToArray();
            Assert.True(edge.Length >= 6);
            Assert.Equal(knife ? edge.Where(v => Math.Abs(m.GetVertex(v).y) < 1) : new int[0], KnifeVertices(m).Where(v => Math.Abs(m.GetVertex(v).y) < 1));
        }

        // the quick test compares with the first triangle only: a square end between two opposite sides must not hide them, in any order
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void QuickTest_SeesTwoOppositeSides(int first)
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { Vector3d.Zero, new Vector3d(1, 0, 0.05), new Vector3d(1, 0, -0.05), Vector3d.AxisY }) m.AppendVertex(p);
            var tris = new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2) };
            for (int k = 0; k < 3; ++k) m.AppendTriangle(tris[(first + k) % 3]);
            var fan = new Remesher.NormalFan(m, 0);
            Assert.Equal(MeshNormals.QuickCompute(m, 0), fan.Normal);
            Assert.False(fan.IsFlat);
            Assert.True(new Remesher.NormalFan(Sphere(), 5).IsFlat);
        }

        // two sides that meet at 23 degrees, each 79 degrees from the end between them: with the end as the first triangle all of them face its way, but not each other's
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void SidesOverlap_WithTheEndBetweenThemFirst(int first)
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { Vector3d.Zero, new Vector3d(1, 0, 0.05), new Vector3d(1, 0, -0.05), new Vector3d(-4, 1, 0) }) m.AppendVertex(p);
            var tris = new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2) };
            for (int k = 0; k < 3; ++k) m.AppendTriangle(tris[(first + k) % 3]);
            Vector3d end = m.GetTriNormal((3 - first) % 3), a = m.GetTriNormal((4 - first) % 3), b = m.GetTriNormal((5 - first) % 3);
            Assert.InRange(end.AngleD(a), 73, 89);
            Assert.InRange(end.AngleD(b), 73, 89);
            Assert.True(a.AngleD(b) > 155);
            Assert.True(Remesher.sides_overlap(m, 0));
        }

        static DMesh3 GridBox(Vector3d center, Vector3d half, int n) => new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();

        // without held edges: a vertex on a crease only moves along it, a corner stays, so smoothing leaves the box as it is
        [Fact]
        public void Smoothing_DoesNotLeaveTheFacesOfABox()
        {
            DMesh3 input = GridBox(Vector3d.Zero, new Vector3d(1, 0.7, 0.5), 9);
            var rnd = new Random(3);
            foreach (int v in input.VertexIndices()) {      // (uneven, each vertex within its faces)
                Vector3d p = input.GetVertex(v);
                double shift(double x, double half) => Math.Abs(Math.Abs(x) - half) < 1e-9 ? 0 : 0.08 * half * (rnd.NextDouble() - 0.5);
                input.SetVertex(v, p + new Vector3d(shift(p.x, 1), shift(p.y, 0.7), shift(p.z, 0.5)));
            }
            DMesh3 m = Run(input, 0.2, false, 5, false, r => { r.EnableFlips = r.EnableSplits = r.EnableCollapses = false; });
            double moved = 0;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = input.GetVertex(v), q = m.GetVertex(v);
                for (int k = 0; k < 3; ++k) {
                    double half = k == 0 ? 1 : k == 1 ? 0.7 : 0.5;
                    if (Math.Abs(Math.Abs(p[k]) - half) < 1e-9) Assert.Equal(p[k], q[k], 12);
                    else if (input.VtxTrianglesItr(v).Any(t => Math.Abs(input.GetTriNormal(t)[k]) < 1e-9)) moved = Math.Max(moved, Math.Abs(p[k] - q[k]));
                }
            }
            Assert.True(moved > 0.01);
            Assert.Equal(Volume(input), Volume(m), 10);
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [InlineData(0.001)]
        [InlineData(0.01)]
        [InlineData(0.05)]
        public void TwoBoxesWithANarrowGap_DoNotCross(double gap)
        {
            foreach (double w in new[] { 0.4, 0.3 }) foreach (double edge in new[] { 0.1, 0.15 }) foreach (bool project in new[] { false, true }) {
                DMesh3 input = GridBox(Vector3d.Zero, new Vector3d(0.4, 0.4, 0.2), 8);
                new MeshEditor(input).AppendMesh(GridBox(new Vector3d(0, 0, 0.4 + gap), new Vector3d(w, w, 0.2), 6));
                DMesh3 m = Run(input, edge, project);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                Assert.InRange(Volume(m) / Volume(input), 0.97, 1.01);
            }
        }

        // a roof with the given bend at x = 0, its vertices uneven along the ridge. Smoothing moves the ridge across up to 45 degrees, above only along it
        [Theory]
        [InlineData(20, true)]
        [InlineData(43, true)]
        [InlineData(47, false)]
        [InlineData(90, false)]
        [InlineData(-47, false)]
        [InlineData(-43, true)]
        public void CreaseAboveFortyFiveDegrees_IsNotLeft(double bend, bool across)
        {
            var m = new DMesh3();
            double c = Math.Cos(bend * MathUtil.Deg2Rad), h = Math.Sin(bend * MathUtil.Deg2Rad);
            const int n = 7;
            for (int j = 0; j < n; ++j) {
                m.AppendVertex(new Vector3d(-1, j, 0)); m.AppendVertex(new Vector3d(0, j == 3 ? 3.3 : j, 0)); m.AppendVertex(new Vector3d(2 * c, j, -2 * h));
            }
            for (int j = 0; j + 1 < n; ++j) for (int k = 0; k < 2; ++k) {
                int v = 3 * j + k;
                m.AppendTriangle(v, v + 1, v + 4); m.AppendTriangle(v, v + 4, v + 3);
            }
            Vector3d p = m.GetVertex(10), q = Run(m, 1, false, 1, false, r => { r.EnableFlips = r.EnableSplits = r.EnableCollapses = false; r.MinTriangleQuality = 0; }).GetVertex(10);
            Assert.True(q.y < p.y - 0.01);
            Assert.Equal(across, new Vector2d(q.x, q.z).Length > 0.01);
        }

        // the bend goes up on one side of the vertex and down on the other: a wrinkle, which smoothing may remove, not a crease
        [Theory]
        [InlineData(1, true)]
        [InlineData(-1, false)]
        public void BendThatTurnsOver_IsNoCrease(int other, bool crease)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            // left half flat; the right half falls by 1.3 per length at y < 0 and turns over evenly to the slope at y > 0
            const int n = 24;
            for (int k = 0; k < n; ++k) {
                double phi = 2 * Math.PI * k / n, x = Math.Sin(phi), y = -Math.Cos(phi), slope = 1.3 * (0.5 * (1 - y) + other * 0.5 * (1 + y));
                m.AppendVertex(new Vector3d(x, y, k > 0 && k < n / 2 ? -slope * x : 0));
            }
            for (int k = 0; k < n; ++k) m.AppendTriangle(0, k + 1, (k + 1) % n + 1);
            Assert.Equal(crease, Remesher.on_crease(m, 0, out bool folded));
            Assert.False(folded);
        }

        // the ring of a vertex that was pushed over its neighbours looks like that of a knife edge
        [Theory]
        [InlineData(0.8)]
        [InlineData(1.5)]
        public void FoldsOfTheInput_AreStillSmoothedAway(double amount)
        {
            DMesh3 target = Sphere(), input = Sphere();
            var rnd = new Random(1);
            int[] ids = input.VertexIndices().ToArray();
            for (int k = 0; k < 25; ++k) {
                int v = ids[rnd.Next(ids.Length)];
                Vector3d p = input.GetVertex(v), d = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                d = (d - d.Dot(p) * p).Normalized;
                input.SetVertex(v, (p + amount * 0.13 * d).Normalized);
            }
            int inverted(DMesh3 m) => m.TriangleIndices().Count(t => m.GetTriNormal(t).Dot(m.GetTriCentroid(t)) < 0);
            Assert.True(inverted(input) > 5);
            Assert.Empty(KnifeVertices(input));
            DMesh3 result = Run(input, 0.13, false, 10, false, r => { r.MinTriangleQuality = 0; r.SetProjectionTarget(MeshProjectionTarget.Auto(target)); });
            Assert.Equal(0, inverted(result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
        }

        // the bottom of a narrow slit is held too, but not a sheet that is folded onto itself (one bend up, one down, or all in one plane)
        [Fact]
        public void SlitCounts_FoldInOneSheetDoesNot()
        {
            DMesh3 slit = Lens(0.05);
            int[] rim = KnifeVertices(slit);
            slit.ReverseOrientation();
            Assert.Equal(rim, KnifeVertices(slit));
            foreach (double h in new[] { 0, 0.01 }) {
                // a strip along y that goes right, back and right again: its two bends are at x = 1 and x = 0
                var m = new DMesh3();
                double[] x = { -1, 1, 0, 2 }, z = { 0, h, 2 * h, 3 * h };
                for (int k = 0; k < 4; ++k) for (int j = 0; j < 6; ++j) m.AppendVertex(new Vector3d(x[k] + (h == 0 ? 0 : 0.3 * (j % 2)), j, z[k]));
                for (int k = 0; k < 3; ++k) for (int j = 0; j < 5; ++j) {
                    int a = 6 * k + j;
                    m.AppendTriangle(a, a + 6, a + 7); m.AppendTriangle(a, a + 7, a + 1);
                }
                // (with h = 0 the bends are folds of one plane; with h > 0 each of them is a sharp edge of its own)
                Assert.Equal(h == 0 ? 0 : 4, KnifeVertices(m).Length);
            }
        }

        [Fact]
        public void OpenMeshAndFlatVertices_AreNoKnifeEdge()
        {
            DMesh3 lens = Lens(0.05);
            int rim = KnifeVertices(lens)[0];
            lens.RemoveTriangle(lens.VtxTrianglesItr(rim).First());
            Assert.False(Remesher.on_knife_edge(lens, rim));
            // all in one point, or on one line
            foreach (Vector3d scale in new[] { Vector3d.Zero, Vector3d.AxisX }) {
                DMesh3 flat = Lens(0.05);
                foreach (int v in flat.VertexIndices()) flat.SetVertex(v, scale * flat.GetVertex(v));
                Assert.Empty(KnifeVertices(flat));
            }
        }

        // collapses only: the vertex beside the edge goes, not the one on it
        [Theory]
        [InlineData(1, 0.3)]
        [InlineData(6, 0.6)]
        public void Collapses_StayOnTheEdge(double a, double edge)
        {
            DMesh3 input = Lens(0.01, 1, a);
            DMesh3 m = Run(input, edge, false, 3, false, r => { r.EnableFlips = r.EnableSplits = r.EnableSmoothing = false; });
            Assert.True(m.VertexCount < 0.7 * input.VertexCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.InRange(Volume(m) / Volume(input), 0.95, 1.02);
        }

        // rings much closer than the rim's own vertices: the short edges at the rim have the rim vertex at either end, and both kinds have to go
        [Fact]
        public void Collapses_RemoveTheVerticesBesideTheEdge()
        {
            DMesh3 input = Lens(0.01, 1, 1, 20, 32);
            DMesh3 m = Run(input, 0.2, false, 5, false, r => { r.EnableFlips = r.EnableSplits = r.EnableSmoothing = r.SeparateSweeps = false; });
            bool onRim(int v) => m.GetVertex(v).z == 0;
            Assert.Equal(32, m.VertexIndices().Count(onRim));
            int close = 0;
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                if (onRim(ev.a) != onRim(ev.b) && m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)) < 0.12) close++;
            }
            Assert.True(close <= 15, $"{close} short edges at the rim are left");
        }

        [Fact]
        public void ParallelEqualsSerial_RepeatedRuns()
        {
            DMesh3 input = Lens(0.01), a = Run(input, 0.17, true);
            Assert.Equal("", Invariance.Difference(a, Run(input, 0.17, true)));
            Assert.Equal("", Invariance.Difference(a, Run(input, 0.17, true, parallel: true)));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameResultUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Lens(0.01), moved = Invariance.Transformed(input, s), a = Run(input, 0.17);
            Assert.Equal(KnifeVertices(input), KnifeVertices(moved));
            DMesh3 b = Invariance.MappedBack(Run(moved, s.ApplyLength(0.17)), s);
            if (s.IsExact) {
                Assert.Equal("", Invariance.Difference(a, b));
                return;
            }
            Assert.True(b.IsClosed() && Invariance.AllFinite(b));
            Assert.InRange(Volume(b), 0.95 * Volume(a), 1.05 * Volume(a));
        }

        /// <summary> two equal faces count as one smooth place up to about 20 degrees (the second eigenvalue is tan^2 of half the angle: 0.03) </summary>
        [Theory]
        [InlineData(18.5, true), InlineData(20.5, false), InlineData(-18.5, true), InlineData(-20.5, false), InlineData(170, false)]
        public void TwoFaces_CountAsFlat_UpToTwentyDegrees(double bend, bool flat)
        {
            var m = new DMesh3();
            double half = bend * MathUtil.Deg2Rad / 2, x = Math.Cos(half), z = -Math.Sin(half);
            foreach (var p in new[] { Vector3d.Zero, new Vector3d(0, -1, 0), new Vector3d(x, -1, z), new Vector3d(x, 1, z), new Vector3d(0, 1, 0), new Vector3d(-x, 1, z), new Vector3d(-x, -1, z) })
                m.AppendVertex(p);
            for (int k = 0; k < 6; ++k) m.AppendTriangle(0, k + 1, (k + 1) % 6 + 1);
            var fan = new Remesher.NormalFan(m, 0);
            Assert.Equal(flat, fan.IsFlat);
            // not flat: a move across the two faces is taken away in both directions, a move along the ridge stays
            if (!flat)
                Assert.True((fan.RemoveNormalParts(new Vector3d(1, 1, 1)) - Vector3d.AxisY).Length < 1e-9);
        }

        /// <summary> the triangles count by their area: a narrow strip beside a large face does not make a crease, unless it turns so far (72 degrees) that a knife edge is possible </summary>
        [Theory]
        [InlineData(0.01, 0.6, true), InlineData(1, 0.6, false), InlineData(0.01, 1.2, true), InlineData(0.01, 1.4, false)]
        public void NarrowStrip_CountsByItsArea(double width, double bend, bool flat)
        {
            var m = new DMesh3();
            double x = width * Math.Cos(bend), z = -width * Math.Sin(bend);
            foreach (var p in new[] { Vector3d.Zero, new Vector3d(0, -1, 0), new Vector3d(x, -1, z), new Vector3d(x, 1, z), new Vector3d(0, 1, 0), new Vector3d(-1, 1, 0), new Vector3d(-1, -1, 0) })
                m.AppendVertex(p);
            for (int k = 0; k < 6; ++k) m.AppendTriangle(0, k + 1, (k + 1) % 6 + 1);
            Assert.Equal(flat, new Remesher.NormalFan(m, 0).IsFlat);
        }

        /// <summary> two sheets joined at a line: a knife edge if one lies above the other at both ends, not if they pass through each other (a fold that smoothing has to undo) </summary>
        [Theory]
        [InlineData(false, true), InlineData(true, false)]
        public void SheetsThatPassThroughEachOther_AreNoKnifeEdge(bool through, bool knife)
        {
            var m = new DMesh3();
            int[] line = new int[5], low = new int[5], high = new int[5];
            for (int k = 0; k < 5; ++k) {
                int y = k - 2;
                line[k] = m.AppendVertex(new Vector3d(0, y, 0));
                low[k] = m.AppendVertex(new Vector3d(-1, y, 0));
                high[k] = m.AppendVertex(new Vector3d(-1, y, 0.1 * (through ? y : Math.Abs(y))));
            }
            // (the diagonals of each half go away from the middle vertex)
            for (int k = 0; k < 4; ++k) {
                int near = k < 2 ? k + 1 : k, far = k < 2 ? k : k + 1;
                foreach (int[] side in new[] { low, high }) {
                    bool turn = (side == low) == (k < 2);
                    if (turn) { m.AppendTriangle(line[near], side[far], line[far]); m.AppendTriangle(line[near], side[near], side[far]); }
                    else { m.AppendTriangle(line[near], line[far], side[far]); m.AppendTriangle(line[near], side[far], side[near]); }
                }
            }
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal(knife, Remesher.on_knife_edge(m, line[2]));
        }

        /// <summary> the quick test of an edge multiplies two areas and squares them: for edges of about 2^-134 that is a number with few bits, and below it is zero: the scaled test decides then </summary>
        [Fact]
        public void Creases_AreTheSame_WhereProductsLoseTheirBits()
        {
            foreach (double bend in new[] { 44, 44.9, 45.1, 46, 48 }) {
                double x = Math.Cos(bend * MathUtil.Deg2Rad), z = -Math.Sin(bend * MathUtil.Deg2Rad);
                for (int k = 0; k >= -300; k -= k > -120 ? 60 : 1) {
                    double scale = Math.Pow(2, k);
                    var m = new DMesh3();
                    foreach (var p in new[] { Vector3d.Zero, new Vector3d(0, -1, 0), new Vector3d(x, -1, z), new Vector3d(x, 1, z), new Vector3d(0, 1, 0), new Vector3d(-1, 1, 0), new Vector3d(-1, -1, 0) })
                        m.AppendVertex(scale * p);
                    for (int j = 0; j < 6; ++j) m.AppendTriangle(0, j + 1, (j + 1) % 6 + 1);
                    Assert.True((bend > 45) == Remesher.on_crease(m, 0, out _), $"{bend} at 2^{k}");
                }
            }
        }
    }
}
