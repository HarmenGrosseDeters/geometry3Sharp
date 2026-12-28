// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3982: the last step of the partition's rounding (ExactMeshPartition.TinySpots) on small complexes made by hand: what it does, and what it must leave alone.
    /// Whole scenes are in ExactMeshPartitionFlatLayerTests.
    /// </summary>
    public class ExactMeshPartitionTinySpotsTests
    {
        const double Diagonal = 10;
        // how far the rounding may move a vertex here
        internal static readonly double Bound = new ExactMeshPartition(new[] { new DMesh3() }).RoundingMaxDisplacement * Diagonal;

        // the unit in the last digit of the coordinates here (CompMaxAbs), and a layer that is thin enough for the step at any shape
        internal static readonly double Ulp = Math.Pow(2, -50);
        internal static readonly double Thin = 4 * Ulp;

        internal static ExactPoint3 Exact(Vector3d p)
        {
            double scale = Math.Pow(2, 60);
            return ExactPoint3.Create(new BigInteger(p.x * scale), new BigInteger(p.y * scale), new BigInteger(p.z * scale), new BigInteger(scale));
        }

        // the point p + (x, y, z) / 2^digits
        internal static ExactPoint3 Moved(Vector3d p, int x, int y, int z, int digits)
        {
            ExactPoint3 q = Exact(p);
            BigInteger one = BigInteger.One << digits;
            return ExactPoint3.Create(q.X * one + x * q.W, q.Y * one + y * q.W, q.Z * one + z * q.W, q.W * one);
        }

        // a rounded complex: triangles seen from outside of a material, with the material on the other side
        internal sealed class Complex
        {
            public readonly List<Vector3d> Pos = new List<Vector3d>();
            public readonly List<Index3i> Tris = new List<Index3i>();
            public readonly List<int> Sheets = new List<int>();
            public readonly List<Index2i> Keys = new List<Index2i>();
            // the exact points of the vertices whose place in Pos is not exact
            public readonly Dictionary<int, ExactPoint3> Points = new Dictionary<int, ExactPoint3>();

            public int Add(double x, double y, double z) { Pos.Add(new Vector3d(x, y, z)); return Pos.Count - 1; }

            public void Wall(int a, int b, int c, int behind, int before)
            {
                var key = new Index2i(Math.Max(behind, before), Math.Min(behind, before));
                if (!Keys.Contains(key)) Keys.Add(key);
                Tris.Add(behind > before ? new Index3i(a, b, c) : new Index3i(a, c, b));
                Sheets.Add(Keys.IndexOf(key));
            }

            // the corners of a box, (x, y, z) with the number x + 2 y + 4 z
            public void Corners(double x0, double y0, double z0, double x1, double y1, double z1)
            {
                for (int i = 0; i < 8; ++i) Add((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1);
            }

            // the walls of the box with these corners, without one of its sides (0: the lower one in x, 1: the upper one)
            public void Box(int first, int behind, int before, int without = -1)
            {
                string[] sides = { "0264", "1573", "0451", "2376", "0132", "4675" };
                for (int i = 0; i < 6; ++i) {
                    if (i == without) continue;
                    int[] q = sides[i].Select(x => first + x - '0').ToArray();
                    Wall(q[0], q[2], q[1], behind, before); Wall(q[0], q[3], q[2], behind, before);
                }
            }

            // one cell of two boxes and a passage between the upper side in x of the first one and the lower one of the second
            public void TwoBoxes(int first, int second, int material)
            {
                Box(first, material, 0, 1); Box(second, material, 0, 0);
                int[] rim = { 0, 2, 6, 4 };
                for (int i = 0; i < 4; ++i) {
                    int u = rim[i], v = rim[(i + 1) % 4];
                    Wall(first + 1 + u, first + 1 + v, second + u, material, 0); Wall(second + u, first + 1 + v, second + v, material, 0);
                }
            }

            public void Tetrahedron(int a, int b, int c, int d, int material, int around = 0) => Tetrahedron(a, b, c, d, material, Pos, around);

            public void Tetrahedron(int a, int b, int c, int d, int material, List<Vector3d> at, int around = 0)
            {
                // (d on the inner side of a, b, c)
                if ((at[b] - at[a]).Cross(at[c] - at[a]).Dot(at[d] - at[a]) > 0) { int t = b; b = c; c = t; }
                Wall(a, b, c, material, around);
                Wall(b, a, d, material, around);
                Wall(c, b, d, material, around);
                Wall(a, c, d, material, around);
            }

            // an input with the triangles of the complex, each with corners of its own
            DMesh3 Faces(Vector3d[] at)
            {
                var m = new DMesh3();
                foreach (Index3i t in Tris) m.AppendTriangle(m.AppendVertex(at[t.a]), m.AppendVertex(at[t.b]), m.AppendVertex(at[t.c]));
                return m;
            }

            /// <summary>
            /// exact: the triangles of the exact complex (default: the same); merged: the exact vertices that the rounding merged into others; more: with the steps
            /// of ExactMeshPartitionMoreStepsTests, which come after the ones tested here
            /// </summary>
            public ExactMeshPartition.TinySpots Spots(Complex exact = null, Dictionary<int, int> merged = null, Vector3d[] exactPos = null, bool more = false)
            {
                exact = exact ?? this;
                Vector3d[] orig = exactPos ?? Pos.ToArray();
                var fans = new ExactMeshPartition.ExactComplexFans(orig.Select((p, i) => exact.Points.TryGetValue(i, out ExactPoint3 q) ? q : Exact(p)).ToArray(), exact.Tris, exact.Sheets, exact.Keys);
                if (merged != null) {
                    fans.Merged = new List<int>[Pos.Count];
                    foreach (var kv in merged) (fans.Merged[kv.Value] ?? (fans.Merged[kv.Value] = new List<int>())).Add(kv.Key);
                }
                var spots = new ExactMeshPartition.TinySpots {
                    WithoutMoreStepsForTest = !more, Owner = new ExactMeshPartition(new[] { Faces(orig) }), Pos = Pos.ToArray(), OrigPos = orig, VComp = new int[Pos.Count],
                    CompMaxAbs = new double[] { 5 }, CompDiag = new[] { Diagonal }, Fans = fans,
                    Tris = Tris.ToArray(), Sheets = Sheets.ToArray(), SheetKeys = Keys,
                    Prov = Enumerable.Range(0, Tris.Count).Select(i => new TriangleProvenance { MeshIndex = 0, SourceTriangle = i }).ToArray()
                };
                spots.Audit();
                return spots;
            }
        }

        // the walls of a result: the corners with the smallest one first, the material behind them and the one before them
        internal static HashSet<(int, int, int, int, int)> Walls(ExactMeshPartition.TinySpots s)
        {
            var walls = new HashSet<(int, int, int, int, int)>();
            for (int i = 0; i < s.Tris.Length; ++i) {
                Index3i t = s.Tris[i];
                while (t.a > t.b || t.a > t.c) t = new Index3i(t.b, t.c, t.a);
                Assert.True(walls.Add((t.a, t.b, t.c, s.SheetKeys[s.Sheets[i]].a, s.SheetKeys[s.Sheets[i]].b)));
            }
            return walls;
        }

        [Theory]
        [InlineData(1, 2)]
        [InlineData(2, 1)]
        [InlineData(1, 1)]
        public void TwoWallsWithTheSameCorners_BecomeTheWallBetweenTheirMaterials(int above, int below)
        {
            Complex c = new Complex(), exact = new Complex();
            c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(0, 2, 0); c.Add(0, 0, 2); c.Add(0, 0, -2);
            // in the exact complex there was a gap between the two; the rounding merged 5, 6, 7 into 0, 1, 2
            foreach (int v in new[] { 0, 1, 2 }) c.Pos.Add(c.Pos[v] - 0.1 * Bound * Vector3d.AxisZ);
            exact.Pos.AddRange(c.Pos);
            exact.Tetrahedron(0, 1, 2, 3, above);
            exact.Tetrahedron(5, 6, 7, 4, below);
            c.Tetrahedron(0, 1, 2, 3, above);
            c.Tetrahedron(0, 1, 2, 4, below);
            foreach (bool drawn in new[] { false, true }) {
                if (drawn) {
                    // a vertex close to 0 on the edge to 3, which is drawn into it
                    int near = c.Add(0, 0, 0.1 * Bound);
                    foreach (int with in new[] { 1, 2 }) {
                        int t = c.Tris.FindIndex(w => new[] { w.a, w.b, w.c }.OrderBy(v => v).SequenceEqual(new[] { 0, with, 3 }));
                        Index3i w0 = c.Tris[t];
                        Index3i Put(int from) => new Index3i(w0.a == from ? near : w0.a, w0.b == from ? near : w0.b, w0.c == from ? near : w0.c);
                        c.Tris[t] = Put(0);
                        c.Tris.Add(Put(3)); c.Sheets.Add(c.Sheets[t]);
                    }
                }
                int count = c.Tris.Count, keys = c.Keys.Count;
                ExactMeshPartition.TinySpots s = c.Spots(exact, new Dictionary<int, int> { [5] = 0, [6] = 1, [7] = 2 });
                Assert.Single(s.Double);
                if (drawn) {
                    s.SheetKeys = new List<Index2i>(c.Keys);
                    ExactMeshPartition.SpotCollapse spots = Collapse(s);
                    Assert.True(spots.TryDraw(new[] { 0, 8 }, false));
                    spots.Compact(out s.Tris, out s.Sheets, out s.Prov);
                } else {
                    // (the two are a flat piece of the outside; two cells of one material would become one)
                    Assert.Equal(above != below, s.TryClean());
                    Assert.Equal((0, 1), (s.Steps, s.FilledPieces));
                }
                HashSet<(int, int, int, int, int)> walls = Walls(s);
                Assert.Equal(above == below ? 6 : 7, walls.Count);
                // seen from above the corners 0, 1, 2 run to the left: the normal points up, away from the material below
                Assert.Equal(above != below && below == 2, walls.Contains((0, 1, 2, 2, 1)));
                Assert.Equal(above != below && above == 2, walls.Contains((0, 2, 1, 2, 1)));
                // the arrays given stay as they were
                Assert.Equal(count, c.Tris.Count);
                Assert.Equal(keys, c.Keys.Count);
            }
        }

        // an exact complex (an open strip) in which all of these vertices lie on one shell of the material, and on one of the outside. turned: seen from the other
        // side. (The final check asks for the sign of its volume, seen from the vertex 0)
        static Complex OneShell(int vertices, bool turned = false)
        {
            var c = new Complex();
            for (int i = 0; i + 2 < vertices; ++i)
                if (i % 2 == 0 != turned) c.Wall(i, i + 1, i + 2, 2, 0);
                else c.Wall(i, i + 2, i + 1, 2, 0);
            return c;
        }

        // two tetrahedra of material 2: one with sides of about this size, and a large one away from it
        static Complex SmallOne(double size)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(size, 0, 0); c.Add(0, size, 0); c.Add(0, 0, size);
            c.Add(2, 2, 2); c.Add(4, 2, 2); c.Add(2, 4, 2); c.Add(2, 2, 4);
            c.Tetrahedron(0, 1, 2, 3, 2);
            c.Tetrahedron(4, 5, 6, 7, 2);
            return c;
        }

        internal static ExactMeshPartition.SpotCollapse Collapse(ExactMeshPartition.TinySpots s)
        {
            s.Fans.Merged = s.Fans.Merged ?? new List<int>[s.Pos.Length];
            var spots = new ExactMeshPartition.SpotCollapse {
                Owner = s.Owner, Pos = s.Pos, OrigPos = s.OrigPos, VComp = s.VComp, CompMaxAbs = s.CompMaxAbs, CompDiag = s.CompDiag,
                Tris = s.Tris, Sheets = s.Sheets, Prov = s.Prov, SheetKeys = s.SheetKeys, Merged = s.Fans.Merged, Fans = s.Fans, Shift = new double[s.Pos.Length]
            };
            spots.Prepare();
            return spots;
        }

        static bool Draw(ExactMeshPartition.TinySpots s, out int left)
        {
            ExactMeshPartition.SpotCollapse spots = Collapse(s);
            bool drawn = spots.TryDraw(new[] { 0, 1, 2, 3 }, true);
            spots.Compact(out Index3i[] tris, out _, out _);
            left = tris.Length;
            return drawn;
        }

        [Fact]
        public void APlaceIsDrawnTogether_OnlyWithinTheDisplacementBound()
        {
            ExactMeshPartition.TinySpots s = SmallOne(0.5 * Bound).Spots(OneShell(8));
            Assert.True(Draw(s, out int left));
            Assert.Equal(4, left);
            Assert.Equal(new[] { 1, 2, 3 }, s.Fans.Merged[0].OrderBy(v => v));

            Assert.False(Draw(SmallOne(2 * Bound).Spots(OneShell(8)), out left));
            Assert.Equal(8, left);

            // the exact place of a vertex counts, not the rounded one, and so does that of a vertex merged into it before
            Complex c = SmallOne(0.5 * Bound);
            Vector3d[] exact = c.Pos.ToArray();
            exact[1] += 0.8 * Bound * Vector3d.AxisX;
            Assert.False(Draw(c.Spots(OneShell(8), exactPos: exact), out _));
            c = SmallOne(0.5 * Bound);
            c.Add(1.3 * Bound, 0, 0);
            s = c.Spots(OneShell(9), new Dictionary<int, int> { [8] = 1 });
            Assert.False(Draw(s, out _));
            Assert.Equal(new[] { 8 }, s.Fans.Merged[1]);
            Assert.Null(s.Fans.Merged[0]);
        }

        [Fact]
        public void ACellOrAHollowOfTheExactPartition_IsNotDrawnAway()
        {
            // the small tetrahedron is a cell of its own
            ExactMeshPartition.TinySpots s = SmallOne(0.5 * Bound).Spots();
            Assert.False(Draw(s, out int left));
            Assert.Equal(8, left);
            Assert.All(s.Fans.Merged, m => Assert.Null(m));

            // a hollow in a large tetrahedron
            var c = new Complex();
            double a = 0.5 * Bound;
            c.Add(1, 1, 1); c.Add(1 + a, 1, 1); c.Add(1, 1 + a, 1); c.Add(1, 1, 1 + a);
            c.Add(0, 0, 0); c.Add(8, 0, 0); c.Add(0, 8, 0); c.Add(0, 0, 8);
            c.Tetrahedron(4, 5, 6, 7, 2);
            c.Tetrahedron(0, 1, 2, 3, 0, 2);
            Assert.False(Draw(c.Spots(), out left));
            Assert.Equal(8, left);

            // a small cell of material 1 between two larger materials that go on elsewhere
            c = SmallOne(0.5 * Bound);
            c.Add(-2, -2, -2); c.Add(-1, -2, -2); c.Add(-2, -1, -2); c.Add(-2, -2, -1);
            c.Tris.RemoveRange(0, 4); c.Sheets.RemoveRange(0, 4);
            c.Tetrahedron(8, 9, 10, 11, 3);
            c.Wall(0, 2, 1, 1, 2); c.Wall(0, 1, 3, 1, 2); c.Wall(0, 3, 2, 1, 3); c.Wall(1, 2, 3, 1, 3);
            var between = new Complex();
            between.Pos.AddRange(c.Pos);
            between.Tetrahedron(0, 1, 2, 3, 1, 4);
            foreach (int m in new[] { 2, 3 }) {
                int[] strip = { 0, 1, 2, 3, 4 * m - 4, 4 * m - 3, 4 * m - 2, 4 * m - 1 };
                for (int i = 0; i < 6; ++i) between.Wall(strip[i + i % 2], strip[i + 1 - i % 2], strip[i + 2], m, 0);
            }
            Assert.False(Draw(c.Spots(between), out left));
            Assert.Equal(12, left);

            // it touches another one of the material at the corner 1, where the rounding merged a vertex of the other one (8) into it
            c = SmallOne(0.5 * Bound);
            c.Add(0.6 * Bound, 0, 0); c.Add(1, 0, 0); c.Add(1, -1, 0); c.Add(1, 0, -1);
            Complex exact = new Complex();
            exact.Pos.AddRange(c.Pos);
            exact.Tetrahedron(0, 1, 2, 3, 2); exact.Tetrahedron(4, 5, 6, 7, 2); exact.Tetrahedron(8, 9, 10, 11, 2);
            c.Tetrahedron(1, 9, 10, 11, 2);
            Assert.False(Draw(c.Spots(exact, new Dictionary<int, int> { [8] = 1 }), out left));
            Assert.Equal(12, left);
        }

        [Theory]
        // the corners of the second cell; the last one has a corner at the place of one of the first cell
        [InlineData(0.05, 0.05, -0.05, 0.25, 0.05, -0.05, 0.05, 0.25, -0.05, 0.05, 0.05, 0.15)]
        [InlineData(0.0, 0.0, 0.0, 0.15, 0.15, -0.05, -0.05, 0.15, 0.15, 0.15, 0.15, 0.15)]
        public void TwoTinyCellsThatCross_AreDrawnTogether(params double[] corners)
        {
            Complex c = SmallOne(0.2 * Bound);
            for (int i = 0; i < 12; i += 3) c.Add(corners[i] * Bound, corners[i + 1] * Bound, corners[i + 2] * Bound);
            c.Tetrahedron(8, 9, 10, 11, 2);
            // (each would be a cell of its own)
            Assert.False(c.Spots().TryClean());
            ExactMeshPartition.TinySpots s = c.Spots(OneShell(12, true));
            Assert.NotEmpty(s.Crossing);
            Assert.True(s.TryClean());
            Assert.True(s.Steps > 0);
            Assert.True(s.Tris.Length < 12);
            // every vertex that went is in one list, whatever balls were tried before
            var live = new HashSet<int>(s.Tris.SelectMany(t => new[] { t.a, t.b, t.c }));
            int[] merged = s.Fans.Merged.Where(l => l != null).SelectMany(l => l).OrderBy(v => v).ToArray();
            Assert.Equal(merged.Distinct(), merged);
            Assert.DoesNotContain(merged, live.Contains);
            Assert.All(Enumerable.Range(0, s.Pos.Length).Where(v => s.Fans.Merged[v] != null), v => Assert.Contains(v, live));
        }

        [Fact]
        public void ATinyCellThatTheRoundingTurnedOver_IsDrawnTogether()
        {
            foreach (double size in new[] { 0.5, 2 }) {
                Complex c = SmallOne(size * Bound);
                for (int i = 0; i < 4; ++i) c.Tris[i] = new Index3i(c.Tris[i].a, c.Tris[i].c, c.Tris[i].b);
                Assert.False(c.Spots().TryClean());
                ExactMeshPartition.TinySpots s = c.Spots(OneShell(8, true));
                Assert.True(Assert.Single(s.Places).Shell);
                Assert.Equal(size < 1, s.TryClean());
                if (size < 1) Assert.Equal((1, 4), (s.Steps, s.Tris.Length));
            }
        }

        [Theory]
        [InlineData(0.1)]
        [InlineData(0.0)]
        public void ATurnedCellWithAShortEdge_GoesInOneStep(double edge)
        {
            // two tetrahedra on one base, with the top near a corner of it, or at the same place: the smallest ball leaves one of them, still turned over
            double b = Bound;
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(0.4 * b, 0, 0); c.Add(0, 0.4 * b, 0); c.Add(0.2 * edge * b, 0.2 * edge * b, edge * b); c.Add(0.1 * b, 0.1 * b, -0.4 * b);
            c.Add(2, 2, 2); c.Add(4, 2, 2); c.Add(2, 4, 2); c.Add(2, 2, 4);
            for (int i = 0; i < 3; ++i) {
                int u = i, v = (i + 1) % 3;
                c.Wall(v, u, 3, 2, 0);
                c.Wall(u, v, 4, 2, 0);
            }
            c.Tetrahedron(5, 6, 7, 8, 2);
            ExactMeshPartition.TinySpots s = c.Spots(OneShell(9));
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(OneShell(9)));
            Assert.True(spots.TryDraw(new[] { 0, 1, 2, 3, 4 }, true));
            spots.Compact(out Index3i[] tris, out _, out _);
            Assert.Equal(4, tris.Length);
            if (edge > 0) Assert.True(Assert.Single(s.Places).Shell);
            Assert.True(s.TryClean());
            Assert.Equal(4, s.Tris.Length);
            if (edge > 0) Assert.Equal(1, s.Steps);
        }

        // a large tetrahedron of material 1, and a flat one of the same material (this thick) that touches it at the vertex 0 only
        internal static Complex Hanging(double thickness)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(0, 2, 0); c.Add(0, 0, 2);
            c.Add(-2, 0, 0); c.Add(0, -2, 0); c.Add(-2, -2, thickness);
            c.Tetrahedron(0, 1, 2, 3, 1);
            c.Tetrahedron(0, 4, 5, 6, 1);
            return c;
        }

        // the exact complex around the vertex 0 if both are parts of one material that went round the vertex in one fan
        internal static Complex OneFan()
        {
            var c = new Complex();
            int[] ring = { 1, 2, 3, 4, 5, 6 };
            for (int i = 0; i < 6; ++i) c.Wall(0, ring[i], ring[(i + 1) % 6], 1, 0);
            return c;
        }

        [Fact]
        public void AFlatPieceThatTheRoundingCutOff_GoesToItsNeighbour()
        {
            ExactMeshPartition.TinySpots s = Hanging(Thin).Spots(OneFan());
            Assert.Single(s.Places);
            Assert.True(s.TryClean());
            Assert.Equal((0, 1), (s.Steps, s.FilledPieces));
            Assert.Equal(4, s.Tris.Length);
            Assert.All(Walls(s), w => Assert.True(w.Item1 < 4 && w.Item2 < 4 && w.Item3 < 4));

            // twice the volume over the area is a sixth of the height here: up to 4 ulp may go
            Assert.True(Hanging(24 * Ulp).Spots(OneFan()).TryClean());
            Assert.False(Hanging(25 * Ulp).Spots(OneFan()).TryClean());
            // a layer that the rounding pressed flat, but that has a thickness in the exact complex
            Complex c = Hanging(0);
            Vector3d[] exact = c.Pos.ToArray();
            exact[6] += 25 * Ulp * Vector3d.AxisZ;
            Assert.False(c.Spots(OneFan(), exactPos: exact).TryClean());
            // too far with the way that its vertices went in the rounding
            exact = c.Pos.ToArray();
            exact[5] += 0.9 * Bound * Vector3d.AxisY;
            Assert.True(c.Spots(OneFan(), exactPos: exact).TryClean());
            exact[5] += 0.2 * Bound * Vector3d.AxisY;
            Assert.False(c.Spots(OneFan(), exactPos: exact).TryClean());
            c.Add(0, -2 - 1.1 * Bound, 0);
            Assert.False(c.Spots(OneFan(), new Dictionary<int, int> { [7] = 5 }).TryClean());
        }

        [Fact]
        public void TheWaysOfTheWalls_AddUp()
        {
            Complex c = Hanging(Thin);
            ExactMeshPartition.TinySpots s = c.Spots(OneFan());
            Assert.True(s.TryClean());
            // (the piece went to its neighbour: its walls moved by its height, no vertex did)
            Assert.Equal(new[] { true, false, false, false, true, true, true }, s.Shift.Select(d => d > 0));
            Assert.InRange(s.Shift[6], 0.99 * Thin, 1.01 * Thin);

            // a cut does the same
            c = Layer(new double[] { -2, -2 }, 0, Thin, out int apex);
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(OneFan(apex)));
            Assert.True(spots.TryCut(0));
            Assert.InRange(spots.Shift[6], 0.99 * Thin, 1.01 * Thin);

            // the way counts for the next piece, with the largest one of its vertices, and adds up
            c = Hanging(Thin);
            s = c.Spots(OneFan());
            List<Index3i> piece = c.Tris.GetRange(4, 4);
            bool Flat(double before, double[] way)
            {
                Vector3d[] exact = c.Pos.ToArray();
                exact[5] += 0.5 * Bound * Vector3d.AxisY;
                way[6] = before;
                return s.Owner.is_flat(piece, s.Pos, exact, s.VComp, s.CompMaxAbs, s.CompDiag, new List<int>[7], way, false, out _, out _);
            }
            Assert.True(Flat(0.49 * Bound, new double[7]));
            Assert.False(Flat(0.51 * Bound, new double[7]));
            // and so does the height of the piece itself
            c = Hanging(0.4 * Bound);
            s = c.Spots(OneFan());
            piece = c.Tris.GetRange(4, 4);
            Assert.True(Flat(0, new double[7]));
            c = Hanging(0.6 * Bound);
            s = c.Spots(OneFan());
            Assert.False(Flat(0, new double[7]));
            var shift = new[] { 0, 5, 0, 0, 1, 2, 3.0 };
            ExactMeshPartition.add_shift(shift, piece, 10);
            Assert.Equal(new double[] { 13, 5, 0, 0, 13, 13, 13 }, shift);

            // a place that is drawn together: with the way of its walls no vertex may go farther than the bound, and the vertex that stays has the largest way
            foreach (double way in new[] { 0.4, 0.6 }) {
                spots = Collapse(SmallOne(0.5 * Bound).Spots(OneShell(8)));
                spots.Shift[3] = way * Bound;
                Assert.Equal(way < 0.5, spots.TryDraw(new[] { 0, 1, 2, 3 }, true));
                Assert.Equal(way < 0.5 ? way * Bound : 0, spots.Shift[0]);
            }
        }

        [Fact]
        public void TheSearchEndsAtItsLimit()
        {
            // two tiny cells across each other, and nothing else of the material: no ball helps
            Complex Crossed()
            {
                var c = new Complex();
                double a = 0.2 * Bound;
                c.Add(0, 0, 0); c.Add(a, 0, 0); c.Add(0, a, 0); c.Add(0, 0, a);
                foreach (int v in new[] { 0, 1, 2, 3 }) c.Pos.Add(c.Pos[v] + 0.1 * a * new Vector3d(1, 1, 1));
                c.Tetrahedron(0, 1, 2, 3, 2);
                c.Tetrahedron(4, 5, 6, 7, 3);
                return c;
            }
            ExactMeshPartition.TinySpots s = Crossed().Spots();
            Assert.True(s.Crossing.Count > 1);
            Assert.False(s.TryClean());
            long all = s.Pairs;
            Assert.True(all > 0);
            s = Crossed().Spots();
            s.MaxPairs = 1;
            Assert.False(s.TryClean());
            // (the first defect is over the limit, so it is the only one)
            Assert.InRange(s.Pairs, 1, all - 1);
            // a large complex may take longer
            Complex few = Crossed(), more = Crossed();
            more.Pos.AddRange(new[] { new Vector3d(-3, -3, -3), new Vector3d(9, -3, -3), new Vector3d(-3, 9, -3), new Vector3d(-3, -3, 9) });
            more.Tetrahedron(8, 9, 10, 11, 4);
            ExactMeshPartition.TinySpots a = few.Spots(), b = more.Spots();
            Assert.False(a.TryClean());
            Assert.False(b.TryClean());
            Assert.Equal((4040000, 4060000), (a.MaxPairs, b.MaxPairs));
            // (up to a middle size; a large one as many for each triangle as it needs to look at each place once)
            Assert.Equal(54000000, ExactMeshPartition.max_spot_pairs(10000));
            Assert.Equal(54000000, ExactMeshPartition.max_spot_pairs(50000));
            Assert.Equal(104000000, ExactMeshPartition.max_spot_pairs(100000));
            Assert.Equal(2004000000L, ExactMeshPartition.max_spot_pairs(2000000));
            // the triangles around the place count too
            Assert.True(b.Pairs > a.Pairs);

            // a ball that did not help is not tried again, until a step changes something
            ExactMeshPartition.SpotCollapse spots = Collapse(Crossed().Spots());
            var seed = new[] { 0, 1, 2, 3, 4, 5, 6, 7 };
            Assert.False(spots.TryDraw(seed, false));
            long once = spots.Pairs;
            Assert.False(spots.TryDraw(seed, false));
            Assert.Equal(once, spots.Pairs);

            // a turned over cell may go for the same number of defects, so its ball is tried also if it did not help before
            Complex mixed = SmallOne(0.5 * Bound), one = OneShell(8);
            Complex crossed = Crossed();
            foreach (Vector3d v in crossed.Pos) mixed.Pos.Add(v - new Vector3d(3, 3, 3));
            foreach (Complex to in new[] { mixed, one }) {
                to.Tetrahedron(8, 9, 10, 11, 3, mixed.Pos);
                to.Tetrahedron(12, 13, 14, 15, 4, mixed.Pos);
            }
            spots = Collapse(mixed.Spots(one));
            var small = new[] { 0, 1, 2, 3 };
            seed = new[] { 8, 9, 10, 11, 12, 13, 14, 15 };
            Assert.False(spots.TryDraw(small, false));
            Assert.False(spots.TryDraw(seed, false));
            Assert.True(spots.TryDraw(small, true));
            // (after that step the failed balls count no more)
            once = spots.Pairs;
            Assert.False(spots.TryDraw(seed, false));
            Assert.True(spots.Pairs > once);

            // the limit is for all rounds: the first one gives a flat piece away, so there is a second one, which tries the crossing again
            mixed = Hanging(Thin);
            one = OneFan();
            foreach (Vector3d v in crossed.Pos) mixed.Pos.Add(v - new Vector3d(3, 3, 3));
            foreach (Complex to in new[] { mixed, one }) {
                to.Tetrahedron(7, 8, 9, 10, 2, mixed.Pos);
                to.Tetrahedron(11, 12, 13, 14, 3, mixed.Pos);
            }
            s = mixed.Spots(one);
            Assert.False(s.TryClean());
            Assert.Equal((0, 1), (s.Steps, s.FilledPieces));
            Assert.Equal(2 * all, s.Pairs);

            using (var source = new CancellationTokenSource()) {
                s = Crossed().Spots();
                s.Owner.Cancellation = source.Token;
                source.Cancel();
                Assert.False(s.TryClean());
                Assert.Equal(0, s.Pairs);
                // (nor does a flat piece go)
                s = Hanging(Thin).Spots(OneFan());
                s.Owner.Cancellation = source.Token;
                Assert.False(s.TryClean());
                Assert.DoesNotContain(-1, s.Sheets);
            }
        }

        // whether every cell of the exact complex is still in the rounded one
        static bool Keeps(Complex rounded, Complex exact, Dictionary<int, int> merged = null)
        {
            ExactMeshPartition.TinySpots s = rounded.Spots(exact, merged);
            return s.Fans.KeepsCells(s.Pos, s.OrigPos, s.bounds_of_vertices(), s.Tris, s.Sheets, s.SheetKeys);
        }

        // small tetrahedra of these materials at the corners of a grid, each in the material around it
        static Complex Cells(params (int Material, int Around)[] cells)
        {
            var c = new Complex();
            for (int i = 0; i < cells.Length; ++i) {
                var at = new Vector3d(-3 + 1.5 * (i % 4), -3 + 1.5 * (i / 4), 0);
                foreach (Vector3d d in new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) c.Pos.Add(at + d);
                c.Tetrahedron(4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3, cells[i].Material, cells[i].Around);
            }
            return c;
        }

        [Fact]
        public void EveryCellMustBeThere()
        {
            foreach (int around in new[] { 0, 3 })
                foreach (int second in new[] { 1, 2 }) {
                    Complex exact = Cells((1, around), (second, around)), c = Cells((1, around), (second, around));
                    Assert.True(Keeps(c, exact));
                    // the second one is gone
                    c.Tris.RemoveRange(4, 4); c.Sheets.RemoveRange(4, 4);
                    Assert.False(Keeps(c, exact));
                }
            // a hollow is a cell too: a tetrahedron of nothing in material 1, whose outer walls are a large one
            var hollow = new Complex();
            foreach (double a in new[] { 0.5, 4 })
                foreach (Vector3d d in new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ })
                    hollow.Pos.Add(a * d - (a > 1 ? 0.5 : 0) * new Vector3d(1, 1, 1));
            hollow.Tetrahedron(4, 5, 6, 7, 1);
            hollow.Tetrahedron(0, 1, 2, 3, 0, 1);
            var full = new Complex();
            full.Pos.AddRange(hollow.Pos);
            full.Tetrahedron(4, 5, 6, 7, 1);
            Assert.True(Keeps(hollow, hollow));
            Assert.False(Keeps(full, hollow));
            // (the outer walls do not stand for it, although after a merge they may come from it)
            Assert.False(Keeps(full, hollow, new Dictionary<int, int> { [0] = 4, [1] = 5, [2] = 6, [3] = 7 }));
        }

        [Fact]
        public void TwoCells_DoNotBecomeOne()
        {
            // two tetrahedra with a gap, then on each other with a common side: two cells of one material are one then, two materials are not
            foreach (int below in new[] { 1, 2 }) {
                Complex c = new Complex(), exact = new Complex();
                c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(0, 2, 0); c.Add(0, 0, 2); c.Add(0, 0, -2);
                foreach (int v in new[] { 0, 1, 2 }) c.Pos.Add(c.Pos[v] - 0.1 * Bound * Vector3d.AxisZ);
                exact.Pos.AddRange(c.Pos);
                exact.Tetrahedron(0, 1, 2, 3, 1);
                exact.Tetrahedron(5, 6, 7, 4, below);
                // (seen from above 0, 1, 2 runs to the left)
                if (below == 2) c.Wall(0, 1, 2, 2, 1);
                foreach (var side in new[] { (0, 1), (1, 2), (2, 0) }) {
                    c.Wall(side.Item1, side.Item2, 3, 1, 0);
                    c.Wall(side.Item2, side.Item1, 4, below, 0);
                }
                Assert.Equal(below == 2, Keeps(c, exact, new Dictionary<int, int> { [5] = 0, [6] = 1, [7] = 2 }));
            }
        }

        [Fact]
        public void ACellKeepsHalfOfItsWalls()
        {
            Complex exact = Cells((1, 0)), c = Cells((1, 0));
            foreach (double size in new[] { 0.8, 0.6 }) {
                // (its area goes with the square: 0.64 and 0.36 of it)
                for (int v = 1; v < 4; ++v) c.Pos[v] = c.Pos[0] + size * (exact.Pos[v] - exact.Pos[0]);
                Vector3d[] at = exact.Pos.ToArray();
                ExactMeshPartition.TinySpots s = c.Spots(exact, exactPos: at);
                Assert.Equal(size > 0.7, s.Fans.KeepsCells(s.Pos, at, s.bounds_of_vertices(), s.Tris, s.Sheets, s.SheetKeys));
            }
        }

        [Fact]
        public void EachCellHasOneOfItsOwn()
        {
            // a box (0 to 7) and a tetrahedron (8 to 11) of one material
            var exact = new Complex();
            for (int v = 0; v < 8; ++v) exact.Add(0.6 * (v & 1), 0.6 * (v >> 1 & 1), 0.6 * (v >> 2));
            for (int v = 0; v < 4; ++v) exact.Add(2 + (v == 1 ? 1 : 0), v == 2 ? 1 : 0, v == 3 ? 1 : 0);
            foreach (string side in new[] { "0264", "1573", "0451", "2376", "0132", "4675" }) {
                exact.Wall(side[0] - '0', side[2] - '0', side[1] - '0', 1, 0);
                exact.Wall(side[0] - '0', side[3] - '0', side[2] - '0', 1, 0);
            }
            exact.Tetrahedron(8, 9, 10, 11, 1);
            // the rounding made two tetrahedra of them: one has corners of both, so it may come from either, the other one has corners of the box only.
            // The box comes first and may have both
            var merged = new Dictionary<int, int> { [8] = 0, [9] = 1, [10] = 2, [11] = 4 };
            var c = new Complex();
            for (int v = 0; v < 12; ++v) c.Add(0, 0, 0);
            Vector3d[] corners = { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
            int[] both = { 0, 1, 2, 4 }, box = { 7, 3, 5, 6 };
            for (int k = 0; k < 4; ++k) { c.Pos[both[k]] = corners[k]; c.Pos[box[k]] = corners[k] - new Vector3d(3, 0, 0); }
            c.Tetrahedron(0, 1, 2, 4, 1);
            c.Tetrahedron(7, 3, 5, 6, 1);
            bool Keep()
            {
                ExactMeshPartition.TinySpots s = c.Spots(exact, merged, exact.Pos.ToArray());
                return s.Fans.KeepsCells(s.Pos, s.OrigPos, s.bounds_of_vertices(), s.Tris, s.Sheets, s.SheetKeys);
            }
            Assert.True(Keep());
            c.Tris.RemoveRange(4, 4); c.Sheets.RemoveRange(4, 4);
            Assert.False(Keep());
        }

        [Fact]
        public void AWholeCellOfTheExactPartition_IsNotGivenAway()
        {
            // the rounding merged a corner of the flat cell (7) into the vertex 0 of the large one: the contact is not exact, but the cell is
            Complex c = Hanging(Thin), exact = new Complex();
            c.Add(0, 0, -0.1 * Bound);
            exact.Pos.AddRange(c.Pos);
            exact.Tetrahedron(0, 1, 2, 3, 1);
            exact.Tetrahedron(7, 4, 5, 6, 1);
            ExactMeshPartition.TinySpots s = c.Spots(exact, new Dictionary<int, int> { [7] = 0 });
            Assert.Single(s.Places);
            Assert.False(s.TryClean());
            Assert.Equal(0, s.Steps + s.FilledPieces);
        }

        [Fact]
        public void OfTwoFlatPiecesOfAMaterial_OneStays()
        {
            Complex c = Hanging(Thin);
            c.Pos[3] = new Vector3d(2, 2, Thin);
            ExactMeshPartition.TinySpots s = c.Spots(OneFan());
            Assert.True(s.TryClean());
            Assert.Equal((1, 4), (s.FilledPieces, s.Tris.Length));
        }

        [Fact]
        public void OfTwoFlatPieces_TheLargerOneStays()
        {
            // the one with the corners 1 to 3, or the one with 4 to 6, is half as long
            foreach (int small in new[] { 1, 4 }) {
                Complex c = Hanging(Thin);
                c.Pos[3] = new Vector3d(2, 2, Thin);
                for (int v = small; v < small + 3; ++v) c.Pos[v] = 0.5 * c.Pos[v];
                ExactMeshPartition.TinySpots s = c.Spots(OneFan());
                Assert.True(s.TryClean());
                Assert.Equal((1, 4), (s.FilledPieces, s.Tris.Length));
                Assert.All(s.Tris.SelectMany(t => new[] { t.a, t.b, t.c }), v => Assert.True(v == 0 || v < small || v >= small + 3));
            }
        }

        [Fact]
        public void OfTheFlatPiecesOfEachCell_OneStays()
        {
            // the same two flat pieces twice, far from each other: two cells of the material
            Complex c = Hanging(Thin), exact = OneFan();
            c.Pos[3] = new Vector3d(2, 2, Thin);
            int n = c.Pos.Count, tris = c.Tris.Count;
            for (int i = 0; i < n; ++i) c.Pos.Add(c.Pos[i] + 4 * Vector3d.AxisZ);
            for (int i = 0; i < tris; ++i) c.Wall(c.Tris[i].a + n, c.Tris[i].b + n, c.Tris[i].c + n, 1, 0);
            for (int i = 0; i < 6; ++i) exact.Wall(n, n + 1 + i, n + 1 + (i + 1) % 6, 1, 0);
            ExactMeshPartition.TinySpots s = c.Spots(exact);
            Assert.True(s.TryClean());
            Assert.Equal((2, 8), (s.FilledPieces, s.Tris.Length));
            Assert.Equal(4, s.Tris.Count(t => t.a < n));
        }

        [Fact]
        public void AnOpenPiece_IsNotGivenAway()
        {
            Complex c = Hanging(Thin);
            c.Tris.RemoveAt(c.Tris.Count - 1);
            c.Sheets.RemoveAt(c.Sheets.Count - 1);
            Assert.False(c.Spots(OneFan()).TryClean());
        }

        [Fact]
        public void APieceBetweenTwoMaterials_GoesToTheOneWithTheLargerWall()
        {
            // the piece lies on a tetrahedron of material 2, with one triangle of its lower side, and has three walls to the outside (0)
            foreach (int below in new[] { 2, 3 }) {
                var c = Hanging(Thin);
                int deep = c.Add(-1, -1, -2);
                for (int i = 0; i < 4; ++i) { c.Tris.RemoveAt(4); c.Sheets.RemoveAt(4); }
                // 0, 4, 5 is the lower side; seen from above 0, 4, 5 runs to the left
                c.Wall(0, 5, 4, 1, below);
                c.Wall(0, 4, 6, 1, 0); c.Wall(4, 5, 6, 1, 0); c.Wall(5, 0, 6, 1, 0);
                c.Wall(4, 0, deep, below, 0); c.Wall(5, 4, deep, below, 0); c.Wall(0, 5, deep, below, 0);
                ExactMeshPartition.TinySpots s = c.Spots(OneFan());
                Assert.True(s.TryClean());
                Assert.Equal(1, s.FilledPieces);
                // the walls to the outside have twice the area: they go, and the lower side is the wall between the material below and the outside
                HashSet<(int, int, int, int, int)> walls = Walls(s);
                Assert.Equal(8, walls.Count);
                Assert.Contains((0, 4, 5, below, 0), walls);
                int at = Array.FindIndex(s.Tris, t => new[] { t.a, t.b, t.c }.OrderBy(v => v).SequenceEqual(new[] { 0, 4, 5 }));
                // (its key named the material below first and so did the normal)
                Assert.False(s.Prov[at].Reversed);
            }
        }

        // Material 1: a tetrahedron, and a cone over a ring that goes on, as a flat layer over 0, 4, 5, to the vertex 0 of the tetrahedron. Below the layer is
        // material 2 or nothing, above it nothing or another material. ring: x and y of the vertices of the ring from 4 to 5
        internal static Complex Layer(double[] ring, int below, double thickness, out int apex, int above = 0)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(0, 2, 0); c.Add(0, 0, 2);
            c.Add(-2, 0, 0); c.Add(0, -2, 0);
            c.Tetrahedron(0, 1, 2, 3, 1);
            var chain = new List<int> { 4 };
            for (int i = 0; i < ring.Length; i += 2) chain.Add(c.Add(ring[i], ring[i + 1], thickness));
            chain.Add(5);
            apex = c.Add(-2, -2, -3);
            c.Wall(0, 5, 4, 1, below);
            c.Wall(4, 5, apex, 1, 0);
            for (int i = 0; i + 1 < chain.Count; ++i) {
                c.Wall(0, chain[i], chain[i + 1], 1, above);
                c.Wall(chain[i + 1], chain[i], apex, 1, 0);
            }
            if (below != 0) {
                int deep = c.Add(-0.5, -0.5, -2);
                c.Wall(4, 0, deep, below, 0); c.Wall(5, 4, deep, below, 0); c.Wall(0, 5, deep, below, 0);
            }
            return c;
        }

        // the exact complex around the vertex 0: the layer and the tetrahedron in one fan
        internal static Complex OneFan(int vertices)
        {
            var c = new Complex();
            for (int i = 1; i < vertices; ++i) c.Wall(0, i, i % (vertices - 1) + 1, 1, 0);
            return c;
        }

        [Theory]
        // the ring is large or small against the lower side of the layer; it turns inwards at a vertex
        [InlineData(-2.0, -2.0)]
        [InlineData(-1.2, -1.2)]
        [InlineData(-2.5, -1.5, -1.2, -1.2, -1.5, -2.5)]
        [InlineData(-1.4, -0.8, -1.05, -1.05, -0.8, -1.4)]
        public void AFlatLayerThatTouchesItsMaterialAgain_IsCutOffAtTheRing(params double[] ring)
        {
            foreach (int below in new[] { 0, 2 }) {
                Complex c = Layer(ring, below, Thin, out int apex);
                ExactMeshPartition.TinySpots s = c.Spots(OneFan(apex));
                Assert.False(Assert.Single(s.Places).Shell);
                Assert.True(s.TryClean());
                Assert.Equal((1, 0), (s.Steps, s.FilledPieces));
                // the cap has a triangle less than the ring has vertices beside 4 and 5, plus one; the upper side of the layer is gone
                int upper = ring.Length / 2 + 1, caps = ring.Length / 2;
                Assert.Equal(c.Tris.Count - upper - (below == 0 ? 1 : 0) + caps, s.Tris.Length);
                HashSet<(int, int, int, int, int)> walls = Walls(s);
                // the lower side is a wall between material 2 and the outside, and has its origin still
                Assert.Equal(below == 2, walls.Contains((0, 4, 5, 2, 0)));
                double area = 0;
                for (int i = 0; i < s.Tris.Length; ++i) {
                    Index3i t = s.Tris[i];
                    Vector3d n = (s.Pos[t.b] - s.Pos[t.a]).Cross(s.Pos[t.c] - s.Pos[t.a]);
                    if (t.a >= 4 && t.b >= 4 && t.c >= 4 && t.a < apex && t.b < apex && t.c < apex) {
                        // a cap: up, away from material 1, with the origin of a wall of the layer that looks the same way
                        Assert.Equal(new Index2i(1, 0), s.SheetKeys[s.Sheets[i]]);
                        Assert.True(n.z > 0);
                        area += n.z;
                        Index3i from = c.Tris[s.Prov[i].SourceTriangle];
                        Assert.True(from.a == 0 || from.b == 0 || from.c == 0);
                        double z = (c.Pos[from.b] - c.Pos[from.a]).Cross(c.Pos[from.c] - c.Pos[from.a]).z;
                        Assert.True(z > 0);
                        Assert.False(s.Prov[i].Reversed);
                    }
                }
                // (twice the area of the ring)
                double expected = 0;
                var loop = new List<Vector2d> { new Vector2d(-2, 0) };
                for (int i = 0; i < ring.Length; i += 2) loop.Add(new Vector2d(ring[i], ring[i + 1]));
                loop.Add(new Vector2d(0, -2));
                for (int i = 0; i < loop.Count; ++i) {
                    Vector2d u = loop[i], v = loop[(i + 1) % loop.Count];
                    expected += u.x * v.y - u.y * v.x;
                }
                Assert.Equal(expected, area, 9);

                Assert.False(Layer(ring, below, 2 * Bound, out _).Spots(OneFan(apex)).TryClean());
                // two cells that touch in the exact complex too
                Assert.False(c.Spots().TryClean() && c.Spots().Steps > 0);
            }
        }

        [Fact]
        public void ACornerOfAnotherMaterial_IsNoSignOfACell()
        {
            // exact: a tetrahedron of material 1 that touches one of material 2 at the vertex 0
            Complex exact = new Complex(), c = new Complex();
            exact.Add(0, 0, 0); exact.Add(-1, 0, 0); exact.Add(0, -1, 0); exact.Add(0, 0, -1); exact.Add(2, 0, 0); exact.Add(0, 2, 0); exact.Add(0, 0, 2);
            exact.Add(1, 0, 0); exact.Add(0, 1, 0); exact.Add(0, 0, 1);     // on the edges of the second one
            exact.Tetrahedron(0, 1, 2, 3, 1);
            void Large(int tip) {
                foreach (var (i, j) in new[] { (0, 1), (1, 2), (2, 0) }) {
                    if (tip == 2) exact.Wall(0, 7 + j, 7 + i, 2, 0);
                    (tip == 2 ? exact : c).Wall(7 + i, 7 + j, 4 + j, 2, 0); (tip == 2 ? exact : c).Wall(7 + i, 4 + j, 4 + i, 2, 0);
                }
                (tip == 2 ? exact : c).Wall(4, 5, 6, 2, 0);
            }
            Large(2);
            // rounded: the first one is gone, and the tip of the second one has its number
            c.Pos.AddRange(exact.Pos);
            Large(1);
            foreach (var (i, j) in new[] { (0, 1), (1, 2), (2, 0) }) c.Wall(0, 7 + j, 7 + i, 1, 0);
            c.Wall(7, 8, 9, 1, 2);
            Assert.True(Keeps(exact, exact));
            Assert.False(Keeps(c, exact));
            // the same with 7, 8, 9 merged into vertices that the rounding made
            for (int v = 7; v < 10; ++v) c.Pos.Add(c.Pos[v]);
            for (int i = 0; i < c.Tris.Count; ++i)
                for (int k = 0; k < 3; ++k)
                    if (c.Tris[i][k] > 6) { Index3i t = c.Tris[i]; t[k] += 3; c.Tris[i] = t; }
            Assert.False(Keeps(c, exact, new Dictionary<int, int> { [7] = 10, [8] = 11, [9] = 12 }));
            Assert.True(Keeps(c, exact));
        }

        [Fact]
        public void ACellCutInTwo_DoesNotHideAJoin()
        {
            // exact: two tetrahedra (0 to 3, 4 to 7) with a passage, one cell, and a third one (8 to 11) at a distance g from the side 4, 5, 6
            Complex exact = new Complex(), c = new Complex();
            const double g = 1e-6;
            exact.Add(-2, 0, 0); exact.Add(0, -1, -1); exact.Add(0, 1, -1); exact.Add(0, 0, 1);
            exact.Add(2, 0, 0); exact.Add(g, -1, -1); exact.Add(g, 1, -1); exact.Add(g, 0, 1);
            Vector3d n = new Vector3d(1, 0, -2).Normalized;
            foreach (int v in new[] { 4, 5, 6 }) exact.Pos.Add(exact.Pos[v] + g * n);
            exact.Pos.Add((exact.Pos[4] + exact.Pos[5] + exact.Pos[6]) / 3 + 1.5 * n);
            c.Pos.AddRange(exact.Pos);
            void Wall(Complex to, int a, int b, int d, Vector3d inside) {
                bool turned = (to.Pos[b] - to.Pos[a]).Cross(to.Pos[d] - to.Pos[a]).Dot(to.Pos[a] - inside) < 0;
                to.Wall(a, turned ? d : b, turned ? b : d, 1, 0);
            }
            Vector3d left = new Vector3d(-0.5, 0, -0.2), right = new Vector3d(0.5, 0, -0.2), mid = new Vector3d(g / 2, 0, -0.2), third = exact.Pos[11] - 0.5 * n;
            foreach (var (i, j) in new[] { (1, 2), (2, 3), (3, 1) }) {
                Wall(exact, 0, i, j, left); Wall(exact, 4, 4 + i, 4 + j, right); Wall(exact, i, j, 4 + j, mid); Wall(exact, i, 4 + j, 4 + i, mid);
                Wall(c, 0, i, j, left); if (i != 1) Wall(c, 4, 4 + i, 4 + j, right);
            }
            Wall(exact, 8, 9, 10, third); Wall(c, 1, 2, 3, left); Wall(c, 5, 6, 7, right);
            foreach (var (i, j) in new[] { (0, 1), (1, 2), (2, 0) }) { Wall(exact, 8 + i, 8 + j, 11, third); Wall(c, 4 + i, 4 + j, 11, third); }
            // rounded: the passage is cut, and the third one is joined to the second (8, 9, 10 merged into 4, 5, 6)
            Assert.True(Keeps(exact, exact));
            Assert.False(Keeps(c, exact, new Dictionary<int, int> { [8] = 4, [9] = 5, [10] = 6 }));
        }

        [Theory]
        [InlineData(1, false)]
        [InlineData(0.6, false)]    // (from here on the part has less than a quarter of the walls of its cell)
        [InlineData(0.3, false)]
        [InlineData(1, false, true)]    // (another cell touches the part at all of its corners: no wall there can come from one cell only)
        [InlineData(0.6, false, true)]
        [InlineData(0.3, false, true)]
        [InlineData(1, true)]       // the tip of the lost cell is left, in the wall 4, 5, 7
        [InlineData(0.6, true)]     // (then it is still there: it has a triangle of its own, and no other cell has a quarter of its walls there)
        public void ALostCell_IsNotFoundInAPartOfAnotherOne(double size, bool tip, bool touched = false)
        {
            // exact: two tetrahedra (0 to 3, 4 to 7) with a passage, one cell, and a flat one (8 to 11) just above the side 4, 5, 6
            Complex exact = new Complex(), c = new Complex();
            const double g = 1e-6;
            exact.Add(-2, 0, 0); exact.Add(0, -1, -1); exact.Add(0, 1, -1); exact.Add(0, 0, 1);
            exact.Add(2, 0, 0); exact.Add(0, -1, -1); exact.Add(0, 1, -1); exact.Add(0, 0, 1);
            var o = new Vector3d(0, 0, -1.0 / 3);
            for (int v = 4; v < 8; ++v) exact.Pos[v] = o + size * (exact.Pos[v] - o) + g * Vector3d.AxisX;
            Vector3d n = (exact.Pos[6] - exact.Pos[4]).Cross(exact.Pos[5] - exact.Pos[4]).Normalized, center = (exact.Pos[4] + exact.Pos[5] + exact.Pos[6]) / 3;
            if (n.Dot(center - o - size * 0.5 * Vector3d.AxisX) < 0) n = -n;
            foreach (int v in new[] { 4, 5, 6 }) exact.Pos.Add(center + (1 - g) * (exact.Pos[v] - center) + g * n);
            exact.Pos.Add((tip ? (exact.Pos[8] + exact.Pos[9]) / 2 : exact.Pos[8]) + 0.1 * g * (center - exact.Pos[4]) + g * n);
            c.Pos.AddRange(exact.Pos);
            void Wall(Complex to, int a, int b, int d, Vector3d inside) {
                bool turned = (to.Pos[b] - to.Pos[a]).Cross(to.Pos[d] - to.Pos[a]).Dot(to.Pos[a] - inside) < 0;
                to.Wall(a, turned ? d : b, turned ? b : d, 1, 0);
            }
            Vector3d left = new Vector3d(-0.5, 0, -0.2), right = o + size * 0.5 * Vector3d.AxisX, mid = o + g / 2 * Vector3d.AxisX;
            foreach (var (i, j) in new[] { (1, 2), (2, 3), (3, 1) }) {
                Wall(exact, 0, i, j, left); Wall(exact, 4, 4 + i, 4 + j, right); Wall(exact, i, j, 4 + j, mid); Wall(exact, i, 4 + j, 4 + i, mid);
                Wall(c, 0, i, j, left);
                if (tip && i == 3) {
                    // (the tip stands on the side 4, 5, 6 at its edge 4, 5, so this triangle looks to the middle of that side)
                    Wall(c, 4, 5, 11, exact.Pos[4] + exact.Pos[5] - center); Wall(c, 5, 7, 11, right); Wall(c, 7, 4, 11, right);
                } else
                    Wall(c, 4, 4 + i, 4 + j, right);
            }
            Wall(c, 1, 2, 3, left); Wall(c, 5, 6, 7, right);
            if (touched) {
                // a bent cell around the edge 4, 7: a high and a low tent over the sides 6, 4, 7 and 4, 5, 7, with their tips in the lines from the middles of these
                Vector3d Tip(int a, double height) {
                    Vector3d m = (exact.Pos[7] - exact.Pos[4]).Cross(exact.Pos[a] - exact.Pos[4]).Normalized, middle = (exact.Pos[4] + exact.Pos[7] + exact.Pos[a]) / 3;
                    return middle + size * height * (m.Dot(middle - right) < 0 ? -m : m);
                }
                int first = exact.Pos.Count;
                Vector3d[] tips = { Tip(6, 1.5), Tip(5, 1.5), Tip(6, 2), Tip(5, 2) };
                foreach (Complex to in new[] { exact, c }) {
                    to.Pos.AddRange(tips);
                    foreach (int k in new[] { 0, 2 }) {
                        // (seen from outside of the cell: the low tent the other way round)
                        void Side(int a, int b, int d) { if (k == 0) to.Wall(a, b, d, 1, 0); else to.Wall(a, d, b, 1, 0); }
                        int over6 = first + k, over5 = first + k + 1;
                        Side(6, 4, over6); Side(7, 6, over6); Side(4, 5, over5); Side(5, 7, over5); Side(4, over5, over6); Side(7, over6, over5);
                    }
                }
                Assert.True(exact.Tris.Skip(exact.Tris.Count - 12).Sum(t => exact.Pos[t.a].Dot(exact.Pos[t.b].Cross(exact.Pos[t.c]))) > 0);
            }
            Assert.True(Keeps(c, exact));
            exact.Tetrahedron(8, 9, 10, 11, 1);
            // rounded: the passage is cut, so there are two cells, and all corners of the flat one are merged into the second
            Assert.True(Keeps(exact, exact));
            var merged = new Dictionary<int, int> { [8] = 4, [9] = 5, [10] = 6 };
            if (!tip) merged[11] = 4;
            bool kept = tip && size < 0.7;
            Assert.Equal(kept, Keeps(c, exact, merged));
            // also if the lost cell comes first
            exact.Tris.Reverse();
            exact.Sheets.Reverse();
            Assert.Equal(kept, Keeps(c, exact, merged));
        }

        [Theory]
        [InlineData(1)]
        [InlineData(0.3)]
        public void ALostHollow_IsNotFoundInAPocketOfTheOutside(double size)
        {
            // exact: a large tetrahedron (0, 8, 9, 10) with a hole 1, 2, 3 in its side x = 0, through which a pocket (4 to 7) is open to the outside, and a flat
            // hollow (11 to 14) just above the side 4, 5, 6 of the pocket
            Complex exact = new Complex(), c = new Complex();
            const double g = 1e-6;
            exact.Add(9, 0, 0); exact.Add(0, -1, -1); exact.Add(0, 1, -1); exact.Add(0, 0, 1);
            var o = new Vector3d(g, 0, -1.0 / 3);
            foreach (Vector3d v in new[] { new Vector3d(2, 0, -1.0 / 3), new Vector3d(0, -1, -1), new Vector3d(0, 1, -1), new Vector3d(0, 0, 1) })
                exact.Pos.Add(o + size * (v + Vector3d.AxisZ / 3));
            exact.Add(0, -8, -5); exact.Add(0, 8, -5); exact.Add(0, 0, 9);
            Vector3d right = o + size * 0.5 * Vector3d.AxisX, large = new Vector3d(5, 0, 0), center = (exact.Pos[4] + exact.Pos[5] + exact.Pos[6]) / 3;
            foreach (int v in new[] { 4, 5, 6 }) exact.Pos.Add(center + (1 - g) * (exact.Pos[v] - center) - g * Vector3d.AxisZ);
            exact.Pos.Add(exact.Pos[11] + 0.1 * g * (center - exact.Pos[4]) - g * Vector3d.AxisZ);
            c.Pos.AddRange(exact.Pos);
            // (inside: a point behind the wall)
            void Wall(Complex to, int a, int b, int d, Vector3d inside, int behind) {
                bool turned = (to.Pos[b] - to.Pos[a]).Cross(to.Pos[d] - to.Pos[a]).Dot(to.Pos[a] - inside) < 0;
                to.Wall(a, turned ? d : b, turned ? b : d, behind, 1 - behind);
            }
            foreach (var (i, j) in new[] { (1, 2), (2, 3), (3, 1) }) {
                foreach (Complex to in new[] { exact, c }) {
                    Wall(to, 0, 7 + i, 7 + j, large, 1); Wall(to, i, j, 7 + j, large, 1); Wall(to, i, 7 + j, 7 + i, large, 1);
                    Wall(to, 4, 4 + i, 4 + j, right, 0);
                }
                Wall(exact, i, j, 4 + j, o - g / 2 * Vector3d.AxisX, 0); Wall(exact, i, 4 + j, 4 + i, o - g / 2 * Vector3d.AxisX, 0);
            }
            Wall(c, 1, 2, 3, large, 1); Wall(c, 5, 6, 7, right, 0);
            Assert.True(Keeps(exact, exact));
            Assert.True(Keeps(c, exact));
            for (int k = 0; k < 4; ++k) Wall(exact, 11 + (k + 1) % 4, 11 + (k + 2) % 4, 11 + (k + 3) % 4, (exact.Pos[11] + exact.Pos[12] + exact.Pos[13] + exact.Pos[14]) / 4, 0);
            Assert.True(Keeps(exact, exact));
            // rounded: the pocket is cut off, and all corners of the hollow are merged into it
            Assert.False(Keeps(c, exact, new Dictionary<int, int> { [11] = 4, [12] = 5, [13] = 6, [14] = 4 }));
        }

        static DMesh3 FromArrays(double[] x, params int[] t)
        {
            var m = new DMesh3();
            for (int i = 0; i < x.Length; i += 3) m.AppendVertex(new Vector3d(x[i], x[i + 1], x[i + 2]));
            for (int i = 0; i < t.Length; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            return m;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ABodyThatComesToTheWallOfItsCell_IsNoLoss(bool contact)
        {
            // a tetrahedron, a bent cell of the same material that touches its corners, and a body of material 2, of three tetrahedra, inside the first one, a few
            // last digits from the edge 1, 2. The rounding brings the body to that edge, so the walls around it join the outer shell of the cell
            int[] tet = { 0, 1, 2, 1, 0, 3, 2, 1, 3, 0, 2, 3 };
            var inputs = new List<DMesh3> {
                FromArrays(new double[] { 6, 4, 4, 4, 3, 3, 4, 5, 3, 4, 4, 5 }, tet),
                FromArrays(new[] { 6, 4, 4, 4, 3, 3, 4, 5, 3, 4, 4, 5, 4.994140625, 5.642578125, 4.654296875, 4.994140625, 2.357421875, 4.654296875,
                             5.103515625, 6.0791015625, 4.873046875, 5.103515625, 1.9208984375, 4.873046875 },
                    4, 2, 0, 4, 3, 2, 5, 0, 1, 5, 1, 3, 4, 0, 5, 5, 3, 4, 0, 2, 6, 2, 3, 6, 1, 0, 7, 3, 1, 7, 7, 0, 6, 6, 3, 7),
                FromArrays(new[] { 4.000000000000002, 3.0000000000000044, 3.0000000000000018, 4.000000000000005, 4.999999999999994, 3.000000000000004,
                             4.6, 4, 3.75, 4.45, 4, 3.85 }, tet),
                FromArrays(new[] { 4.000000000000002, 4.999999999999997, 3.0000000000000013, 4.000000000000002, 4.999999999999986, 3.00000000000002,
                             4.00000000000001, 4.999999999999981, 3.0000000000000075, 4.000000000000001, 4.999999999999998, 3.000000000000001 }, tet),
                FromArrays(new[] { 4, 4.999999999999999, 3.0000000000000018, 4.0000000000000036, 4.999999999999996, 3.0000000000000027,
                             4.000000000000001, 4.999999999999997, 3.000000000000002, 4.45, 4, 3.85 }, tet) };
            if (!contact) MeshTransforms.Translate(inputs[1], 8, 8, 8);
            var p = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[0] <= 0 ? (w[1] > 0 ? 1 : 0) : w.Skip(2).Any(z => z > 0) ? 2 : 1
            };
            Assert.True(p.Compute());
            Assert.True(p.RoundingClean);
            DMesh3 one = p.ExtractMaterial(1), two = p.ExtractMaterial(2);
            Assert.True(one.IsClosed() && two.IsClosed());
            // (without contact the walls around the body stay a part of their own)
            Assert.Equal(contact ? 2 : 3, MeshConnectedComponents.Separate(one).Length);
            Assert.InRange(MeshMeasurements.VolumeArea(one, one.TriangleIndices(), one.GetVertex).x, 2.4632, 2.4633);
            Assert.InRange(MeshMeasurements.VolumeArea(two, two.TriangleIndices(), two.GetVertex).x, 0.05749, 0.05751);
        }

        [Fact]
        public void ACellInTheBodyAtTheWall_IsNoLoss()
        {
            // as above, with a cell of material 1 in the body that touches the far side of the body along its edges, so walls of the body can come from that cell too
            var tet = new[] { 0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2 };
            double[] cell = { 14.119140625, 12.1220703125, 12.1357421875, 12.1015625, 11.0791015625, 11.19921875, 12.2236328125, 13.0009765625, 11.0107421875,
                              12.146484375, 12.19140625, 13.2314453125 };
            double[] side = { 12.8125, 12.142578125, 11.89453125, 12.5478515625, 12.306640625, 12.041015625, 12.50390625, 11.9169921875, 11.994140625 };
            var inputs = new List<DMesh3> {
                FromArrays(cell, tet),
                FromArrays(cell.Concat(new[] { 13.162109375, 13.80859375, 12.63671875, 13.1298828125, 10.5126953125, 12.884765625,
                                               13.2724609375, 14.265625, 12.8076171875, 13.244140625, 10.0849609375, 13.1162109375 }).ToArray(),
                           4, 2, 0, 4, 3, 2, 5, 0, 1, 5, 1, 3, 4, 0, 5, 5, 3, 4, 0, 2, 6, 2, 3, 6, 1, 0, 7, 3, 1, 7, 7, 0, 6, 6, 3, 7),
                FromArrays(new[] { 12.101562500000002, 11.079101562500004, 11.199218750000004, 12.223632812500023, 13.000976562499968, 11.01074218750002 }.Concat(side).ToArray(),
                           0, 1, 2, 0, 3, 1, 0, 2, 4, 0, 4, 3, 1, 3, 2, 2, 3, 4),
                FromArrays(side.Concat(new[] { 12.529296875, 12.10546875, 11.802734375, 12.3916015625, 12.0810546875, 11.541015625 }).ToArray(),
                           0, 1, 3, 1, 2, 3, 2, 0, 3, 1, 0, 4, 2, 1, 4, 0, 2, 4),
                FromArrays(new[] { 12.1015625, 11.0791015625, 11.19921875, 12.101562500000007, 11.079101562500057, 11.199218750000018,
                                   12.101562500000007, 11.079101562500007, 11.199218750000007, 12.101562500000012, 11.079101562500012, 11.19921875000001 },
                           0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3),
                FromArrays(new[] { 12.10156250000001, 11.079101562500012, 11.199218750000016, 12.101562500000002, 11.079101562500004, 11.199218750000004,
                                   12.101562500000002, 11.079101562500005, 11.199218750000002, 12.50390625, 11.9169921875, 11.994140625 }, tet) };
            var p = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[0] <= 0 ? (w[1] > 0 ? 1 : 0) : w[3] > 0 ? 1 : w[2] > 0 || w[4] > 0 || w[5] > 0 ? 2 : 1
            };
            Assert.True(p.Compute());
            Assert.True(p.RoundingClean);
            DMesh3 one = p.ExtractMaterial(1);
            Assert.True(one.IsClosed());
            Assert.Equal(3, MeshConnectedComponents.Separate(one).Length);
            Assert.InRange(MeshMeasurements.VolumeArea(one, one.TriangleIndices(), one.GetVertex).x, 2.4089, 2.4090);
        }

        [Theory]
        [InlineData(true, 20)]
        [InlineData(false, 20)]
        [InlineData(true, 60)]      // thinner than the last digit
        [InlineData(false, 60)]
        public void ALayerAroundABody_IsThinThoughItHoldsMuch(bool kept, int digits)
        {
            // exact: a thin layer (0 to 7 outside, 8 to 15 inside) around a body of material 2, and elsewhere a cell of two boxes (16 to 23, 24 to 31) with a passage
            Complex exact = new Complex(), c = new Complex();
            const double g = 1e-6;
            double thin = Math.Pow(2, -digits);
            exact.Corners(1, 1, 1, 2, 2, 2); exact.Corners(1 + thin, 1 + thin, 1 + thin, 2 - thin, 2 - thin, 2 - thin);
            exact.Corners(2.5, 0, 0, 3.5, 1, 1); exact.Corners(3.5 + g, 0, 0, 5, 1, 1);
            // (the lost layer in turned boxes: along the axes a corner of the body that is rounded to one of the layer is taken for a point in it. The one that is
            // kept is merged into the first box and would be on top of its walls if turned)
            Vector3d Turn(Vector3d p) => kept ? p : new Vector3d(p.x + p.y, p.y - p.x + p.z, p.z + 2 * p.x);
            for (int i = 0; i < exact.Pos.Count; ++i) exact.Pos[i] = Turn(exact.Pos[i]);
            for (int i = 0; i < 8; ++i) {
                Vector3d inwards = Turn(new Vector3d((i & 1) == 0 ? 1 : -1, (i & 2) == 0 ? 1 : -1, (i & 4) == 0 ? 1 : -1));
                exact.Points[8 + i] = Moved(exact.Pos[i], (int)inwards.x, (int)inwards.y, (int)inwards.z, digits);
            }
            c.Pos.AddRange(exact.Pos);
            exact.Box(0, 1, 0); exact.Box(8, 2, 1); exact.TwoBoxes(16, 24, 1);
            Assert.True(Keeps(exact, exact));
            // rounded: the passage is cut, and the corners of the layer and of the first box are merged. Either the layer is left there or that box
            c.Box(24, 1, 0);
            if (kept) { c.Box(0, 1, 0); c.Box(8, 2, 1); }
            else { c.Box(16, 1, 0); c.Box(8, 2, 0); }
            Assert.Equal(kept, Keeps(c, exact, Enumerable.Range(0, 8).ToDictionary(i => kept ? 16 + i : i, i => kept ? i : 16 + i)));
        }

        [Fact]
        public void ALostLayer_IsNotFoundInAThinPartWithACornerOfItsOwn()
        {
            // exact: a layer (0 to 7), and elsewhere a cell of a part that is as thin (8 to 15) and a box (16 to 23) with a passage
            Complex exact = new Complex(), c = new Complex();
            const double g = 1e-6;
            exact.Corners(0, 0, 0, 0.9, 0.9, g); exact.Corners(2, 0, 0, 3, 1, g); exact.Corners(3 + g, 0, 0, 5, 1, g);
            c.Pos.AddRange(exact.Pos);
            exact.Box(0, 1, 0); exact.TwoBoxes(8, 16, 1);
            Assert.True(Keeps(exact, exact));
            // rounded: the passage is cut, and the layer is merged into the thin part, all but the last corner of that. The volumes do not tell them apart
            c.Box(8, 1, 0); c.Box(16, 1, 0);
            Assert.False(Keeps(c, exact, Enumerable.Range(0, 7).ToDictionary(i => i, i => 8 + i)));
        }

        [Fact]
        public void TheSizeOfACellIsWithoutWhatItHolds()
        {
            // material 1: a box of size 8 with a hollow of size 6, a box of size 4 in it with a hollow of size 2; and beside this one, in the box around it, a
            // tetrahedron and a small hollow of the first box that lies in the box around the tetrahedron, but not in it
            var pos = new List<Vector3d>();
            var tris = new List<Index3i>();
            var shell = new List<int>();
            var bounds = new List<double>();
            int Add(DMesh3 m, bool turned, double bound) {
                int first = pos.Count, number = tris.Count;
                pos.AddRange(m.Vertices()); bounds.AddRange(m.Vertices().Select(v => bound));
                foreach (Index3i t in m.Triangles()) { tris.Add(turned ? new Index3i(first + t.b, first + t.a, first + t.c) : new Index3i(first + t.a, first + t.b, first + t.c)); shell.Add(number); }
                return number;
            }
            DMesh3 Cube(double size, double x = 0) => ScenarioParts.Box(new Vector3d(x, 0, 0) - 0.5 * size * Vector3d.One, new Vector3d(x, 0, 0) + 0.5 * size * Vector3d.One);
            void Check(int s, double area, double volume, double bound) {
                ExactMeshPartition.ExactComplexFans fans = new Complex().Spots().Fans;
                // (the order of the shells does not matter)
                int last = tris.Count - 1;
                List<Index3i> turned = Enumerable.Reverse(tris).ToList();
                int[] turnedShell = Enumerable.Reverse(shell).Select(q => last - q).ToArray();
                foreach (ExactMeshPartition.ExactComplexFans.CellSize size in new[] {
                    fans.shells_with_size(tris, shell.ToArray(), pos.ToArray(), bounds.ToArray(), false).Net(s),
                    fans.shells_with_size(turned, turnedShell, pos.ToArray(), bounds.ToArray(), false).Net(last - s) }) {
                    Assert.Equal(area, size.Area2 / 2, 9); Assert.Equal(volume, size.Volume6 / 6, 9); Assert.Equal(bound, size.Bound);
                }
            }
            int small = Add(Cube(4), false, 1), inSmall = Add(Cube(2), true, 2), hollow = Add(Cube(6), true, 4), large = Add(Cube(8), false, 3);
            Check(large, 6 * (64 + 36), 512 - 216, 4);
            Check(small, 6 * (16 + 4), 64 - 8, 2);
            int tetrahedron = Add(FromArrays(new double[] { 10, 0, 0, 14, 0, 0, 10, 4, 0, 10, 0, 4 }, 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3), false, 1);
            Add(ScenarioParts.Box(new Vector3d(12, 2, 2), new Vector3d(13, 3, 3)), true, 1);
            int around = Add(Cube(40), false, 1);
            Check(tetrahedron, 24 + 8 * Math.Sqrt(3), 64.0 / 6, 1);
            Check(around, 6 * 1600 + 6, 64000 - 1, 1);
            Add(ScenarioParts.Box(new Vector3d(10.5, 0.5, 0.5), new Vector3d(11.5, 1.5, 1.5)), true, 1);
            Check(tetrahedron, 24 + 8 * Math.Sqrt(3) + 6, 64.0 / 6 - 1, 1);
            Check(small, 6 * (16 + 4), 64 - 8, 2);
        }

        // the volumes of the cells of a material without what they hold, by the exact points and in two orders of the triangles
        static double[] NetVolumes(ExactPoint3[] points, params int[][] shells)
        {
            double[] first = null;
            foreach (bool turned in new[] { false, true }) {
                int[] order = Enumerable.Range(0, shells.Length).ToArray();
                if (turned) Array.Reverse(order);
                var tris = new List<Index3i>();
                var shell = new List<int>();
                var number = new int[shells.Length];
                foreach (int s in order) {
                    number[s] = tris.Count;
                    for (int i = 0; i < shells[s].Length; i += 3) { shell.Add(number[s]); tris.Add(new Index3i(shells[s][i], shells[s][i + 1], shells[s][i + 2])); }
                }
                var fans = new ExactMeshPartition.ExactComplexFans(points, new Index3i[0], new int[0], new List<Index2i>());
                ExactMeshPartition.ExactComplexFans.ShellsOf of = fans.shells_with_size(tris, shell.ToArray(), points.Select(p => p.ToVector3d()).ToArray(), new double[points.Length], true);
                double[] volumes = number.Select(s => of.Cells.Contains(s) ? of.Net(s).Volume6 / 6 : 0).ToArray();
                if (first == null) first = volumes;
                Assert.Equal(first, volumes);
            }
            return first;
        }

        static int[] Turned(int[] shell) => Enumerable.Range(0, shell.Length).Select(i => shell[i % 3 == 0 ? i : i % 3 == 1 ? i + 1 : i - 1]).ToArray();

        // the same triangles from another corner on
        static int[] Started(int[] shell, int corner) => Enumerable.Range(0, shell.Length).Select(i => shell[i - i % 3 + (i + corner) % 3]).ToArray();

        // six corners at a distance from a middle, along the axes
        static readonly int[] Octahedron = { 0, 2, 4, 2, 1, 4, 1, 3, 4, 3, 0, 4, 2, 0, 5, 1, 2, 5, 3, 1, 5, 0, 3, 5 };
        static IEnumerable<ExactPoint3> OctahedronAt(int x, int y, int z, int r)
        {
            foreach (int k in new[] { 0, 1, 2 })
                foreach (int side in new[] { r, -r })
                    yield return ExactPoint3.FromInteger(x + (k == 0 ? side : 0), y + (k == 1 ? side : 0), z + (k == 2 ? side : 0));
        }

        [Fact]
        public void WhatLiesInACell_IsFoundThoughTheRayMeetsItsEdges()
        {
            // a small hollow at each place of a grid, in an octahedron or beside it, seen along the edges and corners of it
            int[] hollow = Turned(Octahedron).Select(v => v + 6).ToArray();
            int inside = 0;
            for (int x = -8; x <= 8; ++x)
                for (int y = -8; y <= 8; ++y)
                    for (int z = -8; z <= 8; ++z) {
                        int far = Math.Abs(x) + Math.Abs(y) + Math.Abs(z);
                        if (far >= 5 && far <= 7) continue;      // (they would touch or cross)
                        double[] net = NetVolumes(OctahedronAt(0, 0, 0, 6).Concat(OctahedronAt(x, y, z, 1)).ToArray(), Started(Octahedron, inside % 3), Started(hollow, far % 3));
                        Assert.Equal((288 - (far < 5 ? 4.0 / 3 : 0)), net[0], 9);
                        if (far < 5) inside++;
                    }
            Assert.Equal(129, inside);
        }

        [Fact]
        public void WhatLiesInACell_IsDecidedAtTheExactPoints()
        {
            // a tetrahedron with a small hollow whose first corner (1/5, 2/5, 2/5) - 2^-70 lies below the side x + y + z = 1. Rounded it lies above it
            int[] tetrahedron = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };
            BigInteger one = BigInteger.One << 70;
            ExactPoint3 Fifths(int x, int y, int z, int down) => ExactPoint3.Create(x * one - 5 * down, y * one - 5 * down, z * one - 5 * down, 5 * one);
            ExactPoint3[] points = { Fifths(0, 0, 0, 0), Fifths(5, 0, 0, 0), Fifths(0, 5, 0, 0), Fifths(0, 0, 5, 0),
                                     Fifths(1, 2, 2, 1), Fifths(1, 1, 1, 0), Fifths(2, 1, 1, 0), Fifths(1, 2, 1, 0) };
            Vector3d corner = points[4].ToVector3d();
            Assert.True(new BigInteger(corner.x * Math.Pow(2, 60)) + new BigInteger(corner.y * Math.Pow(2, 60)) + new BigInteger(corner.z * Math.Pow(2, 60)) > BigInteger.One << 60);
            double[] net = NetVolumes(points, tetrahedron, Turned(new[] { 4, 5, 6, 4, 7, 5, 4, 6, 7, 5, 7, 6 }));
            Assert.Equal((1 - 1.0 / 125) / 6, net[0], 12);

            // a box, a hollow in it, a cell in the hollow and a hollow in that: all but the last within the last digit of each other, so all have one volume
            points = Enumerable.Range(0, 4).SelectMany(k => Enumerable.Range(0, 8).Select(i =>
                Moved(new Vector3d(4 + (i & 1), 4 + (i >> 1 & 1), 4 + (i >> 2)), (i & 1) == 0 ? 1 : -1, (i & 2) == 0 ? 1 : -1, (i & 4) == 0 ? 1 : -1, k == 3 ? 2 : 60 - k))).ToArray();
            var box = new Complex();
            box.Box(0, 1, 0);
            int[] cube = box.Tris.SelectMany(t => new[] { t.a, t.b, t.c }).ToArray();
            int[] Shell(int k) => (k % 2 == 0 ? cube : Turned(cube)).Select(v => v + 8 * k).ToArray();
            net = NetVolumes(points, Shell(0), Shell(1), Shell(2), Shell(3));
            Assert.Equal(0, net[0], 12);
            Assert.Equal(1 - 1.0 / 8, net[2], 12);

            // a hollow that touches a turned block with all of its corners, and one with a corner in a wall of it, that is no corner of the wall
            // (each corner with another denominator, as the points of an arrangement)
            ExactPoint3 Block(int x, int y, int z, int w = 1) => ExactPoint3.CreateUnreduced((10 + x) * w, (20 + y) * w, (30 + 10 * z + 3 * x + y) * w, w);
            points = Enumerable.Range(0, 8).Select(i => Block(i & 1, i >> 1 & 1, i >> 2, 1 + i)).ToArray();
            int[] touching = Turned(new[] { 0, 3, 5, 0, 6, 3, 0, 5, 6, 3, 6, 5 });
            for (int first = 0; first < 4; ++first)
                for (int from = 0; from < 3; ++from)
                    Assert.Equal(10 - 10.0 / 3, NetVolumes(points, Started(cube, from), Started(touching.Skip(3 * first).Concat(touching.Take(3 * first)).ToArray(), from))[0], 12);
            points = Enumerable.Range(0, 8).Select(i => Block(7 * (i & 1), 7 * (i >> 1 & 1), 7 * (i >> 2))).Concat(new[] { Block(0, 2, 3), Block(1, 2, 3), Block(1, 3, 3), Block(1, 2, 4) }).ToArray();
            net = NetVolumes(points, cube, Turned(new[] { 8, 10, 9, 8, 9, 11, 8, 11, 10, 9, 10, 11 }));
            Assert.Equal(3430 - 10.0 / 6, net[0], 9);

            // a triangle less than the last digit below a box, or as far above its lower side
            points = Enumerable.Range(0, 8).Select(i => ExactPoint3.FromInteger(4 + 3 * (i & 1), 4 + 2 * (i >> 1 & 1), 4 + (i >> 2))).ToArray();
            foreach (int above in new[] { -1, 1 }) {
                ExactPoint3[] with = points.Concat(new[] { new Vector3d(6, 5, 4), new Vector3d(5, 5, 4), new Vector3d(6, 4.5, 4) }.Select(p => Moved(p, 0, 0, above, 60))).ToArray();
                var fans = new ExactMeshPartition.ExactComplexFans(with, new Index3i[0], new int[0], new List<Index2i>());
                Vector3d[] rounded = with.Select(p => p.ToVector3d()).ToArray();
                Assert.Equal(above > 0, fans.shell_is_inside(new List<Index3i> { new Index3i(8, 9, 10) }, new ExactMeshPartition.ShellWalls(rounded, box.Tris), rounded));
            }
        }

        [Fact]
        public void EachPartHasABoundOfItsOwn()
        {
            Complex c = Cells((1, 0), (1, 0));
            ExactMeshPartition.TinySpots s = c.Spots();
            s.VComp = Enumerable.Range(0, 8).Select(v => v / 4).ToArray();
            s.CompMaxAbs = new double[] { 5, 5 }; s.CompDiag = new[] { Diagonal, 3 * Diagonal };
            Assert.Equal(Enumerable.Range(0, 8).Select(v => s.Owner.RoundingMaxDisplacement * Diagonal * (v < 4 ? 1 : 3)), s.bounds_of_vertices());
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ABodyCloseToTheWallOfAnInnerCell_IsNoLossOfTheOuterOne(bool touched)
        {
            // a cell in a hollow of another one, with a body whose corners lie a few last digits from an edge of it, one of them within the last digit of a side; and a
            // bent cell that touches the corners of the outer cell, so no wall of that one can only come from it
            int[] tet = { 0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2 }, turned = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };
            double[] outer = { 14.9619140625, 12.1640625, 12.298828125, 11.7763671875, 10.478515625, 10.7451171875, 11.8779296875, 13.8388671875, 10.7548828125,
                               11.7392578125, 12.259765625, 13.8974609375 };
            var inputs = new List<DMesh3> {
                FromArrays(new[] { 14.072265625, 12.171875, 12.158203125, 12.0810546875, 11.1181640625, 11.1875, 12.14453125, 13.21875, 11.193359375, 12.0576171875, 12.2314453125, 13.1572265625 }, tet),
                FromArrays(new[] { 14.443359375, 12.1689453125, 12.216796875, 11.9541015625, 10.8515625, 11.0029296875, 12.033203125, 13.4775390625, 11.0107421875,
                                   11.9248046875, 12.2431640625, 13.4658203125 }, tet),
                FromArrays(outer, tet),
                FromArrays(outer.Concat(new[] { 13.4501953125, 14.82421875, 13.3837890625, 13.33984375, 9.59375, 13.47265625,
                                                13.6474609375, 15.5146484375, 13.7392578125, 13.51171875, 8.9130859375, 13.859375 }).ToArray(),
                           4, 2, 0, 4, 3, 2, 5, 0, 1, 5, 1, 3, 4, 0, 5, 5, 3, 4, 0, 2, 6, 2, 3, 6, 1, 0, 7, 3, 1, 7, 7, 0, 6, 6, 3, 7),
                FromArrays(new[] { 12.0810546875, 11.118164062500004, 11.187500000000005, 12.144531250000005, 13.218749999999996, 11.193359375000004, 12.7705078125, 12.1884765625, 11.923828125,
                                   12.4892578125, 12.3310546875, 12.0498046875, 12.453125, 11.9677734375, 12.0244140625 }, 0, 1, 2, 0, 4, 1, 0, 2, 4, 1, 3, 2, 1, 4, 3, 2, 3, 4),
                FromArrays(new[] { 12.081054687500036, 11.118164062500025, 11.187500000000018, 12.0810546875, 11.118164062500012, 11.18750000000002,
                                   12.081054687500009, 11.118164062500103, 11.187500000000004, 12.453125, 11.9677734375, 12.0244140625 }, tet),
                FromArrays(new[] { 12.0810546875, 11.1181640625, 11.1875, 12.081054687500002, 11.11816406250005, 11.187500000000004,
                                   12.0810546875, 11.118164062500005, 11.187500000000007, 12.453125, 11.9677734375, 12.0244140625 }, turned),
                FromArrays(new[] { 12.08105468750005, 11.118164062500036, 11.187500000000037, 12.081054687500002, 11.118164062500002, 11.187500000000002,
                                   12.0810546875, 11.118164062500005, 11.187500000000007, 12.453125, 11.9677734375, 12.0244140625 }, turned),
                FromArrays(new[] { 12.0810546875, 11.1181640625, 11.1875, 12.0810546875, 11.118164062500004, 11.187500000000005,
                                   12.0810546875, 11.118164062500005, 11.187500000000007, 12.08105468750003, 11.118164062500018, 11.187500000000016 }, tet) };
            if (!touched) MeshTransforms.Translate(inputs[3], 32, 32, 32);
            var p = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[0] > 0 ? (w.Skip(4).Any(z => z > 0) ? 2 : 1) : w[1] > 0 ? 0 : w[2] > 0 || w[3] > 0 ? 1 : 0
            };
            Assert.True(p.Compute());
            Assert.True(p.RoundingClean);
            foreach (int m in new[] { 1, 2 }) {
                DMesh3 one = p.ExtractMaterial(m);
                Assert.True(one.IsClosed());
                Assert.Equal(p.ExactMaterialVolumes[m].Mid, MeshMeasurements.VolumeArea(one, one.TriangleIndices(), one.GetVertex).x, 4);
            }
        }

        [Fact]
        public void ACellGainsNoMoreVolumeThanItsBoundAllows()
        {
            const double d = 1.0 / 1024;
            // a box of the given size, with all walls moved outwards
            ExactMeshPartition.ExactComplexFans.CellSize Size(Vector3d size, double moved, double bound, double at = 0) {
                Vector3d half = 0.5 * size + moved * Vector3d.One;
                var at0 = new Vector3d(at, 0, 0);
                DMesh3 box = ScenarioParts.Box(at0 - half, at0 + half);
                return ExactMeshPartition.ExactComplexFans.CellSize.Of(box.Triangles().ToList(), box.Vertices().ToArray(), Enumerable.Repeat(bound, box.MaxVertexID).ToArray());
            }
            Assert.Equal(24, Size(Vector3d.One, 0.5, 0).Area2 / 2);
            Assert.Equal(2.0 / 3, Size(new Vector3d(1, 1.0 / 3, 1.0 / 3), 0, 0, (double)(1L << 40)).Volume6, 12);
            // at most twice the bound times both areas
            var one = new ExactMeshPartition.ExactComplexFans.CellSize { Area2 = 2 * 5, Volume6 = 6 * 7, Bound = d };
            Assert.True(new ExactMeshPartition.ExactComplexFans.CellSize { Area2 = 2 * 3, Volume6 = 6 * (7 + 2 * d * 8), Bound = d }.CanComeFrom(one));
            Assert.False(new ExactMeshPartition.ExactComplexFans.CellSize { Area2 = 2 * 3, Volume6 = 6 * (7 + 2.01 * d * 8), Bound = d }.CanComeFrom(one));
            // whatever the shape, a cell whose walls moved by the bound still fits; one that got much thicker does not
            foreach (Vector3d size in new[] { new Vector3d(1, 1, 1), new Vector3d(1, 1, 0.001), new Vector3d(1, 1, 1e-9), new Vector3d(1, 0.001, 0.001), new Vector3d(1, 1e-9, 1e-9),
                                              new Vector3d(1e-9, 1e-9, 1e-9) }) {
                Assert.True(Size(size, d, d).CanComeFrom(Size(size, 0, d)));
                Assert.True(Size(size, d, 0).CanComeFrom(Size(size, 0, d)) && Size(size, d, d).CanComeFrom(Size(size, 0, 0)));
                Assert.True(Size(size, 0, d).CanComeFrom(Size(size, d, d)) && Size(size, 0, d).CanComeFrom(Size(size, 16 * d, d)));
                Assert.False(Size(size, 16 * d, d).CanComeFrom(Size(size, 0, d)));
            }
        }

        [Theory]
        [InlineData(1, true)]       // 1 % of the walls
        [InlineData(4.8, true)]     // 23 %
        [InlineData(5.1, false)]    // 26 %
        public void ASmallPartOfAnotherCell_IsNoJoin(double l, bool kept)
        {
            // a large tetrahedron (4 to 7, with 8, 9, 10 on the edges at 4) and a small one (0 to 3) in its corner at 4, with 1, 2, 3 at the places of 8, 9, 10
            Complex exact = new Complex(), c = new Complex();
            exact.Add(-0.25 * l, -0.25 * l, -0.25 * l); exact.Add(-l, 0, 0); exact.Add(0, -l, 0); exact.Add(0, 0, -l);
            exact.Add(0, 0, 0); exact.Add(-8, 0, 0); exact.Add(0, -8, 0); exact.Add(0, 0, -8);
            exact.Add(-l, 0, 0); exact.Add(0, -l, 0); exact.Add(0, 0, -l);
            c.Pos.AddRange(exact.Pos);
            // (inside: a point of the cell)
            void Wall(Complex to, int a, int b, int d, double inside)
            {
                bool turned = (to.Pos[b] - to.Pos[a]).Cross(to.Pos[d] - to.Pos[a]).Dot(to.Pos[a] - inside * Vector3d.One) < 0;
                to.Wall(a, turned ? d : b, turned ? b : d, 1, 0);
            }
            exact.Tetrahedron(0, 1, 2, 3, 1);
            foreach (Complex to in new[] { exact, c }) {
                int first = to == exact ? 8 : 1;
                Wall(to, 5, 6, 7, -2);
                for (int i = 0; i < 3; ++i) {
                    int j = (i + 1) % 3;
                    Wall(to, first + i, 5 + i, 5 + j, -2);
                    Wall(to, first + i, 5 + j, first + j, -2);
                    Wall(to, 4, first + i, first + j, to == exact ? -2 : -0.05 * l);
                    // rounded: the corner at 4 goes to the small one, whose fourth wall now closes the large one
                    if (to == c) Wall(to, 0, first + i, first + j, -0.05 * l);
                }
            }
            Wall(c, 1, 2, 3, -2);
            Assert.True(Keeps(exact, exact));
            Assert.Equal(kept, Keeps(c, exact, new Dictionary<int, int> { [8] = 1, [9] = 2, [10] = 3 }));
        }

        [Fact]
        public void ACellThinnerThanTheLastDigit_IsACell()
        {
            // a tetrahedron 2^-60 high at coordinates of about 1, and another one. Only the second is left
            var exact = new List<ExactPoint3>();
            var c = new Complex();
            BigInteger one = BigInteger.One << 60;
            void Point(double x, double y, double z, int more) {
                c.Add(x, y, z);
                exact.Add(ExactPoint3.Create(new BigInteger(x * (double)one), new BigInteger(y * (double)one), new BigInteger(z * (double)one) + more, one));
            }
            Point(1, 1, 1, 0); Point(2, 1, 1, 0); Point(1, 2, 1, 0); Point(1.25, 1.25, 1, 1); Point(4, 4, 4, 0); Point(5, 4, 4, 0); Point(4, 5, 4, 0); Point(4, 4, 5, 0);
            c.Wall(0, 2, 1, 1, 0); c.Wall(2, 0, 3, 1, 0); c.Wall(1, 2, 3, 1, 0); c.Wall(0, 1, 3, 1, 0);
            c.Tetrahedron(4, 5, 6, 7, 1);
            var fans = new ExactMeshPartition.ExactComplexFans(exact.ToArray(), c.Tris, c.Sheets, c.Keys);
            Vector3d[] pos = c.Pos.ToArray();
            var lost = new ExactMeshPartition.LostCells();
            Assert.False(fans.KeepsCells(pos, pos, new double[pos.Length], c.Tris.GetRange(4, 4), c.Sheets.GetRange(4, 4), c.Keys, lost));
            // it is named, for the certified absorption
            Assert.Equal(1, Assert.Single(lost.Materials));
            AxisAlignedBox3d box = Assert.Single(lost.Boxes);
            Assert.Equal((new Vector3d(1, 1, 1), new Vector3d(2, 2, 1)), (box.Min, box.Max));
        }

        [Theory]
        [InlineData(4, 4, 5)]
        [InlineData(5, 4, 4)]
        [InlineData(4, 5, 4)]
        public void ATriangleWithAVertexTwice_IsNoContact(int u, int v, int w)
        {
            // it is a defect of its own; its two corners at one vertex are not two parts of the material that touch there
            Complex exact = new Complex(), c = new Complex();
            foreach (double at in new[] { 0.0, 5.0 }) {
                int o = exact.Add(at, 0, 0);
                exact.Add(at + 1, 0, 0); exact.Add(at, 1, 0); exact.Add(at, 0, 1);
                exact.Tetrahedron(o, o + 1, o + 2, o + 3, 1);
            }
            c.Pos.AddRange(exact.Pos);
            c.Tetrahedron(0, 1, 2, 3, 1);
            Assert.True(c.Spots(exact).Audit());
            c.Wall(u, v, w, 1, 0);
            ExactMeshPartition.TinySpots s = c.Spots(exact);
            Assert.Single(s.Degenerate);
            Assert.DoesNotContain(s.Places, place => !place.Shell);
        }

        [Fact]
        public void ATriangleWithoutArea_FailsTheAudit()
        {
            // a tetrahedron with a very flat cap on one side, whose tip is close to an edge
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(0, 1, 0); c.Add(0, 0, 1); c.Add(0.5, -1e-16, 1e-16);
            c.Wall(0, 2, 1, 1, 0); c.Wall(0, 3, 2, 1, 0); c.Wall(1, 2, 3, 1, 0);
            c.Wall(0, 1, 4, 1, 0); c.Wall(1, 3, 4, 1, 0); c.Wall(3, 0, 4, 1, 0);
            ExactMeshPartition.TinySpots s = c.Spots();
            Assert.Equal(3, Assert.Single(s.Degenerate));
            Assert.Empty(s.Crossing);
            Assert.Empty(s.Double);
            Assert.Empty(s.Places);
            Assert.False(s.Audit());
        }

        [Fact]
        public void ACellTurnedOver_FailsTheAudit()
        {
            Complex exact = Cells((1, 0), (1, 0)), c = new Complex();
            Assert.True(exact.Spots().Audit());
            c.Pos.AddRange(exact.Pos);
            c.Tetrahedron(0, 1, 2, 3, 1);
            c.Tetrahedron(4, 5, 6, 7, 1);
            for (int i = 4; i < 8; ++i) c.Tris[i] = new Index3i(c.Tris[i].a, c.Tris[i].c, c.Tris[i].b);
            ExactMeshPartition.TinySpots s = c.Spots(exact);
            Assert.True(Assert.Single(s.Places).Shell);
            Assert.False(s.Audit());
        }

        [Fact]
        public void TwoWallsAtOnePlace_FailTheAudit()
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(0, 1, 0); c.Add(0, 0, 1); c.Add(0, 0, -1);
            c.Tetrahedron(0, 1, 2, 3, 1);
            c.Tetrahedron(0, 1, 2, 4, 2);
            ExactMeshPartition.TinySpots s = c.Spots();
            Assert.NotEmpty(s.Double);
            Assert.Empty(s.Places);
            Assert.False(s.Audit());
        }

        [Fact]
        public void AContactOfTheExactPartition_IsNoPinchAfterAMerge()
        {
            // two tetrahedra of a material that touch at the vertex 0 in the exact complex too; the corners 4, 5, 6 of the second are merged into 7, 8, 9
            Complex exact = new Complex(), c = new Complex();
            exact.Add(0, 0, 0); exact.Add(1, 0, 0); exact.Add(0, 1, 0); exact.Add(0, 0, 1); exact.Add(-1, 0, 0); exact.Add(0, -1, 0); exact.Add(0, 0, -1);
            for (int v = 4; v < 7; ++v) exact.Pos.Add(exact.Pos[v]);
            c.Pos.AddRange(exact.Pos);
            foreach (Complex to in new[] { exact, c }) {
                int o = to == exact ? 4 : 7;
                to.Tetrahedron(0, 1, 2, 3, 1);
                to.Tetrahedron(0, o, o + 1, o + 2, 1);
            }
            Assert.Equal(0, Collapse(c.Spots(exact, new Dictionary<int, int> { [4] = 7, [5] = 8, [6] = 9 })).pinches(new List<int> { 0 }, int.MaxValue));
            Assert.Equal(1, Collapse(c.Spots(exact)).pinches(new List<int> { 0 }, int.MaxValue));
        }

        [Fact]
        public void AFlatPieceBetweenMergedCorners_GoesToItsNeighbour()
        {
            // as AFlatPieceThatTheRoundingCutOff_GoesToItsNeighbour, with all corners around the vertex merged into others
            Complex c = Hanging(Thin), exact = new Complex();
            for (int v = 1; v < 7; ++v) c.Pos.Add(c.Pos[v]);
            for (int i = 0; i < 6; ++i) exact.Wall(0, 7 + i, 7 + (i + 1) % 6, 1, 0);
            ExactMeshPartition.TinySpots s = c.Spots(exact, Enumerable.Range(1, 6).ToDictionary(v => v + 6, v => v));
            s.TryClean();
            Assert.Equal(1, s.FilledPieces);
            s = c.Spots(exact);
            s.TryClean();
            Assert.Equal(0, s.FilledPieces);
        }

        [Fact]
        public void CornersOfTwoExactFans_SayNothing()
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(0, 1, 0); c.Add(0, 0, 1); c.Add(0, 0, -1); c.Add(0.3, 0.3, -0.1);
            c.Tetrahedron(0, 1, 2, 3, 1);
            foreach (var (i, j) in new[] { (0, 1), (1, 2), (2, 0) }) { c.Wall(i, j, 5, 1, 0); c.Wall(j, i, 4, 1, 0); }
            var fans = new ExactMeshPartition.ExactComplexFans(c.Pos.Select(Exact).ToArray(), c.Tris, c.Sheets, c.Keys);
            Assert.False(FromOneFan(fans, 1, 0, new[] { 1 }, new[] { 2 }));
        }

        // a long double cone of material 2 with n corners around, turned over, smaller than the bound, and a cell far from it. It goes when the corners around
        // are drawn together
        static Complex DoubleCone(int n)
        {
            var c = new Complex();
            c.Add(0, 0, 0.4 * Bound); c.Add(0, 0, -0.4 * Bound);
            for (int i = 0; i < n; ++i) c.Add(0.05 * Bound * Math.Cos(2 * Math.PI * i / n), 0.05 * Bound * Math.Sin(2 * Math.PI * i / n), 0);
            for (int i = 0; i < n; ++i) {
                int u = 2 + i, v = 2 + (i + 1) % n;
                c.Wall(v, u, 0, 2, 0);
                c.Wall(u, v, 1, 2, 0);
            }
            int o = c.Pos.Count;
            c.Add(2, 2, 2); c.Add(4, 2, 2); c.Add(2, 4, 2); c.Add(2, 2, 4);
            c.Tetrahedron(o, o + 1, o + 2, o + 3, 2);
            return c;
        }

        [Fact]
        public void APlaceWithVeryManyVertices_IsLeft()
        {
            foreach (int n in new[] { 256, 257 }) {
                Complex c = DoubleCone(n);
                Assert.Equal(n == 256, Collapse(c.Spots(OneShell(c.Pos.Count))).TryDraw(Enumerable.Range(0, n + 2).ToArray(), true));
                // (a shell of more than 512 triangles is no place)
                Assert.Equal(n == 256 ? 1 : 0, c.Spots(OneShell(c.Pos.Count)).Places.Count(place => place.Shell));
            }
        }

        [Fact]
        public void AVeryLongRing_IsLeft()
        {
            // the ring from 4 to 5 goes along a circle around the vertex 0, with this many vertices in all
            foreach (int n in new[] { 256, 257 }) {
                var ring = new List<double>();
                for (int i = 1; i < n - 1; ++i) {
                    double at = Math.PI * (1 + 0.5 * i / (n - 1));
                    ring.Add(2 * Math.Cos(at)); ring.Add(2 * Math.Sin(at));
                }
                Complex c = Layer(ring.ToArray(), 0, Thin, out int apex);
                Assert.Equal(n == 256, Collapse(c.Spots(OneFan(apex))).TryCut(0));
            }
        }

        [Fact]
        public void ACapOnATriangleOfTheMaterial_CancelsIt()
        {
            // a flat tetrahedron: the ring round its corner 0 is its fourth triangle
            ExactMeshPartition.SpotCollapse spots = Collapse(Hanging(Thin).Spots(OneFan()));
            Assert.True(spots.TryCut(0));
            spots.Compact(out Index3i[] tris, out _, out _);
            Assert.Equal(4, tris.Length);
            Assert.All(tris, t => Assert.True(t.a < 4 && t.b < 4 && t.c < 4));
        }

        [Fact]
        public void ACutThatHelpsNothing_LeavesNoTrace()
        {
            // (with material 3 above and 2 below, the cut would make a wall between them, turned the other way than the one between 1 and 2)
            foreach (bool three in new[] { false, true })
                foreach (bool crossed in new[] { false, true }) {
                    double t = Thin;
                    Complex c = Layer(new double[] { -2, -2 }, three ? 2 : 0, t, out int apex, three ? 3 : 0);
                    int n = c.Pos.Count;
                    if (crossed) {
                        // material 4 inside of material 1 reaches up between the cap and the upper side of the layer
                        c.Add(-1.4, -1.4, -0.3); c.Add(-1.2, -1.4, -0.3); c.Add(-1.3, -1.2, -0.3); c.Add(-1.3, -1.3, 0.5 * t);
                        c.Tetrahedron(n, n + 1, n + 2, n + 3, 4, 1);
                    } else {
                        // a third part of the material at the vertex, so that it still touches itself there without the layer
                        c.Add(-2, 0, 2); c.Add(-2, 1, 2); c.Add(-1, 1, 2);
                        c.Tetrahedron(n, n + 1, n + 2, 0, 1);
                    }
                    ExactMeshPartition.TinySpots s = c.Spots(OneFan(apex));
                    ExactMeshPartition.SpotCollapse spots = Collapse(s);
                    spots.SheetKeys = new List<Index2i>(c.Keys);
                    Assert.False(spots.TryCut(0));
                    Assert.Equal(c.Keys, spots.SheetKeys);
                    spots.Compact(out Index3i[] tris, out int[] sheets, out TriangleProvenance[] prov);
                    Assert.Equal(c.Tris, tris);
                    Assert.Equal(c.Sheets, sheets);
                    for (int i = 0; i < prov.Length; ++i) Assert.Equal((i, false), (prov[i].SourceTriangle, prov[i].Reversed));
                }
        }

        [Fact]
        public void ALayerWithAnOpenFan_IsNotCut()
        {
            foreach (bool open in new[] { false, true }) {
                Complex c = Layer(new double[] { -2, -2 }, 0, Thin, out int apex);
                // the lower side
                if (open) { c.Tris.RemoveAt(4); c.Sheets.RemoveAt(4); }
                Assert.Equal(!open, Collapse(c.Spots(OneFan(apex))).TryCut(0));
            }
        }

        [Fact]
        public void AResultThatFailsAnotherAudit_IsNotTaken()
        {
            // a cell of material 2 inside of material 1, which has no wall to it
            Complex c = Hanging(Thin);
            c.Add(0.2, 0.2, 0.2); c.Add(0.4, 0.2, 0.2); c.Add(0.2, 0.4, 0.2); c.Add(0.2, 0.2, 0.4);
            c.Tetrahedron(7, 8, 9, 10, 2);
            Assert.False(c.Spots(OneFan()).TryClean());

            // a triangle below the area floor of its sheet
            ExactMeshPartition.TinySpots s = Hanging(Thin).Spots(OneFan());
            s.SheetFloor = new[] { 1e8 };
            Assert.False(s.TryClean());
            s = Hanging(Thin).Spots(OneFan());
            s.SheetFloor = new double[] { 0 };
            Assert.True(s.TryClean());

            using (var source = new CancellationTokenSource()) {
                s = Hanging(Thin).Spots(OneFan());
                s.Owner.Cancellation = source.Token;
                source.Cancel();
                Assert.False(s.TryClean());
            }
        }

        [Fact]
        public void AnAddedWallHasTheLargestFloorOfItsMaterials()
        {
            var keys = new List<Index2i> { new Index2i(1, 0), new Index2i(2, 0), new Index2i(3, 1), new Index2i(3, 2), new Index2i(4, 0), new Index2i(2, 1) };
            Assert.Equal(new double[] { 1, 5, 7, 7, 0, 7 }, ExactMeshPartition.floors_of_added_sheets(new double[] { 1, 5, 7 }, keys));
        }

        // whether these two fans of the material, on two pieces of it, come from one fan of the exact complex
        static bool FromOneFan(ExactMeshPartition.ExactComplexFans fans, int material, int vtx, int[] fan, int[] other)
        {
            List<List<int>> parted = fans.PartedFans(material, vtx, new List<int[]> { fan, other }, new List<int> { 0, 1 }, fans.MergedInto());
            Assert.All(parted, group => Assert.Equal(new[] { 0, 1 }, group));
            return parted.Count > 0;
        }

        // this test asserts on wall time: it runs while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks still select it
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class ExactMeshPartitionTinySpotsTests
            {
                [Fact]
                public void SeveralPartsOfExactFans_AreGrouped()
                {
                    // cells of a material around the vertex 0, each with the vertices 3 i + 1 to 3 i + 3
                    const int n = 3000;
                    var c = new Complex();
                    c.Add(0, 0, 0);
                    for (int i = 0; i < n; ++i) {
                        double z = 1 - 2 * (i + 0.5) / n, f = 2.399963229728653 * i, r = Math.Sqrt(1 - z * z), w = 0.2 / Math.Sqrt(n);
                        var d = new Vector3d(r * Math.Cos(f), r * Math.Sin(f), z);
                        Vector3d u = d.UnitCross(Math.Abs(d.x) < 0.7 ? Vector3d.AxisX : Vector3d.AxisY), v = d.Cross(u);
                        c.Pos.Add(d + w * u); c.Pos.Add(d - w * u + w * v); c.Pos.Add(d - w * u - w * v);
                        c.Tetrahedron(0, 3 * i + 1, 3 * i + 2, 3 * i + 3, 1);
                    }
                    var fans = new ExactMeshPartition.ExactComplexFans(c.Pos.Select(Exact).ToArray(), c.Tris, c.Sheets, c.Keys);
                    List<List<int>> Parted(int[] piece, params int[][] parts) => fans.PartedFans(1, 0, parts.ToList(), piece.ToList(), fans.MergedInto());
                    int[] a = { 1 }, b = { 2 }, d1 = { 3 }, other = { 4 }, second = { 5, 6 };
                    Assert.Equal(new[] { new List<int> { 0, 1, 2 } }, Parted(new[] { 7, 8, 9 }, a, b, d1));
                    Assert.Equal(new[] { new List<int> { 0, 2, 3 }, new List<int> { 1, 4 } }, Parted(new[] { 7, 8, 9, 7, 9 }, a, other, b, d1, second));
                    // parts of one piece are not parted, but all are parted from the other piece
                    Assert.Empty(Parted(new[] { 7, 7, 7 }, a, b, d1));
                    Assert.Equal(new[] { new List<int> { 0, 1, 2 } }, Parted(new[] { 7, 7, 9 }, a, b, d1));
                    // two parts at the same edge only are not parted, but both are from a third one
                    Assert.Equal(new[] { new List<int> { 0, 1, 2 } }, Parted(new[] { 7, 8, 9 }, a, a, b));
                    Assert.Empty(Parted(new[] { 7, 8, 9 }, a, a, other));

                    // very many of them: the vertices around are looked up once, not for each pair (4.5 million of them)
                    var time = System.Diagnostics.Stopwatch.StartNew();
                    List<int[]> all = Enumerable.Range(0, n).SelectMany(i => new[] { new[] { 3 * i + 1, 3 * i + 2 }, new[] { 3 * i + 3 } }).ToList();
                    List<List<int>> groups = fans.PartedFans(1, 0, all, Enumerable.Range(0, 2 * n).ToList(), fans.MergedInto());
                    Assert.Equal(Enumerable.Range(0, n).Select(i => (2 * i, 2 * i + 1)).OrderBy(x => x), groups.Select(g => (g[0], g[1])).OrderBy(x => x));
                    Assert.True(time.ElapsedMilliseconds < 4000, $"{time.ElapsedMilliseconds} ms");
                }
            }
        }

        [Fact]
        public void PartsOfOneExactFan_AreRecognised()
        {
            // two tetrahedra in octants that share the edge from the vertex 0 to 1: +x +y +z (1, 3, 5) and +x -y -z (1, 4, 6)
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(-1, 0, 0); c.Add(0, 1, 0); c.Add(0, -1, 0); c.Add(0, 0, 1); c.Add(0, 0, -1); c.Add(1, 1, 1);
            c.Tetrahedron(0, 1, 3, 5, 1);
            c.Tetrahedron(0, 1, 4, 6, 1);
            var fans = new ExactMeshPartition.ExactComplexFans(c.Pos.Select(Exact).ToArray(), c.Tris, c.Sheets, c.Keys);
            Assert.True(FromOneFan(fans, 1, 0, new[] { 3 }, new[] { 1, 5 }));
            Assert.False(FromOneFan(fans, 1, 0, new[] { 3, 5 }, new[] { 4, 6 }));
            // a vertex of both fans, the same vertex, one that the exact complex does not have there and another material say nothing
            Assert.False(FromOneFan(fans, 1, 0, new[] { 1 }, new[] { 3 }));
            Assert.False(FromOneFan(fans, 1, 0, new[] { 3 }, new[] { 1 }));
            Assert.False(FromOneFan(fans, 1, 0, new[] { 3 }, new[] { 3, 7 }));
            Assert.False(FromOneFan(fans, 2, 0, new[] { 3 }, new[] { 5 }));
            // another vertex merged into 0 changes nothing for its own fans
            fans.Merged = new List<int>[8];
            fans.Merged[0] = new List<int> { 2 };
            Assert.True(FromOneFan(fans, 1, 0, new[] { 3 }, new[] { 5 }));
            // 5 merged into 7, then the vertex 0 itself into 2
            fans.Merged[0] = null;
            fans.Merged[7] = new List<int> { 5 };
            Assert.True(FromOneFan(fans, 1, 0, new[] { 3 }, new[] { 7 }));
            Assert.False(FromOneFan(fans, 1, 0, new[] { 3 }, new[] { 5 }));
            Assert.False(FromOneFan(fans, 1, 2, new[] { 3 }, new[] { 7 }));
            fans.Merged[2] = new List<int> { 0 };
            Assert.True(FromOneFan(fans, 1, 2, new[] { 3 }, new[] { 7 }));
        }

        [Fact]
        public void TheExactShellOfARoundedTriangle()
        {
            // two tetrahedra of material 1 that touch at the vertex 0, and one of material 2 on the side 1, 2, 3 of the first
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(0, 1, 0); c.Add(0, 0, 1); c.Add(-1, 0, 0); c.Add(0, -1, 0); c.Add(0, 0, -1); c.Add(1, 1, 1); c.Add(5, 5, 5);
            c.Tetrahedron(0, 4, 5, 6, 1);
            c.Wall(0, 2, 1, 1, 0); c.Wall(0, 1, 3, 1, 0); c.Wall(0, 3, 2, 1, 0); c.Wall(1, 2, 3, 1, 2);
            c.Wall(7, 1, 2, 2, 0); c.Wall(7, 2, 3, 2, 0); c.Wall(7, 3, 1, 2, 0);
            var fans = new ExactMeshPartition.ExactComplexFans(c.Pos.Select(Exact).ToArray(), c.Tris, c.Sheets, c.Keys);
            List<Index2i> Of(int material, int a, int b, int d) { var found = new List<Index2i>(); fans.AddShellOf(material, new Index3i(a, b, d), found); return found; }
            Index2i one = Assert.Single(Of(1, 0, 4, 5)), other = Assert.Single(Of(1, 0, 1, 2));
            Assert.NotEqual(one, other);
            Assert.Equal((1, 1), (one.a, other.a));
            Assert.Equal(2, Assert.Single(Of(2, 1, 2, 3)).a);
            // vertices of both; a vertex that the rounding made (8) says nothing; none at all
            Assert.Empty(Of(1, 1, 4, 5));
            Assert.Equal(other, Assert.Single(Of(1, 0, 1, 8)));
            Assert.Empty(Of(1, 0, 8, 8));
            Assert.Empty(Of(1, 8, 8, 8));
            Assert.Empty(Of(2, 4, 5, 6));
            // 4 and 5 merged into 1 and 2: a triangle of these and 0 can come from both
            fans.Merged = new List<int>[9];
            fans.Merged[1] = new List<int> { 4 };
            Assert.Equal(other, Assert.Single(Of(1, 0, 1, 2)));
            Assert.Equal(one, Assert.Single(Of(1, 0, 1, 5)));
            fans.Merged[2] = new List<int> { 5 };
            Assert.Empty(Of(1, 0, 1, 2));
            Assert.Equal(other, Assert.Single(Of(1, 1, 2, 3)));
        }

        static ExactMeshPartition Run(int[] boxes, bool without = false, bool fail = false)
        {
            var p = new ExactMeshPartition(ExactMeshPartitionFlatLayerTests.Boxes(boxes)) {
                Rule = PartitionMaterialRule.ExactOccupancyMask, WithoutTinySpotsForTest = without, ForceTinySpotsBuildFailureForTest = fail
            };
            Assert.True(p.Compute(), p.Error);
            return p;
        }

        [Fact]
        public void OnlyACleanResultOfTheStepIsTaken_ElseTheResultIsTheOneBefore()
        {
            int[] cured = { 0, 3, 1, 1,  -5, -1, -2, 1, 3, 6,  -7, -5, -1, 1, 1, 7 };
            Assert.True(Run(cured).RoundingClean);
            Assert.True(Run(cured).Counts["partition_filled_pieces"] > 0);
            ExactMeshPartition before = Run(cured, without: true), failed = Run(cured, fail: true);
            Assert.False(before.RoundingClean);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(before, failed, "a result that cannot be built");
            Assert.Equal(before.SharedThreeWitnesses.Count, failed.SharedThreeWitnesses.Count);

            // boxes that the step does not make clean
            int[] left = { -2, -4, 0, 1,  -4, -1, 3, 3, 3, 5,  -4, 1, -5, -3, 2, 3,  -3, 0, -2, 4, 2, 4,  -4, -4, -1, 4, 3, 2,  3, 4, -2, 5, 5, -1 };
            ExactMeshPartition marked = Run(left);
            Assert.False(marked.RoundingClean);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(Run(left, without: true), marked, "a result that stays marked");
            Assert.False(marked.Counts.ContainsKey("partition_spot_steps"));
        }
    }
}
