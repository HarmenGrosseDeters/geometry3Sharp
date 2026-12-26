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
        static readonly double Bound = new ExactMeshPartition(new[] { new DMesh3() }).RoundingMaxDisplacement * Diagonal;

        static ExactPoint3 Exact(Vector3d p)
        {
            double scale = Math.Pow(2, 60);
            return ExactPoint3.Create(new BigInteger(p.x * scale), new BigInteger(p.y * scale), new BigInteger(p.z * scale), new BigInteger(scale));
        }

        // a rounded complex: triangles seen from outside of a material, with the material on the other side
        sealed class Complex
        {
            public readonly List<Vector3d> Pos = new List<Vector3d>();
            public readonly List<Index3i> Tris = new List<Index3i>();
            public readonly List<int> Sheets = new List<int>();
            public readonly List<Index2i> Keys = new List<Index2i>();

            public int Add(double x, double y, double z) { Pos.Add(new Vector3d(x, y, z)); return Pos.Count - 1; }

            public void Wall(int a, int b, int c, int behind, int before)
            {
                var key = new Index2i(Math.Max(behind, before), Math.Min(behind, before));
                if (!Keys.Contains(key)) Keys.Add(key);
                Tris.Add(behind > before ? new Index3i(a, b, c) : new Index3i(a, c, b));
                Sheets.Add(Keys.IndexOf(key));
            }

            public void Tetrahedron(int a, int b, int c, int d, int material, int around = 0)
            {
                // (d on the inner side of a, b, c)
                if ((Pos[b] - Pos[a]).Cross(Pos[c] - Pos[a]).Dot(Pos[d] - Pos[a]) > 0) { int t = b; b = c; c = t; }
                Wall(a, b, c, material, around);
                Wall(b, a, d, material, around);
                Wall(c, b, d, material, around);
                Wall(a, c, d, material, around);
            }

            /// <summary> exact: the triangles of the exact complex (default: the same); merged: the exact vertices that the rounding merged into others </summary>
            public ExactMeshPartition.TinySpots Spots(Complex exact = null, Dictionary<int, int> merged = null, Vector3d[] exactPos = null)
            {
                exact = exact ?? this;
                Vector3d[] orig = exactPos ?? Pos.ToArray();
                var fans = new ExactMeshPartition.ExactComplexFans(orig.Select(p => Exact(p)).ToArray(), exact.Tris, exact.Sheets, exact.Keys);
                if (merged != null) {
                    fans.Merged = new List<int>[Pos.Count];
                    foreach (var kv in merged) (fans.Merged[kv.Value] ?? (fans.Merged[kv.Value] = new List<int>())).Add(kv.Key);
                }
                var spots = new ExactMeshPartition.TinySpots {
                    Owner = new ExactMeshPartition(new[] { new DMesh3() }), Pos = Pos.ToArray(), OrigPos = orig, VComp = new int[Pos.Count],
                    CompMaxAbs = new double[] { 5 }, CompDiag = new[] { Diagonal }, Fans = fans,
                    Tris = Tris.ToArray(), Sheets = Sheets.ToArray(), SheetKeys = Keys,
                    Prov = Enumerable.Range(0, Tris.Count).Select(i => new TriangleProvenance { MeshIndex = 0, SourceTriangle = i }).ToArray()
                };
                spots.Audit();
                return spots;
            }
        }

        // the walls of a result: the corners with the smallest one first, the material behind them and the one before them
        static HashSet<(int, int, int, int, int)> Walls(ExactMeshPartition.TinySpots s)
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
                    // (the two are a flat piece of the outside)
                    Assert.True(s.TryClean());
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

        // an exact complex (an open strip) in which all of these vertices lie on one shell of the material, and on one of the outside
        static Complex OneShell(int vertices, int material = 2)
        {
            var c = new Complex();
            for (int i = 0; i + 2 < vertices; ++i)
                if (i % 2 == 0) c.Wall(i, i + 1, i + 2, material, 0);
                else c.Wall(i + 1, i, i + 2, material, 0);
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

        static ExactMeshPartition.SpotCollapse Collapse(ExactMeshPartition.TinySpots s)
        {
            s.Fans.Merged = s.Fans.Merged ?? new List<int>[s.Pos.Length];
            var spots = new ExactMeshPartition.SpotCollapse {
                Owner = s.Owner, Pos = s.Pos, OrigPos = s.OrigPos, VComp = s.VComp, CompMaxAbs = s.CompMaxAbs, CompDiag = s.CompDiag,
                Tris = s.Tris, Sheets = s.Sheets, Prov = s.Prov, SheetKeys = s.SheetKeys, Merged = s.Fans.Merged, Fans = s.Fans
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
            ExactMeshPartition.TinySpots s = c.Spots(OneShell(12));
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
                ExactMeshPartition.TinySpots s = c.Spots(OneShell(8));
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
        static Complex Hanging(double thickness)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(0, 2, 0); c.Add(0, 0, 2);
            c.Add(-2, 0, 0); c.Add(0, -2, 0); c.Add(-2, -2, thickness);
            c.Tetrahedron(0, 1, 2, 3, 1);
            c.Tetrahedron(0, 4, 5, 6, 1);
            return c;
        }

        // the exact complex around the vertex 0 if both are parts of one material that went round the vertex in one fan
        static Complex OneFan()
        {
            var c = new Complex();
            int[] ring = { 1, 2, 3, 4, 5, 6 };
            for (int i = 0; i < 6; ++i) c.Wall(0, ring[i], ring[(i + 1) % 6], 1, 0);
            return c;
        }

        [Fact]
        public void AFlatPieceThatTheRoundingCutOff_GoesToItsNeighbour()
        {
            ExactMeshPartition.TinySpots s = Hanging(0.5 * Bound).Spots(OneFan());
            Assert.Single(s.Places);
            Assert.True(s.TryClean());
            Assert.Equal((0, 1), (s.Steps, s.FilledPieces));
            Assert.Equal(4, s.Tris.Length);
            Assert.All(Walls(s), w => Assert.True(w.Item1 < 4 && w.Item2 < 4 && w.Item3 < 4));

            // too thick, or too thick with the way that its vertices went in the rounding
            Assert.False(Hanging(2 * Bound).Spots(OneFan()).TryClean());
            Complex c = Hanging(0.5 * Bound);
            Vector3d[] exact = c.Pos.ToArray();
            exact[5] += 0.7 * Bound * Vector3d.AxisY;
            Assert.False(c.Spots(OneFan(), exactPos: exact).TryClean());
            c.Add(0, -2 - 0.7 * Bound, 0);
            Assert.False(c.Spots(OneFan(), new Dictionary<int, int> { [7] = 5 }).TryClean());
        }

        [Fact]
        public void AWholeCellOfTheExactPartition_IsNotGivenAway()
        {
            // the rounding merged a corner of the flat cell (7) into the vertex 0 of the large one: the contact is not exact, but the cell is
            Complex c = Hanging(0.5 * Bound), exact = new Complex();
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
            Complex c = Hanging(0.5 * Bound);
            c.Pos[3] = new Vector3d(2, 2, 0.5 * Bound);
            ExactMeshPartition.TinySpots s = c.Spots(OneFan());
            Assert.True(s.TryClean());
            Assert.Equal((1, 4), (s.FilledPieces, s.Tris.Length));
        }

        [Fact]
        public void OfTheFlatPiecesOfEachCell_OneStays()
        {
            // the same two flat pieces twice, far from each other: two cells of the material
            Complex c = Hanging(0.5 * Bound), exact = OneFan();
            c.Pos[3] = new Vector3d(2, 2, 0.5 * Bound);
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
            Complex c = Hanging(0.5 * Bound);
            c.Tris.RemoveAt(c.Tris.Count - 1);
            c.Sheets.RemoveAt(c.Sheets.Count - 1);
            Assert.False(c.Spots(OneFan()).TryClean());
        }

        [Fact]
        public void APieceBetweenTwoMaterials_GoesToTheOneWithTheLargerWall()
        {
            // the piece lies on a tetrahedron of material 2, with one triangle of its lower side, and has three walls to the outside (0)
            foreach (int below in new[] { 2, 3 }) {
                var c = Hanging(0.5 * Bound);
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
        static Complex Layer(double[] ring, int below, double thickness, out int apex, int above = 0)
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
        static Complex OneFan(int vertices)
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
                Complex c = Layer(ring, below, 0.5 * Bound, out int apex);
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
        public void ACapOnATriangleOfTheMaterial_CancelsIt()
        {
            // a flat tetrahedron: the ring round its corner 0 is its fourth triangle
            ExactMeshPartition.SpotCollapse spots = Collapse(Hanging(0.5 * Bound).Spots(OneFan()));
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
                    double t = 0.5 * Bound;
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
                Complex c = Layer(new double[] { -2, -2 }, 0, 0.5 * Bound, out int apex);
                // the lower side
                if (open) { c.Tris.RemoveAt(4); c.Sheets.RemoveAt(4); }
                Assert.Equal(!open, Collapse(c.Spots(OneFan(apex))).TryCut(0));
            }
        }

        [Fact]
        public void AResultThatFailsAnotherAudit_IsNotTaken()
        {
            // a cell of material 2 inside of material 1, which has no wall to it
            Complex c = Hanging(0.5 * Bound);
            c.Add(0.2, 0.2, 0.2); c.Add(0.4, 0.2, 0.2); c.Add(0.2, 0.4, 0.2); c.Add(0.2, 0.2, 0.4);
            c.Tetrahedron(7, 8, 9, 10, 2);
            Assert.False(c.Spots(OneFan()).TryClean());

            // a triangle below the area floor of its sheet
            ExactMeshPartition.TinySpots s = Hanging(0.5 * Bound).Spots(OneFan());
            s.SheetFloor = new[] { 1e8 };
            Assert.False(s.TryClean());
            s = Hanging(0.5 * Bound).Spots(OneFan());
            s.SheetFloor = new double[] { 0 };
            Assert.True(s.TryClean());

            using (var source = new CancellationTokenSource()) {
                s = Hanging(0.5 * Bound).Spots(OneFan());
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

        [Fact]
        public void PartsOfOneExactFan_AreRecognised()
        {
            // two tetrahedra in octants that share the edge from the vertex 0 to 1: +x +y +z (1, 3, 5) and +x -y -z (1, 4, 6)
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(-1, 0, 0); c.Add(0, 1, 0); c.Add(0, -1, 0); c.Add(0, 0, 1); c.Add(0, 0, -1); c.Add(1, 1, 1);
            c.Tetrahedron(0, 1, 3, 5, 1);
            c.Tetrahedron(0, 1, 4, 6, 1);
            var fans = new ExactMeshPartition.ExactComplexFans(c.Pos.Select(Exact).ToArray(), c.Tris, c.Sheets, c.Keys);
            Assert.True(fans.FromOneFan(1, 0, new[] { 3 }, new[] { 1, 5 }));
            Assert.False(fans.FromOneFan(1, 0, new[] { 3, 5 }, new[] { 4, 6 }));
            // a vertex of both fans, the same vertex, one that the exact complex does not have there and another material say nothing
            Assert.False(fans.FromOneFan(1, 0, new[] { 1 }, new[] { 3 }));
            Assert.False(fans.FromOneFan(1, 0, new[] { 3 }, new[] { 1 }));
            Assert.False(fans.FromOneFan(1, 0, new[] { 3 }, new[] { 3, 7 }));
            Assert.False(fans.FromOneFan(2, 0, new[] { 3 }, new[] { 5 }));
            // 5 merged into 7, then the vertex 0 itself into 2
            fans.Merged = new List<int>[8];
            fans.Merged[7] = new List<int> { 5 };
            Assert.True(fans.FromOneFan(1, 0, new[] { 3 }, new[] { 7 }));
            Assert.False(fans.FromOneFan(1, 0, new[] { 3 }, new[] { 5 }));
            Assert.False(fans.FromOneFan(1, 2, new[] { 3 }, new[] { 7 }));
            fans.Merged[2] = new List<int> { 0 };
            Assert.True(fans.FromOneFan(1, 2, new[] { 3 }, new[] { 7 }));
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

            // two boxes that the step does not make clean
            int[] left = { -3, -1, 1, 4,  0, 1, -6, 6, 3, 0,  0, -1, -6, 2, 5, 0 };
            ExactMeshPartition marked = Run(left);
            Assert.False(marked.RoundingClean);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(Run(left, without: true), marked, "a result that stays marked");
            Assert.False(marked.Counts.ContainsKey("partition_spot_steps"));
        }
    }
}
