using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshSheetQuery2dTests
    {
        static DMesh3 Mesh(double[][] vertices, params int[][] triangles)
        {
            var mesh = new DMesh3();
            foreach (double[] v in vertices) mesh.AppendVertex(new Vector3d(v[0], v[1], v[2]));
            foreach (int[] t in triangles) Assert.True(mesh.AppendTriangle(t[0], t[1], t[2]) >= 0);
            return mesh;
        }

        // A strip along y in [0, 4] over the profile points (x, z), two triangles per segment.
        static DMesh3 Strip(params double[][] profile)
        {
            var mesh = new DMesh3();
            foreach (double[] p in profile) {
                mesh.AppendVertex(new Vector3d(p[0], 0, p[1]));
                mesh.AppendVertex(new Vector3d(p[0], 4, p[1]));
            }
            for (int i = 0; i + 1 < profile.Length; ++i) {
                int a = 2 * i;
                Assert.True(mesh.AppendTriangle(a, a + 2, a + 3) >= 0);
                Assert.True(mesh.AppendTriangle(a, a + 3, a + 1) >= 0);
            }
            return mesh;
        }

        static DMesh3 Overhang() => Strip(new[] { 0.0, 0 }, new[] { 4.0, 1 }, new[] { 2.0, 2 }, new[] { 6.0, 3 });
        static DMesh3 Cliff() => Strip(new[] { 0.0, 0 }, new[] { 2.0, 0 }, new[] { 2.0, 3 }, new[] { 4.0, 3 });

        sealed class Answer
        {
            public SheetQueryStatus Status;
            public List<SheetHit> Hits = new List<SheetHit>();
            public List<VerticalHit> Walls = new List<VerticalHit>();
            public double[] Heights => Hits.Select(h => h.Height).ToArray();
            public int[] Sheets => Hits.Select(h => h.SheetId).ToArray();
        }

        static Answer Ask(MeshSheetQuery2d query, double x, double y)
        {
            var a = new Answer();
            a.Status = query.Query(new Vector2d(x, y), a.Hits, a.Walls);
            return a;
        }

        static void SamePoint(DMesh3 mesh, SheetHit hit, double x, double y)
        {
            Index3i t = mesh.GetTriangle(hit.TriangleId);
            Vector3d w = hit.Barycentric;
            Vector3d p = w.x * mesh.GetVertex(t.a) + w.y * mesh.GetVertex(t.b) + w.z * mesh.GetVertex(t.c);
            Assert.Equal(x, p.x, 9);
            Assert.Equal(y, p.y, 9);
            Assert.Equal(hit.Height, p.z, 9);
            Assert.Equal(1, w.x + w.y + w.z, 12);
        }

        [Fact]
        public void OneSquare_InteriorEdgeVertexAndOutside()
        {
            DMesh3 mesh = Mesh(new[] { new[] { 0.0, 0, 1 }, new[] { 4.0, 0, 2 }, new[] { 4.0, 4, 3 }, new[] { 0.0, 4, 4 } },
                new[] { 0, 1, 2 }, new[] { 0, 2, 3 });
            var query = new MeshSheetQuery2d(mesh);
            Assert.Equal(1, query.SheetCount);

            Answer inside = Ask(query, 3, 1);
            Assert.Equal(SheetQueryStatus.Hit, inside.Status);
            SheetHit hit = Assert.Single(inside.Hits);
            Assert.Equal(0, hit.TriangleId);
            SamePoint(mesh, hit, 3, 1);

            // on the diagonal: one hit, from the lower triangle, the third weight exactly zero
            hit = Assert.Single(Ask(query, 1, 1).Hits);
            Assert.Equal(0, hit.TriangleId);
            Assert.Equal(new Vector3d(0.75, 0, 0.25), hit.Barycentric);
            Assert.Equal(1.5, hit.Height);

            // on a boundary edge of the second triangle
            hit = Assert.Single(Ask(query, 0, 1).Hits);
            Assert.Equal(1, hit.TriangleId);
            Assert.Equal(new Vector3d(0.75, 0, 0.25), hit.Barycentric);
            Assert.Equal(1.75, hit.Height);

            // on the shared corners, and on a corner of one triangle
            hit = Assert.Single(Ask(query, 4, 4).Hits);
            Assert.Equal(0, hit.TriangleId);
            Assert.Equal(new Vector3d(0, 0, 1), hit.Barycentric);
            Assert.Equal(3, hit.Height);
            hit = Assert.Single(Ask(query, 0, 4).Hits);
            Assert.Equal(new Vector3d(0, 0, 1), hit.Barycentric);
            Assert.Equal(4, hit.Height);

            Answer outside = Ask(query, 5, 1);
            Assert.Equal(SheetQueryStatus.NoHit, outside.Status);
            Assert.Empty(outside.Hits);
        }

        [Fact]
        public void Overhang_ThreeSheets_AndBothSheetsAtTheFold()
        {
            DMesh3 mesh = Overhang();
            var query = new MeshSheetQuery2d(mesh);
            Assert.Equal(3, query.SheetCount);
            Assert.Equal(new[] { 0, 0, 1, 1, 2, 2 }, mesh.TriangleIndices().Select(query.SheetOf).ToArray());

            Answer three = Ask(query, 3, 1);
            Assert.Equal(new[] { 0, 1, 2 }, three.Sheets);
            Assert.Equal(new[] { 0.75, 1.5, 2.25 }, three.Heights);
            foreach (SheetHit h in three.Hits) SamePoint(mesh, h, 3, 1);

            // the fold line x = 4: sheets 0 and 1 meet there, each reports it, and sheet 2 is above
            Answer fold = Ask(query, 4, 1);
            Assert.Equal(new[] { 0, 1, 2 }, fold.Sheets);
            Assert.Equal(new[] { 1.0, 1.0, 2.5 }, fold.Heights);

            Assert.Equal(new[] { 0 }, Ask(query, 1, 1).Sheets);
            Assert.Equal(new[] { 2 }, Ask(query, 5, 1).Sheets);
        }

        [Fact]
        public void Cliff_WallGivesStatusAndIntervals_AndBothEdges()
        {
            var query = new MeshSheetQuery2d(Cliff());
            Assert.Equal(2, query.SheetCount);
            Assert.Equal(-1, query.SheetOf(2));
            Assert.Equal(-1, query.SheetOf(3));

            Answer wall = Ask(query, 2, 1);
            Assert.Equal(SheetQueryStatus.OnVertical, wall.Status);
            Assert.Equal(new[] { 0.0, 3.0 }, wall.Heights);
            Assert.Equal(new[] { 2, 3 }, wall.Walls.Select(w => w.TriangleId).ToArray());
            Assert.Equal(0, wall.Walls.Min(w => w.MinHeight));
            Assert.Equal(3, wall.Walls.Max(w => w.MaxHeight));
            // at y = 1 the diagonal of the quad is at z = 0.75: one triangle below it, one above
            Assert.Equal(new[] { 3.0, 0.75 }, wall.Walls.Select(w => w.MaxHeight).ToArray());
            Assert.Equal(new[] { 0.75, 0.0 }, wall.Walls.Select(w => w.MinHeight).ToArray());

            var hits = new List<SheetHit>();
            Assert.Equal(SheetQueryStatus.OnVertical, query.Query(new Vector2d(2, 1), hits));
            Assert.Equal(2, hits.Count);

            Answer beside = Ask(query, 1, 1);
            Assert.Equal(SheetQueryStatus.Hit, beside.Status);
            Assert.Empty(beside.Walls);
        }

        [Fact]
        public void RotatedCliff_NeedsAWallThreshold()
        {
            Matrix3d turn = Matrix3d.AxisAngleD(Vector3d.AxisZ, 31);
            var exact = Cliff();
            foreach (int v in exact.VertexIndices()) exact.SetVertex(v, turn * exact.GetVertex(v));
            var query = new MeshSheetQuery2d(exact, wallNormalZ: 1e-9);
            Assert.Equal(2, query.SheetCount);
            Assert.Equal(-1, query.SheetOf(2));
            Assert.Equal(-1, query.SheetOf(3));
            foreach (double[] p in new[] { new[] { 1.0, 1 }, new[] { 3.0, 2 } }) {
                Vector3d q = turn * new Vector3d(p[0], p[1], 0);
                Answer a = Ask(query, q.x, q.y);
                Assert.Equal(SheetQueryStatus.Hit, a.Status);
                Assert.Equal(p[0] < 2 ? 0.0 : 3.0, Assert.Single(a.Hits).Height);
            }
        }

        [Fact]
        public void LeaningWall_UnderTheThreshold_IsReportedWithOneHeight()
        {
            // the wall of the cliff leans by 2^-20 in x: its plan triangles have area
            DMesh3 mesh = Strip(new[] { 0.0, 0 }, new[] { 2.0, 0 }, new[] { 2.0 + 1.0 / 1048576, 3 }, new[] { 4.0, 3 });
            Assert.Equal(1, new MeshSheetQuery2d(mesh).SheetCount);
            var query = new MeshSheetQuery2d(mesh, wallNormalZ: 1e-5);
            Assert.Equal(2, query.SheetCount);
            Answer a = Ask(query, 2.0 + 1.0 / 2097152, 1);
            Assert.Equal(SheetQueryStatus.OnVertical, a.Status);
            Assert.Empty(a.Hits);
            VerticalHit w = Assert.Single(a.Walls);
            Assert.Equal(2, w.TriangleId);
            Assert.Equal(1.5, w.MinHeight, 9);
            Assert.Equal(w.MinHeight, w.MaxHeight);
        }

        [Fact]
        public void TouchingParts_GiveOneHitEach_AndASharedVertexOfOneSheetOne()
        {
            // two triangles with a corner at the same position, but not the same vertex
            DMesh3 apart = Mesh(new[] { new[] { 0.0, 0, 1 }, new[] { 2.0, 0, 0 }, new[] { 2.0, 2, 0 }, new[] { 0.0, 0, 1 }, new[] { -2.0, 0, 0 }, new[] { -2.0, -2, 0 } },
                new[] { 0, 1, 2 }, new[] { 3, 4, 5 });
            Answer a = Ask(new MeshSheetQuery2d(apart), 0, 0);
            Assert.Equal(new[] { 0, 1 }, a.Sheets);
            Assert.Equal(new[] { 1.0, 1.0 }, a.Heights);

            // the same with one shared vertex: the fans are not joined by an edge, so still two sheets
            DMesh3 bowtie = Mesh(new[] { new[] { 0.0, 0, 1 }, new[] { 2.0, 0, 0 }, new[] { 2.0, 2, 0 }, new[] { -2.0, 0, 0 }, new[] { -2.0, -2, 0 } },
                new[] { 0, 1, 2 }, new[] { 0, 3, 4 });
            Assert.Equal(new[] { 0, 1 }, Ask(new MeshSheetQuery2d(bowtie), 0, 0).Sheets);

            // two fans at one vertex that are joined elsewhere: one sheet, one hit
            DMesh3 joined = Mesh(new[] { new[] { 0.0, 0, 1 }, new[] { 2.0, 0, 0 }, new[] { 2.0, 2, 0 }, new[] { -2.0, 0, 0 }, new[] { -2.0, -2, 0 }, new[] { 2.0, -3, 0 } },
                new[] { 0, 1, 2 }, new[] { 0, 3, 4 }, new[] { 1, 0, 5 }, new[] { 5, 0, 4 });
            var query = new MeshSheetQuery2d(joined);
            Assert.Equal(1, query.SheetCount);
            Assert.Single(Ask(query, 0, 0).Hits);
        }

        [Fact]
        public void SpiralRamp_OneSheet_TwoHeights()
        {
            var mesh = new DMesh3();
            const int steps = 80;  // two turns
            for (int i = 0; i <= steps; ++i) {
                double a = i * Math.PI / 20;
                mesh.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), i * 0.1));
                mesh.AppendVertex(new Vector3d(2 * Math.Cos(a), 2 * Math.Sin(a), i * 0.1));
            }
            for (int i = 0; i < steps; ++i) {
                int a = 2 * i;
                mesh.AppendTriangle(a, a + 1, a + 3);
                mesh.AppendTriangle(a, a + 3, a + 2);
            }
            var query = new MeshSheetQuery2d(mesh);
            Assert.Equal(1, query.SheetCount);
            Answer hits = Ask(query, 0.2, 1.5);
            Assert.Equal(new[] { 0, 0 }, hits.Sheets);
            Assert.Equal(4.0, hits.Heights[1] - hits.Heights[0], 9);
        }

        [Fact]
        public void Groups_SplitSheetsOnlyWhenAsked()
        {
            DMesh3 mesh = Strip(new[] { 0.0, 0 }, new[] { 2.0, 1 }, new[] { 4.0, 0 });
            mesh.EnableTriangleGroups();
            foreach (int t in mesh.TriangleIndices()) mesh.SetTriangleGroup(t, t < 2 ? 7 : 9);
            Assert.Equal(1, new MeshSheetQuery2d(mesh).SheetCount);
            var split = new MeshSheetQuery2d(mesh, splitAtGroups: true);
            Assert.Equal(2, split.SheetCount);
            Assert.Single(Ask(new MeshSheetQuery2d(mesh), 2, 1).Hits);
            Assert.Equal(new[] { 0, 1 }, Ask(split, 2, 1).Sheets);
        }

        [Fact]
        public void TrianglesWithoutArea_AreIgnored_AndIdsMayHaveGaps()
        {
            DMesh3 mesh = Mesh(new[] { new[] { 9.0, 9, 9 }, new[] { 0.0, 0, 0 }, new[] { 2.0, 0, 0 }, new[] { 0.0, 2, 0 }, new[] { 1.0, 0, 0 } },
                new[] { 0, 3, 1 }, new[] { 1, 2, 3 }, new[] { 2, 1, 4 });
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(0, false));
            var query = new MeshSheetQuery2d(mesh);
            Assert.Equal(1, query.SheetCount);
            Assert.Equal(0, query.SheetOf(1));
            Assert.Equal(-1, query.SheetOf(2));
            Assert.Throws<ArgumentOutOfRangeException>(() => query.SheetOf(0));
            Assert.Throws<ArgumentOutOfRangeException>(() => query.SheetOf(3));
            Assert.Throws<ArgumentOutOfRangeException>(() => query.SheetOf(-1));
            Answer a = Ask(query, 0.5, 0);
            Assert.Equal(SheetQueryStatus.Hit, a.Status);
            Assert.Equal(1, Assert.Single(a.Hits).TriangleId);
        }

        [Fact]
        public void EmptyMesh_AndBadInput()
        {
            var empty = new MeshSheetQuery2d(new DMesh3());
            Assert.Equal(0, empty.SheetCount);
            Assert.Equal(SheetQueryStatus.NoHit, Ask(empty, 0, 0).Status);

            Assert.Throws<ArgumentNullException>(() => new MeshSheetQuery2d(null));
            Assert.Throws<ArgumentNullException>(() => empty.Query(Vector2d.Zero, null));
            Assert.Throws<ArgumentException>(() => Ask(empty, double.NaN, 0));
            Assert.Throws<ArgumentException>(() => Ask(empty, 0, double.PositiveInfinity));
            foreach (double bad in new[] { -1e-9, 1.0, double.NaN })
                Assert.Throws<ArgumentOutOfRangeException>(() => new MeshSheetQuery2d(new DMesh3(), wallNormalZ: bad));
            DMesh3 broken = Mesh(new[] { new[] { 0.0, 0, double.NaN }, new[] { 1.0, 0, 0 }, new[] { 0.0, 1, 0 } }, new[] { 0, 1, 2 });
            Assert.Throws<ArgumentException>(() => new MeshSheetQuery2d(broken));
            DMesh3 last = Mesh(new[] { new[] { 0.0, 0, 0 }, new[] { 1.0, 0, 0 }, new[] { 0.0, 1, double.PositiveInfinity } }, new[] { 0, 1, 2 });
            Assert.Throws<ArgumentException>(() => new MeshSheetQuery2d(last));
        }

        [Fact]
        public void ListsAreCleared_AndLaterChangesOfTheMeshNotSeen()
        {
            DMesh3 mesh = Cliff();
            var query = new MeshSheetQuery2d(mesh);
            foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, mesh.GetVertex(v) + new Vector3d(100, 0, 0));
            var hits = new List<SheetHit>();
            var walls = new List<VerticalHit>();
            query.Query(new Vector2d(2, 1), hits, walls);
            query.Query(new Vector2d(2, 1), hits, walls);
            Assert.Equal(2, hits.Count);
            Assert.Equal(2, walls.Count);
            query.Query(new Vector2d(100, 1), hits, walls);
            Assert.Empty(hits);
            Assert.Empty(walls);
        }

        // An edge of a wall and of a sheet is one edge: the interval ends exactly where the sheet is, whatever the corner order.
        [Fact]
        public void WallIntervalsEndExactlyAtTheSheets()
        {
            var random = new Random(5);
            for (int k = 0; k < 40; ++k) {
                double z0 = random.NextDouble(), z1 = random.NextDouble(), z2 = 2 + random.NextDouble(), z3 = 2 + random.NextDouble();
                DMesh3 mesh = Mesh(new[] { new[] { 2.0, 0, z0 }, new[] { 2.0, 7, z1 }, new[] { 2.0, 0, z2 }, new[] { 2.0, 7, z3 }, new[] { 0.0, 0, 0 }, new[] { 4.0, 0, 3 } },
                    new[] { 0, 2, 3 }, new[] { 0, 3, 1 }, new[] { 4, 0, 1 }, new[] { 5, 3, 2 });
                var query = new MeshSheetQuery2d(mesh);
                for (int i = 1; i < 10; ++i) {
                    Answer a = Ask(query, 2, 7 * (i / 10.0));
                    Assert.Equal(2, a.Hits.Count);
                    Assert.Equal(a.Hits[0].Height, a.Walls.Min(w => w.MinHeight));
                    Assert.Equal(a.Hits[1].Height, a.Walls.Max(w => w.MaxHeight));
                }
            }
        }

        [Theory]
        [InlineData(500), InlineData(-500)]
        public void WallThreshold_DoesNotDependOnTheScale(int k)
        {
            double s = Math.Pow(2, k);
            DMesh3 mesh = Strip(new[] { 0.0, 0 }, new[] { 2.0, 0 }, new[] { 2.0 + 1.0 / 1048576, 3 }, new[] { 4.0, 3 });
            foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, s * mesh.GetVertex(v));
            Assert.Equal(2, new MeshSheetQuery2d(mesh, wallNormalZ: 1e-5).SheetCount);
            Assert.Equal(1, new MeshSheetQuery2d(mesh, wallNormalZ: 1e-8).SheetCount);
        }

        // A wall turned about z, its foot and crest subdivided differently, coordinates rounded to millimetres. The documented threshold
        // (twice the rounding step over the smallest altitude, here 0.1) keeps the ground and the plateau apart at every turn; 1e-6 does not.
        [Theory]
        [InlineData(0.1), InlineData(5.0)]
        public void WallThreshold_ForRoundedCoordinates(double height)
        {
            int joined = 0;
            for (int turn = 0; turn < 200; ++turn) {
                DMesh3 mesh = RoundedWall(0.001 + turn * 0.00785, height);
                Assert.Equal(2, new MeshSheetQuery2d(mesh, wallNormalZ: 2 * 0.001 / 0.1).SheetCount);
                if (new MeshSheetQuery2d(mesh, wallNormalZ: 1e-6).SheetCount == 1) ++joined;
            }
            Assert.True(joined > 0);
        }

        // Ground at z = 0, a wall on x = 0 up to the height, a plateau; 1 along y; then turned about z and rounded to 0.001.
        static DMesh3 RoundedWall(double angle, double height)
        {
            var mesh = new DMesh3();
            double c = Math.Cos(angle), s = Math.Sin(angle);
            int Add(double x, double y, double z) => mesh.AppendVertex(
                new Vector3d(Math.Round(c * x - s * y, 3), Math.Round(s * x + c * y, 3), z));
            var foot = new int[11];
            var crest = new int[8];
            for (int i = 0; i < foot.Length; ++i) foot[i] = Add(0, i * 0.1, 0);
            for (int j = 0; j < crest.Length; ++j) crest[j] = Add(0, j / 7.0, height);
            int g0 = Add(-2, 0, 0), g1 = Add(-2, 1, 0), p0 = Add(2, 0, height), p1 = Add(2, 1, height);
            for (int i = 0; i + 1 < foot.Length; ++i) mesh.AppendTriangle(g0, foot[i], foot[i + 1]);
            mesh.AppendTriangle(g0, foot[foot.Length - 1], g1);
            for (int j = 0; j + 1 < crest.Length; ++j) mesh.AppendTriangle(p0, crest[j + 1], crest[j]);
            mesh.AppendTriangle(p0, p1, crest[crest.Length - 1]);
            for (int i = 0, j = 0; i + 1 < foot.Length || j + 1 < crest.Length;) {
                if (j + 1 == crest.Length || (i + 1 < foot.Length && (i + 1) / 10.0 <= (j + 1) / 7.0)) {
                    mesh.AppendTriangle(foot[i + 1], foot[i], crest[j]);
                    ++i;
                } else {
                    mesh.AppendTriangle(foot[i], crest[j], crest[j + 1]);
                    ++j;
                }
            }
            Assert.Equal(10 + 1 + 7 + 1 + 17, mesh.TriangleCount);
            return mesh;
        }

        // The documented requirement: one turned triangle splits a flat square; orienting the mesh first mends it.
        [Fact]
        public void TurnedTriangle_EndsTheSheetUntilTheMeshIsOriented()
        {
            DMesh3 mesh = Mesh(new[] { new[] { 0.0, 0, 0 }, new[] { 1.0, 0, 0 }, new[] { 1.0, 1, 0 }, new[] { 0.0, 1, 0 } },
                new[] { 0, 1, 2 }, new[] { 0, 3, 2 });
            Assert.Equal(2, new MeshSheetQuery2d(mesh).SheetCount);
            new gs.MeshRepairOrientation(mesh).OrientComponents();
            Assert.Equal(1, new MeshSheetQuery2d(mesh).SheetCount);
        }

        // Thin triangles whose areas plain double arithmetic loses: heights and weights against whole numbers (plan in units of 2^-40), in the middle and close to a corner.
        [Fact]
        public void ThinTriangles_WeightsAndHeights_AgainstWholeNumbers()
        {
            var random = new Random(11);
            int hit = 0;
            for (int k = 0; k < 300; ++k) {
                double bx = random.Next(1 << 28, 1 << 30), by = random.Next(1 << 28, 1 << 30), t = 0.2 + 0.6 * random.NextDouble();
                var corners = new[] { new Vector3d(0, 0, 1), new Vector3d(bx, by, 9), new Vector3d(Math.Round(t * bx) + random.Next(-2, 3), Math.Round(t * by) + 1, -7) };
                Vector3d mid = (corners[0] + corners[1] + corners[2]) / 3;
                double unit = Math.Pow(2, 40), near = k % 2 == 0 ? 1 : Math.Pow(2, -28);
                var p = new Vector2d(Math.Round(near * mid.x * unit) / unit, Math.Round(near * mid.y * unit) / unit);
                var mesh = new DMesh3();
                for (int i = 0; i < 3; ++i) mesh.AppendVertex(corners[(i + k / 2) % 3]);
                mesh.AppendTriangle(0, 1, 2);
                var hits = new List<SheetHit>();
                if (new MeshSheetQuery2d(mesh).Query(p, hits) != SheetQueryStatus.Hit) continue;
                ++hit;
                System.Numerics.BigInteger Area(Vector2d a, Vector2d b, Vector2d c) {
                    System.Numerics.BigInteger Unit(double x) => new System.Numerics.BigInteger(x * unit);
                    return (Unit(b.x) - Unit(a.x)) * (Unit(c.y) - Unit(a.y)) - (Unit(b.y) - Unit(a.y)) * (Unit(c.x) - Unit(a.x));
                }
                Vector2d v0 = mesh.GetVertex(0).xy, v1 = mesh.GetVertex(1).xy, v2 = mesh.GetVertex(2).xy;
                double total = (double)Area(v0, v1, v2);
                var w = new Vector3d((double)Area(p, v1, v2) / total, (double)Area(v0, p, v2) / total, (double)Area(v0, v1, p) / total);
                double height = w.x * mesh.GetVertex(0).z + w.y * mesh.GetVertex(1).z + w.z * mesh.GetVertex(2).z;
                for (int i = 0; i < 3; ++i) Assert.Equal(w[i], hits[0].Barycentric[i], 11);
                Assert.Equal(height, hits[0].Height, 10);
            }
            Assert.True(hit > 100, $"too few points inside: {hit}");
        }

        // A 3-4-5 slope has a unit normal of z = 0.6, whichever way it faces.
        [Fact]
        public void WallThreshold_IsTheZOfTheUnitNormal()
        {
            foreach (var d in new[] { new Vector2d(3, 0), new Vector2d(0, 3), new Vector2d(-3, 0), new Vector2d(0, -3) }) {
                DMesh3 mesh = Mesh(new[] { new[] { 0.0, 0, 0 }, new[] { d.x, d.y, 4 }, new[] { -d.y, d.x, 0 } }, new[] { 0, 1, 2 });
                Assert.Equal(0, new MeshSheetQuery2d(mesh, wallNormalZ: 0.59).SheetOf(0));
                Assert.Equal(-1, new MeshSheetQuery2d(mesh, wallNormalZ: 0.61).SheetOf(0));
            }
        }

        // A leaning wall gives its height for both windings, also at a point inside its thin plan triangles.
        [Fact]
        public void LeaningWall_OfEitherWinding()
        {
            foreach (bool turned in new[] { false, true }) {
                DMesh3 mesh = Strip(new[] { 0.0, 0 }, new[] { 2.0, 0 }, new[] { 2.0 + 1.0 / 1048576, 3 }, new[] { 4.0, 3 });
                if (turned) mesh.ReverseOrientation();
                Answer a = Ask(new MeshSheetQuery2d(mesh, wallNormalZ: 1e-5), 2.0 + 1.0 / 2097152, 1);
                Assert.Equal(SheetQueryStatus.OnVertical, a.Status);
                Assert.Equal(1.5, Assert.Single(a.Walls).MinHeight, 9);
            }
        }

        // Heights and weights where plain double arithmetic loses them: a thin triangle far from the origin.
        [Fact]
        public void ThinTriangleFarAway_IsExact()
        {
            double e = 1.0 / (1 << 20), far = 1 << 30;
            DMesh3 mesh = Mesh(new[] { new[] { far, far, 0 }, new[] { far + 1, far + 1, 0 }, new[] { far + 1, far + 1 + e, 8 } }, new[] { 0, 1, 2 });
            SheetHit hit = Assert.Single(Ask(new MeshSheetQuery2d(mesh), far + 0.5, far + 0.5 + e / 4).Hits);
            Assert.Equal(new Vector3d(0.5, 0.25, 0.25), hit.Barycentric);
            Assert.Equal(2, hit.Height);
        }

        [Fact]
        public void CoordinatesBeyondDoubleRangeOfProducts()
        {
            double h = 1e308;
            DMesh3 mesh = Mesh(new[] { new[] { -h, -h, -h }, new[] { h, -h, h }, new[] { h, h, h }, new[] { -h, h, -h } },
                new[] { 0, 1, 2 }, new[] { 0, 2, 3 });
            var query = new MeshSheetQuery2d(mesh);
            SheetHit inside = Assert.Single(Ask(query, h / 2, -h / 2).Hits);
            Assert.Equal(0.5, inside.Height / h, 12);
            SheetHit edge = Assert.Single(Ask(query, h / 2, h / 2).Hits);
            Assert.Equal(0.5, edge.Height / h, 12);
            SheetHit side = Assert.Single(Ask(query, 0, -h).Hits);
            Assert.Equal(0, side.Height / h, 12);
        }

        [Theory]
        [InlineData(10), InlineData(-10), InlineData(400), InlineData(-400)]
        public void PowerOfTwoScales_AreBitIdentical(int k)
        {
            double s = Math.Pow(2, k);
            foreach (int seed in new[] { 1, 2 }) {
                DMesh3 mesh = FoldedGrid(seed), scaled = new DMesh3(mesh);
                foreach (int v in scaled.VertexIndices()) scaled.SetVertex(v, s * mesh.GetVertex(v));
                var a = new MeshSheetQuery2d(mesh);
                var b = new MeshSheetQuery2d(scaled);
                Assert.Equal(a.SheetCount, b.SheetCount);
                Assert.Equal(mesh.TriangleIndices().Select(a.SheetOf), mesh.TriangleIndices().Select(b.SheetOf));
                var random = new Random(seed);
                for (int i = 0; i < 300; ++i) {
                    double x = i < 150 ? random.Next(0, 33) * 0.5 : random.NextDouble() * 16, y = i < 150 ? random.Next(0, 33) * 0.5 : random.NextDouble() * 16;
                    Answer p = Ask(a, x, y), q = Ask(b, x * s, y * s);
                    Assert.Equal(p.Status, q.Status);
                    Assert.Equal(p.Hits.Select(h => (h.SheetId, h.TriangleId, h.Barycentric, h.Height * s)),
                        q.Hits.Select(h => (h.SheetId, h.TriangleId, h.Barycentric, h.Height)));
                    Assert.Equal(p.Walls.Select(w => (w.TriangleId, w.MinHeight * s, w.MaxHeight * s)),
                        q.Walls.Select(w => (w.TriangleId, w.MinHeight, w.MaxHeight)));
                }
            }
        }

        // The frames that keep the plan a plan give the same sheets and hits; the tilted ones see other heights, on the surface.
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Frames(string name)
        {
            Similarity s = Similarity.ByName(name);
            bool tilted = s.Rotation.EpsilonEqual(Matrix3d.Identity, 0) == false;
            if (!tilted) {
                DMesh3 mesh = Overhang(), moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var query = new MeshSheetQuery2d(moved);
                Assert.Equal(3, query.SheetCount);
                Vector3d p = s.Apply(new Vector3d(3, 1, 0));
                Answer a = Ask(query, p.x, p.y);
                Assert.Equal(new[] { 0, 1, 2 }, a.Sheets);
                for (int i = 0; i < 3; ++i) Assert.Equal(new[] { 0.75, 1.5, 2.25 }[i], s.Inverse(new Vector3d(p.x, p.y, a.Heights[i])).z, 6);
                return;
            }
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 8, Radius = 1 };
            DMesh3 ball = sphere.Generate().MakeDMesh();
            foreach (int v in ball.VertexIndices()) ball.SetVertex(v, s.Apply(ball.GetVertex(v)));
            var tree = new DMeshAABBTree3(ball, true);
            var balls = new MeshSheetQuery2d(ball);
            Assert.Equal(2, balls.SheetCount);
            Vector3d c = s.Apply(new Vector3d(0.11, -0.07, 0.05));
            Answer two = Ask(balls, c.x, c.y);
            Assert.Equal(2, two.Hits.Count);
            Assert.NotEqual(two.Sheets[0], two.Sheets[1]);
            foreach (SheetHit h in two.Hits) {
                Vector3d on = new Vector3d(c.x, c.y, h.Height);
                Assert.True(MeshQueries.TriangleDistance(ball, tree.FindNearestTriangle(on), on).DistanceSquared <= 1e-12 * s.Scale * s.Scale, "hit off the surface");
            }
        }

        // The index is built in parallel for a large mesh, and queries may run at once: the same answers as one after another.
        [Fact]
        public void ParallelBuildAndConcurrentQueries_GiveTheSameAnswers()
        {
            var mesh = new DMesh3();
            const int cells = 130;  // 33800 triangles, above the threshold of the parallel build
            for (int j = 0; j <= cells; ++j)
                for (int i = 0; i <= cells; ++i)
                    mesh.AppendVertex(new Vector3d(i + 0.8 * Math.Sin(2.0 * i), j, Math.Sin(0.3 * i) + 0.1 * j));
            for (int j = 0; j < cells; ++j) {
                for (int i = 0; i < cells; ++i) {
                    int a = (cells + 1) * j + i;
                    mesh.AppendTriangle(a, a + 1, a + cells + 2);
                    mesh.AppendTriangle(a, a + cells + 2, a + cells + 1);
                }
            }
            var first = new MeshSheetQuery2d(mesh);
            var second = new MeshSheetQuery2d(mesh);
            Assert.True(first.SheetCount > 2);
            var random = new Random(3);
            Vector2d[] points = Enumerable.Range(0, 4000).Select(_ => new Vector2d(random.Next(0, 240) * 0.5, random.NextDouble() * cells)).ToArray();
            var serial = points.Select(p => Ask(first, p.x, p.y)).ToArray();
            var parallel = new Answer[points.Length];
            System.Threading.Tasks.Parallel.For(0, points.Length, i => parallel[i] = Ask(second, points[i].x, points[i].y));
            for (int i = 0; i < points.Length; ++i) {
                Assert.Equal(serial[i].Status, parallel[i].Status);
                Assert.Equal(serial[i].Hits, parallel[i].Hits);
            }
            Assert.Contains(serial, a => a.Hits.Count > 2);
        }

        // A grid of 4 x 4 cells with corners moved by whole steps: folds, overlaps, walls and triangles without area occur.
        static DMesh3 FoldedGrid(int seed)
        {
            var random = new Random(seed);
            var mesh = new DMesh3();
            for (int j = 0; j <= 4; ++j)
                for (int i = 0; i <= 4; ++i)
                    mesh.AppendVertex(new Vector3d(4 * i + 2 * random.Next(-3, 4), 4 * j + 2 * random.Next(-1, 2), random.Next(-4, 5)));
            for (int j = 0; j < 4; ++j) {
                for (int i = 0; i < 4; ++i) {
                    int a = 5 * j + i;
                    mesh.AppendTriangle(a, a + 1, a + 6);
                    mesh.AppendTriangle(a, a + 6, a + 5);
                }
            }
            return mesh;
        }

        // Judged in whole numbers (all coordinates doubled), apart from the library's code.
        [Fact]
        public void FoldedGrids_AgreeWithAWholeNumberJudge()
        {
            int shared = 0, walls = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 mesh = FoldedGrid(seed);
                var query = new MeshSheetQuery2d(mesh);
                var judge = new Judge(mesh);
                for (int t = 0; t < mesh.TriangleCount; ++t) Assert.Equal(judge.Sheet[t], query.SheetOf(t));
                for (long y = -5; y <= 38; ++y) {
                    for (long x = -13; x <= 46; ++x) {
                        Answer a = Ask(query, x, y);
                        judge.Check(2 * x, 2 * y, a.Status, a.Hits, a.Walls, ref shared);
                        walls += a.Walls.Count;
                    }
                }
            }
            Assert.True(shared > 1000 && walls > 100, $"too few edge or wall cases: {shared}, {walls}");
        }

        sealed class Judge
        {
            readonly long[][] v;
            readonly int[][] tri;
            readonly long[] area;
            public readonly int[] Sheet;

            public Judge(DMesh3 mesh)
            {
                v = mesh.VertexIndices().Select(i => mesh.GetVertex(i)).Select(p => new[] { (long)(2 * p.x), (long)(2 * p.y), (long)(2 * p.z) }).ToArray();
                tri = mesh.TriangleIndices().Select(t => mesh.GetTriangle(t)).Select(t => new[] { t.a, t.b, t.c }).ToArray();
                area = tri.Select(t => Cross(v[t[0]][0], v[t[0]][1], v[t[1]][0], v[t[1]][1], v[t[2]][0], v[t[2]][1])).ToArray();
                Sheet = Enumerable.Repeat(-1, tri.Length).ToArray();
                int count = 0;
                for (int first = 0; first < tri.Length; ++first) {
                    if (area[first] == 0 || Sheet[first] >= 0) continue;
                    var stack = new Stack<int>();
                    stack.Push(first);
                    Sheet[first] = count;
                    while (stack.Count > 0) {
                        int s = stack.Pop();
                        for (int t = 0; t < tri.Length; ++t) {
                            if (Sheet[t] >= 0 || Math.Sign(area[t]) != Math.Sign(area[s]) || tri[s].Intersect(tri[t]).Count() != 2) continue;
                            Sheet[t] = count;
                            stack.Push(t);
                        }
                    }
                    ++count;
                }
            }

            static long Cross(long ax, long ay, long bx, long by, long cx, long cy) => (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);

            bool IsWall(int t)
            {
                long[] a = v[tri[t][0]], b = v[tri[t][1]], c = v[tri[t][2]];
                return area[t] == 0 && (Cross(a[0], a[2], b[0], b[2], c[0], c[2]) != 0 || Cross(a[1], a[2], b[1], b[2], c[1], c[2]) != 0);
            }

            public void Check(long x, long y, SheetQueryStatus status, List<SheetHit> hits, List<VerticalHit> walls, ref int shared)
            {
                var points = new SortedDictionary<(int, int, int), int>();
                var onWall = new List<(int, double, double)>();
                for (int t = 0; t < tri.Length; ++t) {
                    long[][] c = tri[t].Select(i => v[i]).ToArray();
                    if (IsWall(t)) {
                        var z = new List<double>();
                        for (int e = 0; e < 3; ++e) {
                            long[] a = c[e], b = c[(e + 1) % 3];
                            if (Cross(a[0], a[1], b[0], b[1], x, y) != 0 || x < Math.Min(a[0], b[0]) || x > Math.Max(a[0], b[0]) ||
                                y < Math.Min(a[1], b[1]) || y > Math.Max(a[1], b[1])) continue;
                            if (a[0] == b[0] && a[1] == b[1]) { z.Add(a[2]); z.Add(b[2]); continue; }
                            double f = a[0] != b[0] ? (double)(x - a[0]) / (b[0] - a[0]) : (double)(y - a[1]) / (b[1] - a[1]);
                            z.Add(a[2] + f * (b[2] - a[2]));
                        }
                        if (z.Count > 0) onWall.Add((t, z.Min() / 2, z.Max() / 2));
                        continue;
                    }
                    if (area[t] == 0) continue;
                    long[] s = {
                        Cross(c[1][0], c[1][1], c[2][0], c[2][1], x, y),
                        Cross(c[2][0], c[2][1], c[0][0], c[0][1], x, y),
                        Cross(c[0][0], c[0][1], c[1][0], c[1][1], x, y)
                    };
                    if (s.Any(k => k * area[t] < 0)) continue;
                    int[] on = Enumerable.Range(0, 3).Where(i => s[i] == 0).ToArray();
                    (int, int, int) key;
                    if (on.Length == 2) key = (Sheet[t], tri[t][3 - on[0] - on[1]], tri[t][3 - on[0] - on[1]]);
                    else if (on.Length == 1) {
                        int[] e = tri[t].Where((_, i) => i != on[0]).OrderBy(i => i).ToArray();
                        key = (Sheet[t], e[0], e[1]);
                    } else key = (Sheet[t], -1, t);
                    if (points.ContainsKey(key)) ++shared;
                    else points[key] = t;
                }
                Assert.Equal(onWall.Count > 0 ? SheetQueryStatus.OnVertical : points.Count > 0 ? SheetQueryStatus.Hit : SheetQueryStatus.NoHit, status);
                Assert.Equal(points.Select(p => (p.Key.Item1, p.Value)).OrderBy(p => p), hits.Select(h => (h.SheetId, h.TriangleId)).OrderBy(p => p));
                Assert.Equal(onWall.Select(w => w.Item1), walls.Select(w => w.TriangleId));
                for (int i = 0; i < walls.Count; ++i) {
                    Assert.Equal(onWall[i].Item2, walls[i].MinHeight, 9);
                    Assert.Equal(onWall[i].Item3, walls[i].MaxHeight, 9);
                }
                for (int i = 0; i < hits.Count; ++i) {
                    SheetHit h = hits[i];
                    int[] t = tri[h.TriangleId];
                    double[] w = {
                        (double)Cross(x, y, v[t[1]][0], v[t[1]][1], v[t[2]][0], v[t[2]][1]) / area[h.TriangleId],
                        (double)Cross(v[t[0]][0], v[t[0]][1], x, y, v[t[2]][0], v[t[2]][1]) / area[h.TriangleId],
                        (double)Cross(v[t[0]][0], v[t[0]][1], v[t[1]][0], v[t[1]][1], x, y) / area[h.TriangleId]
                    };
                    double height = 0;
                    for (int k = 0; k < 3; ++k) {
                        height += w[k] * v[t[k]][2] / 2;
                        if (w[k] == 0 || w[k] == 1) Assert.Equal(w[k], h.Barycentric[k]);
                        else Assert.Equal(w[k], h.Barycentric[k], 12);
                    }
                    Assert.Equal(height, h.Height, 9);
                    if (i > 0) Assert.True((hits[i - 1].Height, hits[i - 1].SheetId, hits[i - 1].TriangleId).CompareTo((h.Height, h.SheetId, h.TriangleId)) < 0);
                }
            }
        }
    }
}
