using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class SolidFractureTests
    {
        readonly ITestOutputHelper output;
        public SolidFractureTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 Box(Vector3d center, double half)
        {
            var gen = new TrivialBox3Generator { Box = new Box3d(center, new Vector3d(half, half, half)) };
            gen.Generate();
            return gen.MakeDMesh();
        }

        // a closed upright cylinder, radius 1, height 4, with 2 * slices * (rings + 1) triangles
        static DMesh3 Pillar(int slices, int rings)
        {
            var mesh = new DMesh3();
            for (int r = 0; r <= rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    double a = 2 * Math.PI * s / slices;
                    mesh.AppendVertex(new Vector3d(Math.Cos(a), 4.0 * r / rings, Math.Sin(a)));
                }
            }
            int bottom = mesh.AppendVertex(new Vector3d(0, 0, 0)), top = mesh.AppendVertex(new Vector3d(0, 4, 0));
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    int a = r * slices + s, b = r * slices + (s + 1) % slices, c = a + slices, d = b + slices;
                    mesh.AppendTriangle(a, c, d);
                    mesh.AppendTriangle(a, d, b);
                }
            }
            for (int s = 0; s < slices; ++s) {
                int t = (s + 1) % slices;
                mesh.AppendTriangle(bottom, s, t);
                mesh.AppendTriangle(top, rings * slices + t, rings * slices + s);
            }
            return mesh;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static double NearestSqr(DMeshAABBTree3 tree, Vector3d q)
        {
            tree.FindNearestTriangle(q, out double d);
            return d;
        }

        static void CheckPieces(DMesh3 solid, SolidFracture f)
        {
            Assert.True(f.Status == SolidFractureStatus.Success, f.Status + " " + f.Error);
            double total = Volume(solid);
            var faces = new Dictionary<string, int>();
            var tree = new DMeshAABBTree3(solid, true);
            double diag = solid.GetBounds().DiagonalLength;
            static string Key(Vector3d a, Vector3d b, Vector3d c)
            {
                string[] v = { a.ToString("R"), b.ToString("R"), c.ToString("R") };
                int first = 0;
                for (int i = 1; i < 3; ++i)
                    if (string.CompareOrdinal(v[i], v[first]) < 0) first = i;
                return v[first] + "|" + v[(first + 1) % 3] + "|" + v[(first + 2) % 3];
            }
            foreach (var p in f.Pieces) {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Mesh) ?? "");
                Assert.True(p.Volume > 0);
                foreach (int tid in p.Mesh.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    p.Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    faces.Add(Key(a, b, c), p.Mesh.GetTriangleGroup(tid));
                }
            }
            foreach (var p in f.Pieces) {
                foreach (int tid in p.Mesh.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    p.Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    if (p.Mesh.GetTriangleGroup(tid) == f.InteriorGroupID) {
                        Assert.True(faces.ContainsKey(Key(a, c, b)), "inner triangle without its twin");
                    } else {
                        Vector3d q = p.Mesh.GetTriCentroid(tid);
                        Assert.True(Math.Sqrt(NearestSqr(tree, q)) <= 1e-7 * diag, "outer triangle off the surface");
                    }
                }
            }
            Assert.InRange(f.Pieces.Sum(p => p.Volume), total * (1 - 1e-9), total * (1 + 1e-9));
            foreach (var c in f.Contacts) {
                var op = new ExactMeshBoolean(f.Pieces[c.PieceA].Mesh, f.Pieces[c.PieceB].Mesh, ExactMeshBoolean.Operations.Intersection);
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.Result.TriangleCount == 0 || Math.Abs(Volume(op.Result)) <= 1e-12 * total, "pieces overlap");
            }
        }

        static SolidFracture Run(DMesh3 solid, IReadOnlyList<Vector3d> seeds, double minPiece = 0.01)
        {
            var f = new SolidFracture(solid, seeds) { MinPieceFraction = minPiece };
            f.Compute();
            return f;
        }

        [Fact]
        public void TwoSeeds_CutABoxInHalves()
        {
            var f = Run(Box(Vector3d.Zero, 0.5), new[] { new Vector3d(-0.25, 0, 0), new Vector3d(0.25, 0, 0) });
            CheckPieces(Box(Vector3d.Zero, 0.5), f);
            Assert.Equal(2, f.Pieces.Count);
            Assert.InRange(f.Pieces[0].Volume, 0.5 - 1e-12, 0.5 + 1e-12);
            Assert.InRange(f.Pieces[1].Volume, 0.5 - 1e-12, 0.5 + 1e-12);
            Assert.InRange(Assert.Single(f.Contacts).Area, 1 - 1e-12, 1 + 1e-12);
        }

        [Fact]
        public void Pillar_ThirtyPieces()
        {
            DMesh3 pillar = Pillar(40, 24);
            var seeds = SolidFracture.RandomSeeds(pillar, 30, 7);
            var watch = System.Diagnostics.Stopwatch.StartNew();
            var f = Run(pillar, seeds);
            output.WriteLine($"{pillar.TriangleCount} triangles, {f.Pieces.Count} pieces, {watch.ElapsedMilliseconds} ms");
            CheckPieces(pillar, f);
            Assert.InRange(f.Pieces.Count, 25, 40);
        }

        [Fact]
        public void GridSeeds_CosphericalSites()
        {
            var seeds = new List<Vector3d>();
            for (int x = 0; x < 3; ++x)
                for (int y = 0; y < 3; ++y)
                    for (int z = 0; z < 3; ++z)
                        seeds.Add(new Vector3d((x - 1) / 3.0, (y - 1) / 3.0, (z - 1) / 3.0));
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds);
            CheckPieces(box, f);
            Assert.Equal(27, f.Pieces.Count);
        }

        [Fact]
        public void HollowBox_AndSecondPart()
        {
            DMesh3 solid = Box(Vector3d.Zero, 1);
            DMesh3 hole = Box(Vector3d.Zero, 0.6);
            hole.ReverseOrientation();
            MeshEditor.Append(solid, hole);
            MeshEditor.Append(solid, Box(new Vector3d(4, 0, 0), 0.5));
            var seeds = SolidFracture.RandomSeeds(solid, 12, 3);
            CheckPieces(solid, Run(solid, seeds));
            // one seed: the hollow box stays one piece with its cavity, the other part is a second one
            var one = Run(solid, new[] { Vector3d.Zero });
            CheckPieces(solid, one);
            Assert.Equal(2, one.Pieces.Count);
        }

        [Fact]
        public void SmallPieces_AreJoinedWithANeighbour()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var seeds = new[] { new Vector3d(-0.2, 0, 0), new Vector3d(0.2, 0, 0), new Vector3d(0.74, 0.74, 0.74) };
            var kept = Run(box, seeds, 0);
            CheckPieces(box, kept);
            Assert.Equal(3, kept.Pieces.Count);
            double smallest = kept.Pieces.Min(p => p.Volume);
            Assert.True(smallest < 0.1 / 3, "the corner piece is small: " + smallest);
            var joined = Run(box, seeds, 0.1);
            CheckPieces(box, joined);
            Assert.Equal(2, joined.Pieces.Count);
        }

        [Fact]
        public void Groups_KeepTheSurfaceAndMarkTheInside()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            box.EnableTriangleGroups();
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, 5);
            var f = Run(box, SolidFracture.RandomSeeds(box, 4, 1));
            CheckPieces(box, f);
            Assert.Equal(6, f.InteriorGroupID);
            var groups = f.Pieces.SelectMany(p => p.Mesh.TriangleIndices().Select(t => p.Mesh.GetTriangleGroup(t))).Distinct();
            Assert.Equal(new[] { 5, 6 }, groups.OrderBy(g => g));
        }

        [Fact]
        public void ImpactSeeds_MakeSmallPiecesAtTheImpact()
        {
            DMesh3 pillar = Pillar(24, 8);
            var impact = new Vector3d(1, 1, 0);
            var seeds = SolidFracture.ImpactSeeds(pillar, impact, 3, 40, 2);
            Assert.Equal(40, seeds.Count);
            Assert.True(seeds.Count(s => s.Distance(impact) < 0.75) >= 15);
            CheckPieces(pillar, Run(pillar, seeds, 0));
        }

        [Fact]
        public void Refusals()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, new Vector3d[0]);
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            f = Run(box, new[] { Vector3d.Zero, Vector3d.Zero });
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            f = Run(box, new[] { new Vector3d(double.NaN, 0, 0) });
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            DMesh3 open = Box(Vector3d.Zero, 0.5);
            open.RemoveTriangle(0);
            f = Run(open, new[] { Vector3d.Zero });
            Assert.Equal(SolidFractureStatus.OpenInput, f.Status);
            Assert.Empty(f.Pieces);
        }

        static List<Vector3d> Positions(SolidFracture f) =>
            f.Pieces.SelectMany(p => p.Mesh.TriangleIndices().SelectMany(t => {
                Index3i i = p.Mesh.GetTriangle(t);
                return new[] { p.Mesh.GetVertex(i.a), p.Mesh.GetVertex(i.b), p.Mesh.GetVertex(i.c) };
            })).ToList();

        [Fact]
        public void SameResultAgain_AndInPowerOfTwoFrames()
        {
            DMesh3 pillar = Pillar(20, 6);
            var seeds = SolidFracture.RandomSeeds(pillar, 12, 5);
            var f = Run(pillar, seeds);
            var first = Positions(f);
            Assert.True(f.Compute());
            Assert.Equal(first, Positions(f));
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(pillar);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
                var g = Run(moved, seeds.Select(s.Apply).ToList());
                if (s.IsExact) {
                    CheckPieces(moved, g);
                    Assert.Equal(first.Select(s.Apply), Positions(g));
                } else {
                    Assert.True(g.Status == SolidFractureStatus.Success, s.Name + " " + g.Error);
                    Assert.Equal(f.Pieces.Count, g.Pieces.Count);
                    double scale = s.Scale * s.Scale * s.Scale;
                    for (int i = 0; i < f.Pieces.Count; ++i)
                        Assert.InRange(g.Pieces[i].Volume / scale, f.Pieces[i].Volume - 1e-3, f.Pieces[i].Volume + 1e-3);
                }
            }
        }
    }
}
