using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3245: FillHoles fanned each loop of a ring-shaped section on its own, two overlapping disks, and returned true
    public class PlaneCutNestedLoopsTests
    {
        static DMesh3 Torus(Vector3d center, double r0, double r1, int n = 36, int m = 18)
        {
            var mesh = new DMesh3();
            mesh.EnableTriangleGroups();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                for (int j = 0; j < m; ++j) {
                    double b = 2 * Math.PI * (j + 0.5) / m;
                    double r = r0 + r1 * Math.Cos(b);
                    mesh.AppendVertex(center + new Vector3d(r * Math.Cos(a), r * Math.Sin(a), r1 * Math.Sin(b)));
                }
            }
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < m; ++j) {
                    int a = i * m + j, b = (i + 1) % n * m + j, c = (i + 1) % n * m + (j + 1) % m, d = i * m + (j + 1) % m;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static MeshPlaneCut CutAt(DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            var cut = new MeshPlaneCut(mesh, origin, normal);
            Assert.True(cut.Cut());
            return cut;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void RingSection_GetsACleanCap(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double up in new[] { 1.0, -1.0 }) {
                DMesh3 mesh = Invariance.Transformed(Torus(Vector3d.Zero, 1, 0.35), s);
                Vector3d origin = s.Apply(new Vector3d(0, 0, 0.11));
                Vector3d normal = (s.Apply(new Vector3d(0, 0, 0.11 + up)) - origin).Normalized;
                MeshPlaneCut cut = CutAt(mesh, origin, normal);
                Assert.Equal(2, cut.CutLoops.Count);
                Assert.True(cut.FillHoles(7));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
                Assert.True(mesh.IsClosed());
                // one fill in the outer loop's entry, none in the hole's
                Assert.Equal(1, cut.LoopFillTriangles.Count(t => t.Length == 0));
                int[] cap = cut.LoopFillTriangles.Single(t => t.Length > 0);
                Assert.Equal(cut.CutLoops.Sum(l => l.VertexCount), cap.Length);
                Assert.All(cap, t => Assert.Equal(7, mesh.GetTriangleGroup(t)));
            }
        }

        // two rings, one in the other: two caps; and a ring beside a ball keeps the ball's fan
        [Fact]
        public void TwoRingsAndADisk_AreAllFilled()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 3, 0.35, 72, 18);
            MeshEditor.Append(mesh, Torus(Vector3d.Zero, 1, 0.35));
            MeshEditor.Append(mesh, new Sphere3Generator_NormalizedCube { Radius = 0.3 }.Generate().MakeDMesh());
            MeshEditor.Append(mesh, Torus(new Vector3d(9, 0, 0), 1, 0.35));
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.11), Vector3d.AxisZ);
            Assert.Equal(7, cut.CutLoops.Count);
            Assert.True(cut.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.Equal(3, cut.LoopFillTriangles.Count(t => t.Length == 0));
        }

        // loops side by side are fanned as ever
        [Fact]
        public void SeparateLoops_AreStillFans()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 1, 0.35);
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0.05, 0, 0), Vector3d.AxisX);
            Assert.Equal(2, cut.CutLoops.Count);
            var fanned = new DMesh3(mesh);
            foreach (EdgeLoop loop in cut.CutLoops)
                Assert.True(new SimpleHoleFiller(fanned, loop).Fill(fanned.AllocateTriangleGroup()));
            Assert.True(cut.FillHoles());
            Assert.Equal(fanned.VertexIndices().Select(fanned.GetVertex), mesh.VertexIndices().Select(mesh.GetVertex));
            Assert.Equal(fanned.TriangleIndices().Select(fanned.GetTriangle), mesh.TriangleIndices().Select(mesh.GetTriangle));
        }

        // a U-shaped prism: its section is not star-shaped from the centroid, and a fan would cross itself
        static DMesh3 UPrism()
        {
            var outline = new[] { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 4), new Vector2d(4, 4), new Vector2d(4, 1),
                new Vector2d(1, 1), new Vector2d(1, 4), new Vector2d(0, 4) };
            var caps = new[] { new[] { 0, 1, 4 }, new[] { 0, 4, 5 }, new[] { 1, 2, 3 }, new[] { 1, 3, 4 }, new[] { 0, 5, 7 }, new[] { 5, 6, 7 } };
            var mesh = new DMesh3();
            for (int z = 0; z < 2; ++z) {
                foreach (Vector2d p in outline)
                    mesh.AppendVertex(new Vector3d(p.x, p.y, z));
            }
            foreach (var t in caps) {
                mesh.AppendTriangle(t[0], t[2], t[1]);
                mesh.AppendTriangle(t[0] + 8, t[1] + 8, t[2] + 8);
            }
            for (int i = 0; i < 8; ++i) {
                int j = (i + 1) % 8;
                mesh.AppendTriangle(i, j, j + 8);
                mesh.AppendTriangle(i, j + 8, i + 8);
            }
            return mesh;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void NotStarShapedSection_GetsACleanCap(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 mesh = Invariance.Transformed(UPrism(), s);
            Vector3d origin = s.Apply(new Vector3d(0, 0, 0.5));
            MeshPlaneCut cut = CutAt(mesh, origin, (s.Apply(new Vector3d(0, 0, 1.5)) - origin).Normalized);
            Assert.Single(cut.CutLoops);
            Assert.True(cut.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.Equal(cut.CutLoops[0].VertexCount - 2, cut.LoopFillTriangles[0].Length);
        }

        // a ring of thousands of vertices is filled in no time
        [Fact]
        public void LargeRing_IsFilled()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 1, 0.35, 8000, 6);
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.11), Vector3d.AxisZ);
            Assert.True(cut.FillHoles());
            Assert.True(mesh.IsClosed());
            Assert.Equal(cut.CutLoops.Sum(l => l.VertexCount), cut.LoopFillTriangles.Sum(t => t.Length));
        }

        // loops of equal orientation (a shell inside a shell, not a cavity) are fanned as before
        [Fact]
        public void EquallyOrientedNestedLoops_AreStillFans()
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = 2 }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, new Sphere3Generator_NormalizedCube { Radius = 1 }.Generate().MakeDMesh());
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
            Assert.True(cut.FillHoles());
            Assert.All(cut.LoopFillTriangles, t => Assert.NotEmpty(t));
        }
    }
}
