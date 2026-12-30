using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The MaxDeviation check of the Remesher looks once at the reference triangles below a new triangle instead of splitting it
    /// (TriangleDeviationBounds.OneLook, #3755). Every answer, and so every mesh, stays that of the plain subdivision
    /// </summary>
    public class RemesherOneLookTests
    {
        // an n x n sheet of about unit cells with waves; cells left out; the part behind the middle folded back over the front
        static DMesh3 Sheet(int n, Random rnd, double jitter, double wave, int holes, bool fold)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = i + jitter * (rnd.NextDouble() - 0.5), y = j + jitter * (rnd.NextDouble() - 0.5), z = wave * Math.Sin(0.7 * i) * Math.Cos(0.9 * j);
                    m.AppendVertex(fold && 2 * i > n + 2 ? new Vector3d(n + 2 - x, y, z + 0.1) : new Vector3d(x, y, z));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    if (rnd.Next(n * n) < holes) continue;
                    int a = (n + 1) * j + i, b = a + n + 1;
                    m.AppendTriangle(a, a + 1, b + 1);
                    m.AppendTriangle(a, b + 1, b);
                }
            return m;
        }

        /// <summary> the same answers as the plain walk for all depths, and one instance gives them again on several threads </summary>
        [Fact]
        public void SameAnswersAsThePlainWalk()
        {
            var rnd = new Random(37552);
            int yes = 0, no = 0, gaveUp = 0;
            for (int scene = 0; scene < 60; ++scene) {
                int n = 6 + scene % 7, depth = new[] { 10, 5, 4, 3, 2, 1, 0 }[scene % 7];
                double wave = scene % 3 == 0 ? 0 : 0.15 * rnd.NextDouble(), eps = 0.4 * Math.Pow(0.5, scene % 5);
                DMesh3 m = Sheet(n, rnd, scene % 2 == 0 ? 0 : 0.3, wave, scene % 4 == 1 ? 2 : 0, scene % 6 == 5);
                var tree = new DMeshAABBTree3(m, true);
                var plain = new TriangleDeviationBounds(m);
                var look = new TriangleDeviationBounds(m) { PatchTouchingEdges = true };
                look.UseOneLook();
                look.FlatFirst = look.PrepareFlatRegions(eps);
                var ids = m.VertexIndices().ToList();
                var tris = new List<Triangle3d>();
                var answers = new List<bool>();
                for (int q = 0; q < 150; ++q) {
                    Vector3d o = m.GetVertex(ids[rnd.Next(ids.Count)]);
                    double size = 1 + (n - 1) * rnd.NextDouble();
                    Vector3d point()
                    {
                        Vector3d p = m.GetVertex(ids[rnd.Next(ids.Count)]);
                        for (int k = 0; k < 20 && p.Distance(o) > size; ++k) p = m.GetVertex(ids[rnd.Next(ids.Count)]);
                        return q % 2 == 0 ? p : p + new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 0.9 * eps * rnd.NextDouble());
                    }
                    var t = new Triangle3d(point(), point(), point());
                    bool within = plain.IsWithin(tree, t.V0, t.V1, t.V2, eps, depth);
                    Assert.True(within == look.IsWithin(tree, t.V0, t.V1, t.V2, eps, depth), $"scene {scene}, triangle {q}: {within} in {depth} levels");
                    if (within) ++yes; else ++no;
                    if (!within && depth < 6 && plain.IsWithin(tree, t.V0, t.V1, t.V2, eps, 9)) ++gaveUp;
                    tris.Add(t); answers.Add(within);
                }
                gParallel.ForRange(tris.Count, k => Assert.Equal(answers[k], look.IsWithin(tree, tris[k].V0, tris[k].V1, tris[k].V2, eps, depth)));
            }
            Assert.True(yes > 1500 && no > 1500 && gaveUp > 200, $"{yes} {no} {gaveUp}");
        }

        /// <summary>
        /// IsWithinAs: the answers of a walk with PatchBound, which accepts triangles that one look alone leaves open (#2964: 2 of 60,000 questions of a real model, and it got other tets)
        /// </summary>
        [Fact]
        public void SameAnswersAsAWalkWithThePatchBound()
        {
            var rnd = new Random(29640);
            int yes = 0, no = 0, onlyPatch = 0;
            for (int scene = 0; scene < 60; ++scene) {
                int n = 6 + scene % 7, depth = 1 + scene % 6;
                double eps = 0.4 * Math.Pow(0.5, scene % 5);
                DMesh3 m = Sheet(n, rnd, scene % 2 == 0 ? 0 : 0.3, scene % 3 == 0 ? 0 : 0.15 * rnd.NextDouble(), scene % 4 == 1 ? 2 : 0, scene % 6 == 5);
                var tree = new DMeshAABBTree3(m, true);
                TriangleDeviationBounds patch = new TriangleDeviationBounds(m) { PatchBound = true }, look = new TriangleDeviationBounds(m) { PatchBound = true };
                look.UseOneLook();
                look.FlatFirst = look.PrepareFlatRegions(eps);
                var cache = new TriangleDeviationBounds.QueryCache(tree, eps);
                for (int q = 0; q < 150; ++q) {
                    Vector3d point() => m.GetVertex(rnd.Next(m.MaxVertexID)) + (q % 3 == 0 ? Vector3d.Zero : new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 1.02 * eps * rnd.NextDouble()));
                    Vector3d a = point(), b = point(), c = point();
                    bool within = patch.IsWithin(tree, a, b, c, eps, depth, null);
                    Assert.True(within == look.IsWithinAs(patch, tree, a, b, c, eps, depth, cache), $"scene {scene}, triangle {q}: {within} in {depth} levels");
                    if (within) ++yes; else ++no;
                    if (within && !look.IsWithin(tree, a, b, c, eps, depth)) ++onlyPatch;
                }
            }
            Assert.True(yes > 500 && no > 500 && onlyPatch > 10, $"{yes} {no} {onlyPatch}");
        }

        /// <summary> tolerances of a few rounding steps of the coordinates, far from the origin: the plain walk measures rounded corners there </summary>
        [Fact]
        public void SameAnswers_ToleranceNearTheRoundingOfTheCoordinates()
        {
            int yes = 0, no = 0, looks = 0;
            var bad = new List<string>();
            for (int scene = 0; scene < 400; ++scene) {
                var rnd = new Random(37720 + scene);
                double far = Math.Pow(10, 10 + 3.5 * rnd.NextDouble()), step = MathUtil.Epsilon * far, eps = step * Math.Pow(2, 9 * rnd.NextDouble() - 3);
                DMesh3 m = Sheet(6, rnd, 0.3, scene % 2 == 0 ? 0 : 4 * step, 0, false);
                Quaterniond turn = new Quaterniond(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()).Normalized, 360 * rnd.NextDouble());
                MeshTransforms.Rotate(m, Vector3d.Zero, turn);
                MeshTransforms.Translate(m, far * new Vector3d(1, 0.7, -0.4));
                var tree = new DMeshAABBTree3(m, true);
                var plain = new TriangleDeviationBounds(m);
                var look = new TriangleDeviationBounds(m) { PatchTouchingEdges = true };
                look.UseOneLook();
                if (scene % 4 < 2) look.FlatFirst = look.PrepareFlatRegions(eps);
                for (int q = 0; q < 40; ++q) {
                    Vector3d a = m.GetVertex(rnd.Next(m.MaxVertexID)), b = m.GetVertex(rnd.Next(m.MaxVertexID)), c = m.GetVertex(rnd.Next(m.MaxVertexID));
                    bool within = plain.IsWithin(tree, a, b, c, eps, 6);
                    if (within != look.IsWithin(tree, a, b, c, eps, 6)) bad.Add($"{scene}/{q} {within} {far:E1} {eps/step:F2}");
                    if (within) ++yes; else ++no;
                }
                looks += (int)look.LookCertified;
            }
            Assert.True(bad.Count == 0 && yes > 1000 && no > 1000 && looks > 100, $"{yes} {no} {looks}, {bad.Count} differ: " + string.Join(", ", bad.Take(12)));
        }

        // a sphere with bumps, or two plates with waves and a gap
        static DMesh3 Input(string shape, int cells = 21)
        {
            if (shape == "waves") {
                DMesh3 m = Sheet(26, new Random(1), 0.3, 0.25, 3, false);
                return new DMesh3(m, true);
            }
            var gen = new Sphere3Generator_NormalizedCube() { Radius = 10, EdgeVertices = cells + 1 };
            DMesh3 s = gen.Generate().MakeDMesh();
            foreach (int v in s.VertexIndices().ToList()) {
                Vector3d p = s.GetVertex(v);
                s.SetVertex(v, p * (1 + 0.03 * Math.Sin(0.6 * p.x) * Math.Cos(0.5 * p.y + 0.3 * p.z)));
            }
            return s;
        }

        static Remesher Remeshed(DMesh3 input, double edge, double eps, bool look, Action<Remesher> more = null)
        {
            var r = new Remesher(new DMesh3(input)) { MaxDeviation = eps, PreventNormalFlips = true, SmoothSpeedT = 0.5, DeviationOneLook = look };
            r.SetTargetEdgeLength(edge);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(input)));
            MeshConstraintUtil.PreserveBoundaryLoops(r);
            more?.Invoke(r);
            for (int pass = 0; pass < 3; ++pass) r.BasicRemeshPass();
            return r;
        }

        static void AssertSame(DMesh3 a, DMesh3 b, double scale = 1)
        {
            Assert.True(a.VertexIndices().SequenceEqual(b.VertexIndices()) && a.TriangleIndices().SequenceEqual(b.TriangleIndices()));
            foreach (int v in a.VertexIndices()) Assert.Equal(scale * a.GetVertex(v), b.GetVertex(v));
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        [Theory]
        [InlineData("sphere", 3, 0.2, false)]
        [InlineData("sphere", 5, 0.05, true)]
        [InlineData("sphere", 4, 0.004, false)]
        [InlineData("waves", 3, 0.1, true)]
        [InlineData("waves", 5, 0.02, false)]
        public void SameMeshWithAndWithout(string shape, double edge, double eps, bool intersections)
        {
            DMesh3 input = Input(shape);
            Remesher without = Remeshed(input, edge, eps, false, r => r.PreventSelfIntersections = intersections);
            Assert.True(without.DeviationRejected > 0 && without.Mesh.TriangleCount < input.TriangleCount, $"{without.DeviationRejected} {without.Mesh.TriangleCount}");
            foreach (bool parallel in new[] { true, false }) {
                Remesher with = Remeshed(input, edge, eps, true, r => { r.PreventSelfIntersections = intersections; r.EnableParallelSmooth = r.EnableParallelProjection = parallel; });
                Assert.Equal(without.DeviationRejected, with.DeviationRejected);
                Assert.True(without.DeviationLookCertified == 0 && with.DeviationLookCertified > 500, $"{with.DeviationLookCertified}");
                AssertSame(without.Mesh, with.Mesh);
            }
        }

        /// <summary> on one instance: another tolerance, then another reference </summary>
        [Fact]
        public void ChangedToleranceAndReference()
        {
            DMesh3 input = Input("sphere");
            Remesher run(bool look) => Remeshed(input, 3, 0.2, look, r => {
                r.BasicRemeshPass();
                r.MaxDeviation = 0.03;
                r.BasicRemeshPass();
                var moved = new DMesh3(input);
                MeshTransforms.Scale(moved, 1.01);
                r.MaxDeviation = 0.4;
                r.SetDeviationReference(moved);
            });
            Remesher a = run(false), b = run(true);
            Assert.True(a.DeviationRejected > 0);
            Assert.Equal(a.DeviationRejected, b.DeviationRejected);
            AssertSame(a.Mesh, b.Mesh);
        }

        /// <summary> the similarity images: the scales 2^k give the same mesh bit for bit, the others the one of the plain walk </summary>
        [Fact]
        public void Similarities()
        {
            DMesh3 input = Input("sphere", 14), reference = null;
            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3(input);
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                Remesher look = Remeshed(m, s.ApplyLength(5), s.ApplyLength(0.1), true);
                Assert.True(look.Mesh.IsClosed() && look.Mesh.TriangleCount < input.TriangleCount && look.DeviationLookCertified > 50, $"{s.Name}: {input.TriangleCount} {look.Mesh.TriangleCount} {look.DeviationLookCertified}");
                if (s.Name == Similarity.Identity.Name) reference = look.Mesh;
                if (s.IsExact) AssertSame(reference, look.Mesh, s.Scale);
                if (!s.IsExact || reference == look.Mesh) AssertSame(Remeshed(m, s.ApplyLength(5), s.ApplyLength(0.1), false).Mesh, look.Mesh);
            }
        }
    }
}
