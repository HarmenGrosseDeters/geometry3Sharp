using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3922: the check of the caps (CapNotClean, CutDefects) for caps with very many triangles, ExactMeshCapCheck
    public class PlaneCutCapCheckTests
    {
        // an open prism along x over a polygon in y, z, with every side divided into equal parts. lean: shifts one end, so that the walls are oblique
        static DMesh3 Prism(Vector2d[] polygon, int perSide, double lean = 0)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < polygon.Length; ++i)
                for (int k = 0; k < perSide; ++k) {
                    Vector2d p = polygon[i] + (polygon[(i + 1) % polygon.Length] - polygon[i]) * ((double)k / perSide);
                    mesh.AppendVertex(new Vector3d(0, p.x, p.y));
                    mesh.AppendVertex(new Vector3d(3, p.x + lean, p.y));
                }
            for (int i = 0, n = mesh.VertexCount / 2; i < n; ++i) {
                int j = (i + 1) % n;
                mesh.AppendTriangle(2 * i, 2 * j, 2 * i + 1);
                mesh.AppendTriangle(2 * j, 2 * j + 1, 2 * i + 1);
            }
            return mesh;
        }

        static readonly Vector2d[] Triangle = { new Vector2d(-2, -1), new Vector2d(2, -0.7), new Vector2d(0.3, 1.9) };
        static readonly Vector2d[] Step = { new Vector2d(-2, -1), new Vector2d(2, -1), new Vector2d(2, 0), new Vector2d(1, 0), new Vector2d(1, 6),
            new Vector2d(-1, 6), new Vector2d(-1, 0), new Vector2d(-2, 0) };

        static readonly Vector3d Origin = new Vector3d(1.3, 0.01, 0);

        static MeshPlaneCut Cut(DMesh3 mesh, Vector3d origin, Vector3d normal, bool allPairs, out bool filled)
        {
            var cut = new MeshPlaneCut(new DMesh3(mesh), origin, normal) { CapCheckAllPairs = allPairs };
            Assert.True(cut.Cut());
            filled = cut.FillHoles();
            return cut;
        }

        // more corners than a vertex can have triangles (DMesh3): no fan, and it was refused before
        [Fact]
        public void ACapWithMoreCornersThanAFanCanHave_IsFilled()
        {
            MeshPlaneCut cut = Cut(Prism(Triangle, 8000), Origin, Vector3d.AxisX, false, out bool filled);
            Assert.True(filled);
            Assert.False(cut.CapNotClean);
            Assert.Equal(MeshRobustRepair.Defects.None, cut.CutDefects);
            Assert.True(cut.CutLoops[0].VertexCount > 40000);
            Assert.Equal(cut.CutLoops[0].VertexCount - 2, cut.LoopFillTriangles[0].Length);
            Assert.InRange(cut.CapWallPairs, 1, 12 * cut.LoopFillTriangles[0].Length);
            Assert.All(cut.Mesh.EdgeIndices(), e => Assert.True(!cut.Mesh.IsBoundaryEdge(e) || cut.Mesh.GetEdgePoint(e, 0.5).x == 0));
        }

        // up to that limit a fan as before
        [Fact]
        public void ACapWithAsManyCornersAsAFanCanHave_IsAFan()
        {
            Vector2d[] circle = Enumerable.Range(0, 16383).Select(i => new Vector2d(Math.Cos(2 * Math.PI * i / 16383), Math.Sin(2 * Math.PI * i / 16383))).ToArray();
            MeshPlaneCut cut = Cut(Prism(circle, 1), Origin, Vector3d.AxisX, false, out bool filled);
            Assert.True(filled);
            Assert.Equal(32766, cut.CutLoops[0].VertexCount);
            Assert.Equal(32766, cut.LoopFillTriangles[0].Length);
        }

        // a triangle without area that goes through a cap is no crossing
        [Fact]
        public void ATriangleWithoutArea_ThroughACap_IsNoCrossing()
        {
            foreach (bool allPairs in new[] { false, true }) {
                DMesh3 mesh = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 2 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                int[] box = mesh.TriangleIndices().ToArray();
                mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(0.5, 0.25, -1)), mesh.AppendVertex(new Vector3d(0.5, 0.25, 0)), mesh.AppendVertex(new Vector3d(0.5, 0.25, 1)), 0);
                var part = new MeshFaceSelection(mesh);
                part.Select(box);
                var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 0.5), Vector3d.AxisZ) { CapCheckAllPairs = allPairs, CutFaceSet = part };
                Assert.True(cut.Cut());
                Assert.True(cut.FillHoles());
                Assert.Equal(allPairs, cut.CapWallPairs < 0);
                Assert.Equal(MeshRobustRepair.Defects.None, cut.CutDefects);
            }
        }

        // one corner more than that, on a ring of corners in the plane: no fan
        [Fact]
        public void ACapWithOneCornerMoreThanAFanCanHave_IsTriangulated()
        {
            const int N = 32767;
            var mesh = new DMesh3();
            for (int i = 0; i < N; ++i) {
                double t = 3.0 * i / N;
                Vector2d p = Triangle[(int)t] + (t - (int)t) * (Triangle[((int)t + 1) % 3] - Triangle[(int)t]);
                foreach (double x in new[] { -1.0, 0, 1 })
                    mesh.AppendVertex(new Vector3d(x, p.x, p.y));
            }
            for (int i = 0; i < N; ++i)
                for (int k = 0; k < 2; ++k) {
                    int a = 3 * i + k, b = 3 * ((i + 1) % N) + k;
                    mesh.AppendTriangle(a, b, a + 1);
                    mesh.AppendTriangle(b, b + 1, a + 1);
                }
            MeshPlaneCut cut = Cut(mesh, Vector3d.Zero, Vector3d.AxisX, false, out bool filled);
            Assert.True(filled);
            Assert.Equal(N, cut.CutLoops[0].VertexCount);
            Assert.Equal(N - 2, cut.LoopFillTriangles[0].Length);
        }

        // a corner of a cap, or of another triangle, that is not finite: no exception, and the same result as with all pairs
        [Fact]
        public void CornersThatAreNotFinite_GiveTheResultOfAllPairs()
        {
            foreach (double bad in new[] { double.PositiveInfinity, double.NegativeInfinity, double.NaN })
                foreach (bool atTheCap in new[] { true, false }) {
                    DMesh3 mesh = new DMesh3();
                    foreach (double z in new[] { -1.0, 1.0 })
                        foreach (Vector2d q in new[] { new Vector2d(0, 0.1), new Vector2d(1, 0.3), new Vector2d(0.2, 1) })
                            mesh.AppendVertex(new Vector3d(q.x, q.y, z));
                    for (int i = 0; i < 3; ++i) {
                        int j = (i + 1) % 3;
                        mesh.AppendTriangle(i, j, 3 + j);
                        mesh.AppendTriangle(i, 3 + j, 3 + i);
                    }
                    MeshFaceSelection part = null;
                    if (atTheCap)
                        mesh.SetVertex(3, new Vector3d(0, bad, 1));
                    else {
                        int[] cutPart = mesh.TriangleIndices().ToArray();
                        mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(0.3, 0.4, -1)), mesh.AppendVertex(new Vector3d(0.4, 0.4, 1)), mesh.AppendVertex(new Vector3d(0.4, bad, 1)));
                        part = new MeshFaceSelection(mesh);
                        part.Select(cutPart);
                    }
                    MeshPlaneCut[] cuts = new[] { false, true }.Select(all => {
                        var cut = new MeshPlaneCut(new DMesh3(mesh), Vector3d.Zero, new Vector3d(1, 0, 1).Normalized) { CapCheckAllPairs = all, CutFaceSet = part };
                        cut.Cut();
                        Assert.Equal(cut.FillHoles(), !cut.CapNotClean && cut.LoopFillTriangles.All(t => t != null));
                        return cut;
                    }).ToArray();
                    Assert.Equal(cuts[1].CapNotClean, cuts[0].CapNotClean);
                    Assert.Equal(cuts[1].CutDefects, cuts[0].CutDefects);
                    if (!atTheCap)
                        Assert.True(cuts[0].CapWallPairs >= 0);
                }
        }

        // many triangles beside a cap that lie at an angle to it, so that their boxes are over it: all pairs are compared as before, after few of these
        [Fact]
        public void ManyLongObliqueWalls_AreLeftToAllPairs()
        {
            DMesh3 mesh = Prism(Triangle, 100);
            int[] cutPart = mesh.TriangleIndices().ToArray();
            for (int i = 0; i < 800; ++i) {
                double d = 20 + 0.01 * i;
                mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(0.3, 50 + d, -50)), mesh.AppendVertex(new Vector3d(0.3, -50 + d, 50)), mesh.AppendVertex(new Vector3d(2.3, d, 0)));
            }
            foreach (bool crossed in new[] { false, true }) {
                // (one that goes through the cap)
                if (crossed)
                    mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(1, 0.2, 0.1)), mesh.AppendVertex(new Vector3d(1, 0.3, 0.1)), mesh.AppendVertex(new Vector3d(2, 0.2, 0.2)));
                var part = new MeshFaceSelection(mesh);
                part.Select(cutPart);
                foreach (bool allPairs in new[] { false, true }) {
                    var cut = new MeshPlaneCut(new DMesh3(mesh), Origin, Vector3d.AxisX) { CapCheckAllPairs = allPairs, CutFaceSet = part };
                    Assert.True(cut.Cut());
                    Assert.Equal(!crossed, cut.FillHoles());
                    Assert.Equal(crossed, cut.CapNotClean);
                    Assert.Equal(-1, cut.CapWallPairs);
                    Assert.Equal(crossed ? MeshRobustRepair.Defects.SelfIntersections : MeshRobustRepair.Defects.None, cut.CutDefects);
                }
            }
        }

        // straight sides with many corners: the pairs compared grow with the corners, not with their square (all pairs of boxes: more than 100 times as many
        // here), for a fan and for a triangulated cap, for walls across the plane and oblique ones, and in every frame
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void StraightSidesWithManyCorners_ComparesFewPairs(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (Vector2d[] polygon in new[] { Triangle, Step })
                foreach (double lean in new[] { 0, 2.5 })
                    foreach (Vector3d normal in new[] { Vector3d.AxisX, new Vector3d(1, 0.1, -0.1).Normalized }) {
                        DMesh3 mesh = Invariance.Transformed(Prism(polygon, 2000 / polygon.Length, lean), s);
                        MeshPlaneCut cut = Cut(mesh, s.Apply(Origin), s.ApplyDirection(normal), false, out bool filled);
                        if (s.IsExact)
                            Assert.Equal(Cut(Prism(polygon, 2000 / polygon.Length, lean), Origin, normal, false, out _).CapWallPairs, cut.CapWallPairs);
                        Assert.True(filled);
                        Assert.False(cut.CapNotClean);
                        Assert.Equal(MeshRobustRepair.Defects.None, cut.CutDefects);
                        Assert.InRange(cut.CapWallPairs, 1, 12 * cut.LoopFillTriangles[0].Length);
                    }
        }

        static DMesh3 Part(Random random)
        {
            DMesh3 part;
            switch (random.Next(6)) {
                case 0: part = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh(); break;
                case 1: part = Torus(); break;
                case 2: case 3: part = Octahedron(); break;
                default: part = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh(); break;
            }
            part.DiscardTriangleGroups();
            return part;
        }

        // (its tips touch planes and caps)
        static DMesh3 Octahedron()
        {
            var mesh = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisX, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ })
                mesh.AppendVertex(v);
            for (int i = 0; i < 4; ++i) {
                mesh.AppendTriangle(i, (i + 1) % 4, 4);
                mesh.AppendTriangle((i + 1) % 4, i, 5);
            }
            return mesh;
        }

        static DMesh3 Torus()
        {
            const int N = 12, M = 6;
            var mesh = new DMesh3();
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < M; ++j) {
                    double u = 2 * Math.PI * i / N, v = 2 * Math.PI * j / M, r = 1 + 0.4 * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), 0.4 * Math.Sin(v)));
                }
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < M; ++j) {
                    int a = i * M + j, b = (i + 1) % N * M + j, c = (i + 1) % N * M + (j + 1) % M, d = i * M + (j + 1) % M;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        // one to four parts, apart, touching, crossing, one in another, each facing out or in, in some a part of the mesh that is not cut (CutFaceSet): the same
        // verdict and defects as with the comparison of all pairs, and all kinds occur
        [Fact]
        public void SameVerdictAsAllPairs()
        {
            var random = new Random(3922);
            int proved = 0, bad = 0, touching = 0, provedBad = 0, provedTouching = 0;
            for (int i = 0; i < 2500; ++i) {
                var mesh = new DMesh3();
                bool grid = random.Next(2) == 0;
                for (int k = 1 + random.Next(4); k > 0; --k) {
                    DMesh3 part = Part(random);
                    double scale = grid ? 0.5 * (1 + random.Next(4)) : 0.3 + 1.5 * random.NextDouble();
                    MeshTransforms.Scale(part, scale);
                    if (!grid)
                        MeshTransforms.Rotate(part, Vector3d.Zero, new Quaterniond(new Vector3d(random.NextDouble(), random.NextDouble(), 1).Normalized, 360 * random.NextDouble()));
                    MeshTransforms.Translate(part, grid ? 0.5 * new Vector3d(random.Next(5), random.Next(5), random.Next(3))
                        : 2 * new Vector3d(random.NextDouble(), random.NextDouble(), 0.5 * random.NextDouble()));
                    if (random.Next(3) == 0)
                        part.ReverseOrientation();
                    MeshEditor.Append(mesh, part);
                }
                Vector3d normal = random.Next(2) == 0 ? Vector3d.AxisZ : new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized;
                var origin = new Vector3d(1, 1, grid ? 0.5 * random.Next(5) : random.NextDouble());
                MeshFaceSelection selected = null;
                if (random.Next(3) == 0) {
                    var components = new MeshConnectedComponents(mesh);
                    components.FindConnectedT();
                    if (components.Count > 1) {
                        selected = new MeshFaceSelection(mesh);
                        selected.Select(mesh.TriangleIndices());
                        selected.Deselect(components.Components[0].Indices);
                    }
                }
                MeshPlaneCut[] cuts = new[] { false, true }.Select(all => {
                    var cut = new MeshPlaneCut(new DMesh3(mesh), origin, normal) { CapCheckAllPairs = all, CutFaceSet = selected };
                    cut.Cut();
                    Assert.Equal(cut.FillHoles(), !cut.CapNotClean && cut.LoopFillTriangles.All(t => t != null));
                    return cut;
                }).ToArray();
                Assert.True(cuts[0].CapNotClean == cuts[1].CapNotClean && cuts[0].CutDefects == cuts[1].CutDefects,
                    i + ": " + cuts[0].CapNotClean + " " + cuts[0].CutDefects + ", all pairs " + cuts[1].CapNotClean + " " + cuts[1].CutDefects);
                Assert.True(cuts[0].Mesh.IsSameMesh(cuts[1].Mesh, true));
                bool touches = (cuts[0].CutDefects & MeshRobustRepair.Defects.SelfIntersections) != 0;
                bool used = cuts[0].CapWallPairs >= 0;
                Assert.Equal(-1, cuts[1].CapWallPairs);
                proved += used ? 1 : 0;
                bad += cuts[0].CapNotClean ? 1 : 0;
                touching += touches && !cuts[0].CapNotClean ? 1 : 0;
                provedBad += used && cuts[0].CapNotClean ? 1 : 0;
                provedTouching += used && touches && !cuts[0].CapNotClean ? 1 : 0;
            }
            string counts = "proved " + proved + ", bad " + bad + ", touching " + touching + ", proved and bad " + provedBad + ", proved and touching " + provedTouching;
            Assert.True(proved >= 500 && bad >= 200 && touching >= 20 && provedBad >= 20 && provedTouching >= 15, counts);
        }

        // caps on an oblique plane with whole-numbered corners, so that corners lie exactly on the sides of other caps; as projected into the plane they lie
        // beside them by a rounding. The touch is reported as with all pairs
        [Fact]
        public void SameVerdictAsAllPairs_CornersOnTheSidesOfOtherCaps()
        {
            var random = new Random(4);
            var up = new Vector3d(2, 3, 6);
            Vector3d[] Section()
            {
                while (true) {
                    Vector3d[] c = Enumerable.Range(0, 3).Select(_ => random.Next(7) * new Vector3d(3, -2, 0) + random.Next(7) * new Vector3d(0, 2, -1)).ToArray();
                    double turn = (c[1] - c[0]).Cross(c[2] - c[0]).Dot(up);
                    if (turn != 0)
                        return turn > 0 ? c : new[] { c[0], c[2], c[1] };
                }
            }
            int touching = 0, clean = 0, proved = 0;
            for (int i = 0; i < 1500; ++i) {
                var mesh = new DMesh3();
                for (int part = 0; part < 2; ++part) {
                    // a prism of two storeys, with corners in the plane between them
                    int[] v = Section().SelectMany(p => new[] { p - 3 * up, p, p + 3 * up }).Select(p => mesh.AppendVertex(p)).ToArray();
                    mesh.AppendTriangle(v[0], v[6], v[3]);
                    mesh.AppendTriangle(v[2], v[5], v[8]);
                    for (int k = 0; k < 3; ++k)
                        for (int storey = 0; storey < 2; ++storey) {
                            int a = v[3 * k + storey], b = v[(3 * k + 3) % 9 + storey], c = v[(3 * k + 3) % 9 + storey + 1], d = v[3 * k + storey + 1];
                            mesh.AppendTriangle(a, b, c);
                            mesh.AppendTriangle(a, c, d);
                        }
                }
                MeshPlaneCut cut = Cut(mesh, Vector3d.Zero, up.Normalized, false, out bool filled), all = Cut(mesh, Vector3d.Zero, up.Normalized, true, out bool allFilled);
                Assert.True(filled == allFilled && cut.CapNotClean == all.CapNotClean && cut.CutDefects == all.CutDefects,
                    i + ": " + cut.CapNotClean + " " + cut.CutDefects + ", all pairs " + all.CapNotClean + " " + all.CutDefects);
                touching += !cut.CapNotClean && cut.CutDefects != 0 ? 1 : 0;
                clean += !cut.CapNotClean && cut.CutDefects == 0 ? 1 : 0;
                proved += cut.CapWallPairs >= 0 ? 1 : 0;
            }
            Assert.True(touching > 50 && clean > 100 && proved > 100, "touching " + touching + ", clean " + clean + ", proved " + proved);
        }


        static bool CoversOnce(Vector2d[] at, params int[] corners)
        {
            var triangles = new List<Index3i>();
            for (int i = 0; i < corners.Length; i += 3)
                triangles.Add(new Index3i(corners[i], corners[i + 1], corners[i + 2]));
            bool result = ExactMeshCapCheck.CoversOnce(triangles, at);
            // clockwise, turned by a quarter, mirrored: the same
            var reversed = triangles.Select(t => new Index3i(t.a, t.c, t.b)).ToList();
            Assert.Equal(result, ExactMeshCapCheck.CoversOnce(reversed, at));
            Assert.Equal(result, ExactMeshCapCheck.CoversOnce(triangles, at.Select(p => new Vector2d(-p.y, p.x)).ToArray()));
            Assert.Equal(result, ExactMeshCapCheck.CoversOnce(triangles, at.Select(p => new Vector2d(-p.x, p.y)).ToArray()));
            return result;
        }

        static Vector2d[] Points(params double[] xy)
        {
            return Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();
        }

        // the eight triangles between a square and a smaller one in it
        static readonly int[] Ring = { 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7 };

        [Fact]
        public void CoversOnce_Cases()
        {
            double[] ring = { 0, 0, 9, 0, 9, 9, 0, 9, 3, 3, 6, 3, 6, 6, 3, 6 };
            Assert.True(CoversOnce(Points(0, 0, 1, 0, 1, 1, 0, 1), 0, 1, 2, 0, 2, 3));
            Assert.True(CoversOnce(Points(ring), Ring));
            // a triangle in the hole, one beside the ring, one with a corner on the line of a side
            Assert.True(CoversOnce(Points(ring.Concat(new double[] { 4, 4, 5, 4, 4, 5 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            Assert.True(CoversOnce(Points(ring.Concat(new double[] { 10, 0, 12, 0, 10, 5 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            // beside a square on its tip, at the height of its left and right corners (each side's line of sight passes two edges there)
            Assert.True(CoversOnce(Points(0, 0, 1, -1, 2, 0, 1, 1, 4, 0, 5, -1, 5, 1), 0, 1, 2, 0, 2, 3, 4, 5, 6));
            // inside another one, where the line of sight passes a corner of the outer one at its own height
            Assert.False(CoversOnce(Points(-10, 0, 20, -10, 20, 10, 1, 0, 2, 0, 1, 1), 0, 1, 2, 3, 4, 5));
            // a triangle on the ring, over the ring's inner outline, around all of it
            Assert.False(CoversOnce(Points(ring.Concat(new double[] { 1, 1, 2, 1, 1, 2 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            Assert.False(CoversOnce(Points(ring.Concat(new double[] { 4, 1, 5, 1, 4, 5 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            Assert.False(CoversOnce(Points(ring.Concat(new double[] { -50, -50, 90, -50, 0, 90 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            // a corner on a side, at the place of another corner, on the inner outline
            Assert.False(CoversOnce(Points(ring.Concat(new double[] { 9, 4, 12, 3, 12, 5 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            Assert.False(CoversOnce(Points(ring.Concat(new double[] { 9, 9, 12, 9, 12, 12 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            Assert.False(CoversOnce(Points(ring.Concat(new double[] { 3, 4, 5, 4, 5, 5 }).ToArray()), Ring.Concat(new[] { 8, 9, 10 }).ToArray()));
            // twice the same, by the same corners and by others; a triangle that turns the other way, and one without area
            Assert.False(CoversOnce(Points(0, 0, 1, 0, 0, 1), 0, 1, 2, 0, 1, 2));
            Assert.False(CoversOnce(Points(0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1), 0, 1, 2, 3, 4, 5));
            Assert.False(CoversOnce(Points(0, 0, 1, 0, 0, 1, 1, 1), 0, 1, 2, 1, 2, 3));
            Assert.False(CoversOnce(Points(0, 0, 1, 0, 2, 0, 0, 1), 0, 1, 2, 0, 2, 3));
            // over the side of a triangle, at the height of its tip
            Assert.True(CoversOnce(Points(-4, -4, 4, -4, 0, 0, 2, 0, 6, 1, 3, 3), 0, 1, 2, 3, 4, 5));
            // over a side that starts left of its first corner and ends right of it
            Assert.False(CoversOnce(Points(-10, 0, 0, -10, 10, 0, 0, 10, 5, -4, 5.5, -4, 5, -3.5), 0, 1, 2, 0, 2, 3, 4, 5, 6));
            // folded over their common edge
            Assert.False(CoversOnce(Points(0, 0, 4, 0, 0, 4, 1, 1), 0, 1, 2, 1, 0, 3));
            // around a corner and on over the first triangle: twice around
            Vector2d[] around = Enumerable.Range(0, 10).Select(i => new Vector2d(Math.Cos(0.7 * i * Math.PI), Math.Sin(0.7 * i * Math.PI))).Concat(new[] { Vector2d.Zero }).ToArray();
            Assert.False(CoversOnce(around, Enumerable.Range(0, 10).SelectMany(i => new[] { 10, i, (i + 1) % 10 }).ToArray()));
            Assert.False(CoversOnce(around, Enumerable.Range(0, 5).SelectMany(i => new[] { 10, i, i + 1 }).ToArray()));
            Assert.True(CoversOnce(around, Enumerable.Range(0, 2).SelectMany(i => new[] { 10, i, i + 1 }).ToArray()));
        }

        // many loops in a row, along x or y or turned, and in a frame around all of them: no loop is compared with all before it
        [Fact]
        public void CoversOnce_ManyLoopsInARow()
        {
            const int N = 5000;
            foreach (bool framed in new[] { false, true })
                foreach (Vector2d step in new[] { new Vector2d(2, 0), new Vector2d(0, 2), new Vector2d(2, 1) }) {
                    var at = new List<Vector2d>();
                    var corners = new List<int>();
                    for (int i = 0; i < N; ++i) {
                        corners.AddRange(new[] { 0, 1, 2, 0, 2, 3 }.Select(k => at.Count + k));
                        foreach (Vector2d c in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) })
                            at.Add(i * step + c);
                    }
                    if (framed) {
                        corners.AddRange(Ring.Select(k => at.Count + k));
                        double far = 3 * N;
                        at.AddRange(new[] { new Vector2d(-2, -2), new Vector2d(far, -2), new Vector2d(far, far), new Vector2d(-2, far),
                            new Vector2d(-1, -1), new Vector2d(far - 1, -1), new Vector2d(far - 1, far - 1), new Vector2d(-1, far - 1) });
                    }
                    var triangles = Enumerable.Range(0, corners.Count / 3).Select(k => new Index3i(corners[3 * k], corners[3 * k + 1], corners[3 * k + 2])).ToList();
                    Assert.True(ExactMeshCapCheck.CoversOnce(triangles, at.ToArray()));
                    Assert.InRange(ExactMeshCapCheck.LastEdgePairs, 1, 8 * N);
                    // one more in the last square
                    triangles.Add(new Index3i(at.Count, at.Count + 1, at.Count + 2));
                    Vector2d last = (N - 1) * step;
                    at.AddRange(new[] { last + new Vector2d(0.25, 0.25), last + new Vector2d(0.75, 0.25), last + new Vector2d(0.25, 0.5) });
                    Assert.False(ExactMeshCapCheck.CoversOnce(triangles, at.ToArray()));
                }
        }

        // loops with long sides at an angle, whose boxes all overlap: given up after a number of pairs in proportion to the edges
        [Fact]
        public void CoversOnce_ManyLongObliqueSides_GivesUpEarly()
        {
            const int N = 2000;
            foreach (bool nested in new[] { false, true }) {
                var at = new List<Vector2d>();
                var triangles = new List<Index3i>();
                for (int i = 0; i < N; ++i) {
                    int v = at.Count;
                    // (nested: every other square on its tip is a hole's outline, joined to the one around it)
                    at.AddRange(nested ? Points(-i - 1, 0, 0, -i - 1, i + 1, 0, 0, i + 1) : Points(2 * i, 0, 2 * i + 1, 0, 2 * i + 1 + 2 * N, 2 * N, 2 * i + 2 * N, 2 * N));
                    if (!nested) {
                        triangles.Add(new Index3i(v, v + 1, v + 2));
                        triangles.Add(new Index3i(v, v + 2, v + 3));
                    } else if (i % 2 == 1)
                        for (int k = 0; k < 4; ++k) {
                            int a = v + k, b = v + (k + 1) % 4;
                            triangles.Add(new Index3i(a, b, b - 4));
                            triangles.Add(new Index3i(a, b - 4, a - 4));
                        }
                }
                Assert.False(ExactMeshCapCheck.CoversOnce(triangles, at.ToArray()));
                Assert.InRange(ExactMeshCapCheck.LastEdgePairs, 1, 2 * ExactMeshCapCheck.Limit(4 * N));
            }
        }

        // random triangles on a small grid (many corners in line, on edges and at the same place): never "covers once" where two triangles meet beyond what they
        // share by id, and nearly always where they do not
        [Fact]
        public void CoversOnce_AgainstAllPairs()
        {
            var random = new Random(1);
            int yes = 0, missed = 0, no = 0;
            for (int i = 0; i < 60000; ++i) {
                int size = 3 + random.Next(4), count = 1 + random.Next(6);
                Vector2d[] at = Enumerable.Range(0, 4 + random.Next(6)).Select(_ => new Vector2d(random.Next(size), random.Next(size))).ToArray();
                var triangles = new List<Index3i>();
                for (int tries = 0; triangles.Count < count && tries < 40; ++tries) {
                    var t = new Index3i(random.Next(at.Length), random.Next(at.Length), random.Next(at.Length));
                    int turn = ExactPredicates.Orient2d(at[t.a], at[t.b], at[t.c]);
                    if (turn == 0)
                        continue;
                    t = turn > 0 ? t : new Index3i(t.a, t.c, t.b);
                    // (mostly triangles that fit to the ones before)
                    if (random.Next(12) == 0 || triangles.All(u => !Meet(t, u, at)))
                        triangles.Add(t);
                }
                bool meet = false;
                for (int a = 0; a < triangles.Count; ++a)
                    for (int b = 0; b < a; ++b)
                        meet = meet || Meet(triangles[a], triangles[b], at);
                bool once = ExactMeshCapCheck.CoversOnce(triangles, at);
                Assert.False(once && meet, i + ": " + string.Join(" ", triangles) + " at " + string.Join(" ", at));
                yes += once ? 1 : 0;
                no += meet ? 1 : 0;
                missed += !once && !meet ? 1 : 0;
            }
            // (missed: a corner where two parts meet, which the proof leaves out)
            Assert.True(yes > 10000 && no > 5000 && missed < yes, yes + " " + no + " " + missed);
        }

        static bool Meet(Index3i a, Index3i b, Vector2d[] at)
        {
            var A = new Triangle3d(Lift(at[a.a]), Lift(at[a.b]), Lift(at[a.c]));
            var B = new Triangle3d(Lift(at[b.a]), Lift(at[b.b]), Lift(at[b.c]));
            return ExactTriangleIntersection.IntersectsBeyondShared(a, ref A, b, ref B);
        }

        static Vector3d Lift(Vector2d p) => new Vector3d(p.x, p.y, 0);

        // every triangle that meets a cap triangle is found, for frames across the axes and turned ones, for triangles that only touch, that lie nearly in the
        // plane, that reach far over it, and near and far from the origin; and most of the others are not
        [Fact]
        public void Walls_FindEveryTriangleThatMeetsTheCap()
        {
            var random = new Random(2);
            int met = 0, found = 0, tested = 0;
            for (int i = 0; i < 1500; ++i) {
                bool grid = i % 2 == 0;
                double far = i % 3 == 0 ? 0 : i % 3 == 1 ? 4096 : 5e6, reach = Math.Pow(10, random.Next(-1, 4));
                var shift = new Vector3d(Math.Round(far * random.NextDouble()), Math.Round(far * random.NextDouble()), Math.Round(far * random.NextDouble()));
                Matrix3d turn = grid ? Matrix3d.Identity : Matrix3d.AxisAngleD(new Vector3d(random.NextDouble(), 1, random.NextDouble()).Normalized, 360 * random.NextDouble());
                Vector3d Point(double height)
                {
                    double x = grid ? random.Next(5) : 4 * random.NextDouble(), y = grid ? random.Next(5) : 4 * random.NextDouble();
                    return turn * new Vector3d(x, y, height) + shift;
                }
                var frame = new Matrix3d(turn * Vector3d.AxisX, turn * Vector3d.AxisY, turn * Vector3d.AxisZ, true);
                Triangle3d[] caps = Enumerable.Range(0, 4).Select(_ => new Triangle3d(Point(0), Point(0), Point(0))).ToArray();
                double Height() => random.Next(4) == 0 ? 0 : random.Next(4) == 0 ? 1e-9 * random.NextDouble() : reach * (random.NextDouble() - 0.7);
                Triangle3d[] others = Enumerable.Range(0, 40).Select(_ => new Triangle3d(Point(Height()), Point(Height()), Point(Height()))).ToArray();
                var walls = new ExactMeshCapCheck.Walls(frame, caps);
                for (int k = 0; k < others.Length; ++k)
                    walls.Add(k, others[k].V0, others[k].V1, others[k].V2);
                for (int c = 0; c < caps.Length; ++c) {
                    Triangle3d cap = caps[c];
                    var hits = new List<int>();
                    walls.Near(cap.V0, cap.V1, cap.V2, hits);
                    Assert.Equal(hits.Count, hits.Distinct().Count());
                    for (int k = 0; k < others.Length; ++k) {
                        Triangle3d other = others[k];
                        if (ExactTriangleIntersection.IsDegenerate(ref other) || ExactTriangleIntersection.IsDegenerate(ref cap))
                            continue;
                        bool meets = ExactTriangleIntersection.Intersects(ref cap, ref other);
                        Assert.True(!meets || hits.Contains(k), i + " " + k);
                        met += meets ? 1 : 0;
                        found += hits.Contains(k) ? 1 : 0;
                        ++tested;
                    }
                }
            }
            Assert.True(met > 20000 && found < met + (tested - met) / 3, met + " met, " + found + " found, of " + tested);
        }

        // corners known only by wide boxes: a box around a point of any triangle with its corners in them is not apart, and many others are
        [Fact]
        public void Walls_AxesHoldForAllCornersInTheBoxes()
        {
            var random = new Random(3);
            Vector3d Point(double size) => size * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            Vector3d In(AxisAlignedBox3d b) => b.Min + new Vector3d(random.Next(3) * 0.5 * b.Width, random.Next(3) * 0.5 * b.Height, random.Next(3) * 0.5 * b.Depth);
            var axes = new double[TriangleSeparatingAxes.Stride];
            int apart = 0;
            for (int i = 0; i < 2000; ++i) {
                AxisAlignedBox3d[] corners = Enumerable.Range(0, 3).Select(_ => new AxisAlignedBox3d(Point(4), 0.5 * random.NextDouble())).ToArray();
                ExactMeshCapCheck.Walls.axes_of(ref corners[0], ref corners[1], ref corners[2], axes);
                for (int k = 0; k < 20; ++k) {
                    double u = random.NextDouble(), v = random.Next(2) * (1 - u);
                    Vector3d p = In(corners[0]) * (1 - u - v) + In(corners[1]) * u + In(corners[2]) * v;
                    var box = new AxisAlignedBox3d(p, 1e-9);
                    Assert.False(TriangleSeparatingAxes.BoxApart(axes, 0, box.Min.x, box.Min.y, box.Min.z, box.Max.x, box.Max.y, box.Max.z));
                    p = Point(4);
                    apart += TriangleSeparatingAxes.BoxApart(axes, 0, p.x, p.y, p.z, p.x, p.y, p.z) ? 1 : 0;
                }
            }
            Assert.True(apart > 10000, "" + apart);
        }

        // a corner beyond the range of doubles in the frame: found, not lost
        [Fact]
        public void Walls_WithoutFiniteBoxes_AreFound()
        {
            var caps = new[] { new Triangle3d(new Vector3d(-1, -1, 0), new Vector3d(2, -1, 0), new Vector3d(0, 2, 0)) };
            var walls = new ExactMeshCapCheck.Walls(Matrix3d.Identity, caps);
            walls.Add(7, new Vector3d(0, 0, -1.7e308), new Vector3d(1, 0, 1.7e308), new Vector3d(0, 1, 1.7e308));
            walls.Add(8, new Vector3d(0, 0, 5), new Vector3d(1, 0, 6), new Vector3d(0, 1, 7));
            var hits = new List<int>();
            walls.Near(caps[0].V0, caps[0].V1, caps[0].V2, hits);
            Assert.Equal(new[] { 7 }, hits);
        }

        // the heights of a cap's corners in the frame are known only up to their rounding: a wall that touches the cap from below is found
        [Fact]
        public void Walls_ATouchAtTheRoundingOfTheHeights_IsFound()
        {
            Vector3d normal = new Vector3d(1, 0, -1).Normalized;
            var frame = new Matrix3d(new Vector3d(1, 0, 1).Normalized, Vector3d.AxisY, normal, true);
            var cap = new Triangle3d(new Vector3d(-1000, -1000, -1000), new Vector3d(1000, -1000, 1000), new Vector3d(0, 1000, 0));
            foreach (int side in new[] { 1, -1 }) {
                var walls = new ExactMeshCapCheck.Walls(frame, new[] { cap });
                walls.Add(3, Vector3d.Zero, side * new Vector3d(1, 0, -1), side * new Vector3d(1, 1, -1));
                var hits = new List<int>();
                walls.Near(cap.V0, cap.V1, cap.V2, hits);
                Assert.Equal(new[] { 3 }, hits);
            }
        }

        // caps at clearly different heights, every corner in turn the highest or the lowest: a wall at that corner is found
        [Fact]
        public void Walls_TheRangeHoldsEveryCornerOfEveryCap()
        {
            for (int c = 0; c < 2; ++c)
                for (int j = 0; j < 3; ++j)
                    foreach (int side in new[] { 1, -1 }) {
                        var caps = new[] { new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0)), new Triangle3d(new Vector3d(9, 0, 0), new Vector3d(13, 0, 0), new Vector3d(9, 4, 0)) };
                        caps[c][j] += 5 * side * Vector3d.AxisZ;
                        Vector3d tip = caps[c][j];
                        var walls = new ExactMeshCapCheck.Walls(Matrix3d.Identity, caps);
                        walls.Add(6, tip, tip + new Vector3d(1, 0, side), tip + new Vector3d(0, 1, side));
                        var hits = new List<int>();
                        walls.Near(caps[c].V0, caps[c].V1, caps[c].V2, hits);
                        Assert.Equal(new[] { 6 }, hits);
                    }
        }

        // corners known only by wide boxes (whole numbers, so that the points are exact): the box holds every point in the range of heights of every triangle with
        // its corners in them, and is no larger than needed for boxes of one point
        [Fact]
        public void Walls_TheBoxHoldsThePartInTheRange()
        {
            var random = new Random(6);
            Vector3d Whole(int size) => new Vector3d(random.Next(-size, size + 1), random.Next(-size, size + 1), random.Next(-size, size + 1));
            int inside = 0, small = 0;
            for (int i = 0; i < 4000; ++i) {
                int wide = i % 2 == 0 ? 0 : 1 + random.Next(6), bottom = random.Next(-8, 6), top = bottom + random.Next(4);
                AxisAlignedBox3d[] corners = Enumerable.Range(0, 3).Select(_ => { Vector3d m = Whole(16); return new AxisAlignedBox3d(m - wide * Vector3d.One, m + wide * Vector3d.One); }).ToArray();
                bool any = ExactMeshCapCheck.Walls.in_range(corners[0], corners[1], corners[2], bottom, top, out AxisAlignedBox3d box);
                var part = AxisAlignedBox3d.Empty;
                for (int k = 0; k < 40; ++k) {
                    Vector3d[] c = corners.Select(b => b.Center + wide * new Vector3d(random.Next(-1, 2), random.Next(-1, 2), random.Next(-1, 2))).ToArray();
                    for (int u = 0; u <= 16; ++u)
                        for (int v = 0; u + v <= 16; ++v) {
                            Vector3d p = (u * c[0] + v * c[1] + (16 - u - v) * c[2]) / 16;
                            if (p.z < bottom || p.z > top)
                                continue;
                            Assert.True(any && box.Contains(p), i + ": " + p);
                            part.Contain(p);
                            ++inside;
                        }
                    if (wide == 0)
                        break;
                }
                small += wide == 0 && any && box.MaxDim < 0.5 * Math.Max(corners[0].Center.Distance(corners[1].Center), corners[0].Center.Distance(corners[2].Center)) ? 1 : 0;
            }
            Assert.True(inside > 100000 && small > 200, inside + " " + small);
        }
    }
}
