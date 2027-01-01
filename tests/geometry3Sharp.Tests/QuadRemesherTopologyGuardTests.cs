using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit tests for the internal topology guard helpers added in #2535:
    /// QuadRemesher.UsedEulerCharacteristic, QuadRemesher.ConnectedComponentCount, and QuadRemesher.TopologyRefusal.
    /// </summary>
    public class QuadRemesherTopologyGuardTests
    {
        static DMesh3 Sphere(double radius, Vector3d center, int n = 2)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n * 4 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Torus(double majorR, double minorR, int major, int minor, Vector3d center)
        {
            var m = new DMesh3();
            var id = new int[major, minor];
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    double u = 2 * Math.PI * i / major, v = 2 * Math.PI * j / minor;
                    id[i, j] = m.AppendVertex(center + new Vector3d(
                        (majorR + minorR * Math.Cos(v)) * Math.Cos(u),
                        (majorR + minorR * Math.Cos(v)) * Math.Sin(u),
                        minorR * Math.Sin(v)));
                }
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    int i2 = (i + 1) % major, j2 = (j + 1) % minor;
                    m.AppendTriangle(id[i, j], id[i2, j], id[i, j2]);
                    m.AppendTriangle(id[i2, j], id[i2, j2], id[i, j2]);
                }
            return m;
        }

        static DMesh3 BoxMesh(Vector3d min, Vector3d max, int n)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                EdgeVertices = n
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 GenusTwoBox()
        {
            DMesh3 outer = BoxMesh(new Vector3d(0, 0, 0), new Vector3d(3, 1, 1), 6);
            DMesh3 hole1 = BoxMesh(new Vector3d(0.4, 0.3, -0.5), new Vector3d(1.2, 0.7, 1.5), 4);
            DMesh3 hole2 = BoxMesh(new Vector3d(1.8, 0.3, -0.5), new Vector3d(2.6, 0.7, 1.5), 4);
            var b1 = new ExactMeshBoolean(outer, hole1, ExactMeshBoolean.Operations.Difference);
            Assert.True(b1.Compute());
            var b2 = new ExactMeshBoolean(b1.Result, hole2, ExactMeshBoolean.Operations.Difference);
            Assert.True(b2.Compute());
            DMesh3 m = b2.Result;
            Assert.True(m.IsClosed());
            Assert.Equal(1, QuadRemesher.ConnectedComponentCount(m));
            Assert.Equal(-2, QuadRemesher.UsedEulerCharacteristic(m));
            return m;
        }

        static DPolyMesh ToPolyMesh(DMesh3 m)
        {
            var p = new DPolyMesh();
            var vmap = new Dictionary<int, int>();
            foreach (int v in m.VertexIndices())
                vmap[v] = p.AppendVertex(m.GetVertex(v));
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                p.AppendTriangle(vmap[tv.a], vmap[tv.b], vmap[tv.c]);
            }
            return p;
        }

        [Fact]
        public void TopologyRefusal_AcceptsMatching_AndRefusesWrongEulerOrComponents()
        {
            DMesh3 sphere = Sphere(1.0, Vector3d.Zero);
            DMesh3 torus = Torus(1.0, 0.3, 20, 10, Vector3d.Zero);
            DMesh3 genus2 = GenusTwoBox();

            Assert.Null(QuadRemesher.TopologyRefusal(ToPolyMesh(sphere), sphere));
            Assert.Null(QuadRemesher.TopologyRefusal(ToPolyMesh(torus), torus));
            Assert.Null(QuadRemesher.TopologyRefusal(ToPolyMesh(genus2), genus2));

            // Null / empty result
            Assert.Equal("no result", QuadRemesher.TopologyRefusal(null, sphere));
            Assert.Equal("no result", QuadRemesher.TopologyRefusal(new DPolyMesh(), sphere));

            // Wrong genus with same component count: both higher (chi 2 vs -2, mirrors 79241) and lower (added handle: chi 0 vs 2, chi -2 vs 0 — kills D2)
            string wrongGenus = QuadRemesher.TopologyRefusal(ToPolyMesh(sphere), genus2);
            Assert.NotNull(wrongGenus);
            Assert.StartsWith("Euler characteristic 2 instead of -2", wrongGenus);

            string lowerEuler1 = QuadRemesher.TopologyRefusal(ToPolyMesh(torus), sphere);
            Assert.NotNull(lowerEuler1);
            Assert.StartsWith("Euler characteristic 0 instead of 2", lowerEuler1);

            string lowerEuler2 = QuadRemesher.TopologyRefusal(ToPolyMesh(genus2), torus);
            Assert.NotNull(lowerEuler2);
            Assert.StartsWith("Euler characteristic -2 instead of 0", lowerEuler2);

            // Split component with cancelling Euler sum (output = sphere + genus-2 => chi = 0, C = 2 vs torus chi = 0, C = 1)
            DMesh3 splitMesh = new DMesh3(genus2);
            MeshEditor.Append(splitMesh, Sphere(0.5, new Vector3d(10, 0, 0)));
            DPolyMesh splitPoly = ToPolyMesh(splitMesh);
            Assert.Equal(0, PolyMeshMetrics.Compute(splitPoly).EulerCharacteristic);
            Assert.Equal(2, QuadRemesher.ConnectedComponentCount(splitPoly));
            Assert.Contains("2 connected components instead of 1", QuadRemesher.TopologyRefusal(splitPoly, torus));

            // Dropped component with cancelling Euler sum: [0, 2] -> [2] (mirrors 84623) and [0, 0] -> [0] (mirrors 96776)
            DMesh3 spherePlusTorus = new DMesh3(sphere);
            MeshEditor.Append(spherePlusTorus, Torus(0.5, 0.15, 16, 8, new Vector3d(5, 0, 0)));
            Assert.Contains("1 connected components instead of 2", QuadRemesher.TopologyRefusal(ToPolyMesh(sphere), spherePlusTorus));

            DMesh3 twoTori = new DMesh3(torus);
            MeshEditor.Append(twoTori, Torus(1.0, 0.3, 20, 10, new Vector3d(5, 0, 0)));
            Assert.Contains("1 connected components instead of 2", QuadRemesher.TopologyRefusal(ToPolyMesh(torus), twoTori));
        }

        [Fact]
        public void TopologyRefusal_IgnoresIsolatedInputVertices()
        {
            DMesh3 sphere = Sphere(1.0, Vector3d.Zero);
            sphere.AppendVertex(new Vector3d(99, 99, 99));
            sphere.AppendVertex(new Vector3d(-99, -99, -99));
            Assert.Equal(2, QuadRemesher.UsedEulerCharacteristic(sphere));
            Assert.Null(QuadRemesher.TopologyRefusal(ToPolyMesh(Sphere(1.0, Vector3d.Zero)), sphere));
        }

        [Fact]
        public void ConnectedComponentCount_EdgeCases_PinchVertex_AndNonManifoldEdge()
        {
            // Null and empty
            Assert.Equal(0, QuadRemesher.ConnectedComponentCount((DPolyMesh)null));
            Assert.Equal(0, QuadRemesher.ConnectedComponentCount(new DPolyMesh()));

            // Degenerate / invalid faces (<3 verts, duplicate vertex id, out-of-range vertex id) are skipped
            var bad = new DPolyMesh();
            bad.AppendVertex(0, 0, 0); bad.AppendVertex(1, 0, 0); bad.AppendVertex(0, 1, 0);
            bad.AppendFace(new[] { 0, 1 }, 0);          // < 3 vertices
            bad.AppendFace(new[] { 0, 1, 1 }, 0);       // duplicate vertex
            bad.AppendFace(new[] { 0, 1, 99 }, 0);      // out-of-range vertex
            Assert.Equal(0, QuadRemesher.ConnectedComponentCount(bad));
            bad.AppendTriangle(0, 1, 2);
            Assert.Equal(1, QuadRemesher.ConnectedComponentCount(bad));

            // Pinch / bowtie vertex: two tetrahedra sharing only vertex 0 must be 2 edge-connected components (kills vertex-connectivity mutants)
            var pinch = new DPolyMesh();
            pinch.AppendVertex(0, 0, 0);                // shared vertex 0
            pinch.AppendVertex(1, 0, 0); pinch.AppendVertex(0, 1, 0); pinch.AppendVertex(0, 0, 1);
            pinch.AppendVertex(-1, 0, 0); pinch.AppendVertex(0, -1, 0); pinch.AppendVertex(0, 0, -1);
            pinch.AppendTriangle(0, 2, 1); pinch.AppendTriangle(0, 1, 3); pinch.AppendTriangle(0, 3, 2); pinch.AppendTriangle(1, 2, 3);
            pinch.AppendTriangle(0, 4, 5); pinch.AppendTriangle(0, 6, 4); pinch.AppendTriangle(0, 5, 6); pinch.AppendTriangle(4, 6, 5);
            Assert.Equal(2, QuadRemesher.ConnectedComponentCount(pinch));

            // Non-manifold edge shared by k = 2000 triangles: must be 1 component and complete in linear time (kills O(k^2) scan)
            const int k = 2000;
            var book = new DPolyMesh();
            book.AppendVertex(0, 0, 0);
            book.AppendVertex(0, 0, 1);
            for (int i = 0; i < k; ++i) {
                double a = 2 * Math.PI * i / k;
                int vi = book.AppendVertex(Math.Cos(a), Math.Sin(a), 0.5);
                book.AppendTriangle(0, 1, vi);
            }
            Assert.Equal(1, QuadRemesher.ConnectedComponentCount(book));
        }

        [Fact]
        public void RetryFinerScales_RejectsWrongTopologyFinerRun()
        {
            // Torus refused at default scale, closes at a finer scale; probe substitutes a wrong-genus closed cube before TryFinerRun judges it (kills mutant G4).
            DMesh3 torus = Torus(1.0, 0.3, 32, 8, Vector3d.Zero);
            double edge = 0.2 * torus.GetBounds().DiagonalLength;
            Assert.Equal(QuadRemeshStatus.NoFaces, new QuadRemesher(new DMesh3(torus)) { TargetEdgeLength = edge, RetryNotClean = false }.Compute());

            var wrongCube = new DPolyMesh();
            for (int i = 0; i < 8; ++i) wrongCube.AppendVertex(i & 1, (i >> 1) & 1, (i >> 2) & 1);
            foreach (int[] f in new[] { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } })
                wrongCube.AppendFace(f, 0);

            int probed = 0;
            var q = new QuadRemesher(new DMesh3(torus)) {
                TargetEdgeLength = edge,
                RetryFinerScales = true,
                RetryNotClean = false,
                FinerRunProbe = (second, _) => {
                    if (second.Status == QuadRemeshStatus.Success) {
                        ++probed;
                        second.Result = wrongCube;
                    }
                }
            };
            Assert.Equal(QuadRemeshStatus.NoFaces, q.Compute());
            Assert.True(probed > 0, "FinerRunProbe must observe a successful finer run");
            Assert.Equal(1.0, q.FinerScale);
            Assert.False(ReferenceEquals(q.Result, wrongCube), "TryFinerRun must reject the wrong-topology result instead of adopting it");
        }
    }
}
