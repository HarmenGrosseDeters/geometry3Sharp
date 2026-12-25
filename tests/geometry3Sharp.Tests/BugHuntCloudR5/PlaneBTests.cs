using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.PlaneB
{
    public class PlaneBTests
    {
        static Vector3d AreaVector(Vector3d a, Vector3d b, Vector3d c)
        {
            return (b - a).Cross(c - a) * 0.5;
        }

        // "Set values to negative to mirror on that axis": (1,-3) maps (x,y) to (x,0,-y)
        [Fact]
        public void IndicesMap_NegativeValue_MirrorsThatAxis()
        {
            TrivialRectGenerator[] gens = {
                new TrivialRectGenerator(), new GriddedRectGenerator() { EdgeVertices = 3 }
            };
            foreach (TrivialRectGenerator gen in gens) {
                gen.Width = 4;
                gen.Height = 2;
                gen.IndicesMap = new Index2i(1, -3);
                gen.Generate();
                // vertex 0 is the 2D corner (-2,-1) in both classes
                Assert.Equal(-2.0, gen.vertices[0].x);
                Assert.Equal(0.0, gen.vertices[0].y);
                Assert.Equal(1.0, gen.vertices[0].z);
            }
        }

        // Two rects appended to one SimpleMesh: areas 1x1 and 3x1, so 4 in total
        [Fact]
        public void MakeMesh_SimpleMesh_AppendsToMeshWithContent()
        {
            var m = new SimpleMesh();
            new TrivialRectGenerator() { Width = 1, Height = 1 }.Generate().MakeMesh(m);
            new TrivialRectGenerator() { Width = 3, Height = 1 }.Generate().MakeMesh(m);

            Assert.Equal(8, m.VertexCount);
            Assert.Equal(4, m.TriangleCount);
            double area = 0;
            for (int t = 0; t < m.TriangleCount; ++t) {
                Index3i tri = m.GetTriangle(t);
                area += AreaVector(m.GetVertex(tri.a), m.GetVertex(tri.b), m.GetVertex(tri.c)).Length;
            }
            Assert.True(Math.Abs(area - 4) < 1e-9, "area " + area + ", expected 4");
        }

        // The box has one group per face, 0..5, with 2 triangles each for EdgeVertices = 2
        [Fact]
        public void MakeSimpleMesh_KeepsTriangleGroups()
        {
            SimpleMesh m = new GridBox3Generator() { EdgeVertices = 2 }.Generate().MakeSimpleMesh();
            Assert.Equal(12, m.TriangleCount);
            Assert.True(m.HasTriangleGroups);
            int[] count = new int[6];
            for (int t = 0; t < m.TriangleCount; ++t)
                count[m.GetTriangleGroup(t)]++;
            Assert.Equal(new int[] { 2, 2, 2, 2, 2, 2 }, count);
        }

        // Default radius 0.1 in a rect of height 0.1: a flat sheet inside 1 x 0.1 has at most area 0.1.
        // A refusal (exception) is accepted too.
        [Fact]
        public void RoundRect_RadiusAboveHalfHeight_IsNotFolded()
        {
            var gen = new RoundRectGenerator() { Height = 0.1f };
            if (Record.Exception(() => { gen.Generate(); }) != null)
                return;

            double area = 0;
            int down = 0;
            for (int t = 0; t < gen.triangles.Count; ++t) {
                Index3i tri = gen.triangles[t];
                Vector3d a = AreaVector(gen.vertices[tri.a], gen.vertices[tri.b], gen.vertices[tri.c]);
                area += a.Length;
                if (a.y < -1e-6)
                    down++;
            }
            Assert.True(down == 0 && area < 0.1001,
                down + " triangles face down, area " + area + " in a rect of area 0.1");
        }

        // A rect collapsed to a segment: the UVs stay finite, as those of TrivialRectGenerator do
        [Fact]
        public void RoundRect_ZeroWidth_HasFiniteUVs()
        {
            var gen = new RoundRectGenerator() { Width = 0, Height = 1, Radius = 0 };
            gen.Generate();
            for (int k = 0; k < gen.uv.Count; ++k) {
                Vector2f uv = gen.uv[k];
                Assert.False(float.IsNaN(uv.x) || float.IsInfinity(uv.x), "uv.x of vertex " + k + " is " + uv.x);
                Assert.False(float.IsNaN(uv.y) || float.IsInfinity(uv.y), "uv.y of vertex " + k + " is " + uv.y);
            }
        }

        // The (x,y,0) rect with Normal +z: its triangles should face +z as well
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void IndicesMapXY_TrianglesFaceAlongNormal()
        {
            var gen = new TrivialRectGenerator() {
                Width = 4, Height = 2, IndicesMap = new Index2i(1, 2), Normal = Vector3f.AxisZ
            };
            gen.Generate();
            for (int t = 0; t < gen.triangles.Count; ++t) {
                Index3i tri = gen.triangles[t];
                Vector3d a = AreaVector(gen.vertices[tri.a], gen.vertices[tri.b], gen.vertices[tri.c]);
                Assert.True(a.z > 0, "area vector of triangle " + t + " has z = " + a.z + ", vertex normal is +z");
            }
        }
    }
}
