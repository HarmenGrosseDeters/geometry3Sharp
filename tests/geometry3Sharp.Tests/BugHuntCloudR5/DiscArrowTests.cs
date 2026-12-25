using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.DiscArrow
{
    public class DiscArrowTests
    {
        static bool Finite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }

        // number of vertices with a coordinate that is NaN or infinite
        static int BadVertices(MeshGenerator g)
        {
            int bad = 0;
            for (int i = 0; i < g.vertices.Count; ++i) {
                Vector3d v = g.vertices[i];
                if (!Finite(v.x) || !Finite(v.y) || !Finite(v.z))
                    bad++;
            }
            return bad;
        }

        // y component of (b-a) x (c-a), twice the signed area of a triangle in the plane y = 0 seen from +Y
        static double UpArea2(MeshGenerator g, int t)
        {
            Index3i tri = g.triangles[t];
            Vector3d a = g.vertices[tri.a], b = g.vertices[tri.b], c = g.vertices[tri.c];
            double ux = b.x - a.x, uz = b.z - a.z, vx = c.x - a.x, vz = c.z - a.z;
            return uz * vx - ux * vz;
        }

        // all normals of the discs are +Y, so no triangle may face down, and a disc covers its area once
        static void CheckDisc(string name, MeshGenerator g, double maxArea, List<string> problems)
        {
            int down = 0;
            double area = 0;
            for (int t = 0; t < g.triangles.Count; ++t) {
                double a2 = UpArea2(g, t);
                if (a2 < -1e-6)
                    down++;
                area += 0.5 * Math.Abs(a2);
            }
            if (down > 0)
                problems.Add(name + ": " + down + " triangles face down, against their +Y normals");
            if (area > maxArea * (1 + 1e-6))
                problems.Add(name + ": area " + area + ", the whole disc has at most " + maxArea);
        }

        // The arrow inherits NoSharedVertices and Capped, but Generate() overwrites both with true.
        [Fact]
        public void Arrow_InheritedOptionsAreHonoured()
        {
            var problems = new List<string>();

            // 4 sections of 16 shared vertices and 2 cap centres: 66 vertices, closed
            var shared = new Radial3DArrowGenerator() { Slices = 16, NoSharedVertices = false };
            DMesh3 m = shared.Generate().MakeDMesh();
            if (m.VertexCount != 4 * 16 + 2)
                problems.Add("NoSharedVertices = false: " + m.VertexCount + " vertices, expected 66");
            if (m.IsClosed() == false)
                problems.Add("NoSharedVertices = false: the mesh is not closed");

            // 3 spans of 16 quads: 96 triangles, no cap centres
            var open = new Radial3DArrowGenerator() { Slices = 16, Capped = false };
            open.Generate();
            if (open.triangles.Count != 3 * 2 * 16)
                problems.Add("Capped = false: " + open.triangles.Count + " triangles, expected 96");
            if (open.startCapCenterIndex != -1)
                problems.Add("Capped = false: startCapCenterIndex " + open.startCapCenterIndex + ", expected -1");

            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // 0 to 450 degrees: the slices run 1.21 times around, then the closing triangle goes back from 75.9 degrees to 0.
        // Refusing the range is fine as well.
        [Fact]
        public void Discs_RangeAbove360_DoesNotFoldBack()
        {
            var problems = new List<string>();
            try {
                CheckDisc("disc", new TrivialDiscGenerator() { EndAngleDeg = 450 }.Generate(), Math.PI, problems);
            } catch (ArgumentException) { }
            try {
                CheckDisc("punctured disc", new PuncturedDiscGenerator() { EndAngleDeg = 450 }.Generate(), 0.75 * Math.PI, problems);
            } catch (ArgumentException) { }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // One slice of a partial disc: the step is range / 0 and the angle of slice 0 is 0 * infinity.
        // Slice 0 is at StartAngleDeg = 0, ie at (1, 0, 0). Refusing one slice is fine as well.
        [Fact]
        public void PartialDiscs_OneSlice_FiniteVertices()
        {
            var problems = new List<string>();
            try {
                int bad = BadVertices(new TrivialDiscGenerator() { EndAngleDeg = 90, Slices = 1 }.Generate());
                if (bad > 0)
                    problems.Add("disc: " + bad + " of 2 vertices are not finite");
            } catch (ArgumentException) { }
            try {
                int bad = BadVertices(new PuncturedDiscGenerator() { EndAngleDeg = 90, Slices = 1 }.Generate());
                if (bad > 0)
                    problems.Add("punctured disc: " + bad + " of 2 vertices are not finite");
            } catch (ArgumentException) { }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // A punctured disc collapsed to a point: InnerRadius / OuterRadius is 0 / 0.
        // TrivialDiscGenerator with Radius = 0 gives finite UVs.
        [Fact]
        public void PuncturedDisc_CollapsedToAPoint_FiniteUVs()
        {
            var g = new PuncturedDiscGenerator() { InnerRadius = 0, OuterRadius = 0, Slices = 8 };
            try {
                g.Generate();
            } catch (ArgumentException) {
                return;
            }
            int bad = 0;
            for (int i = 0; i < g.uv.Count; ++i) {
                if (!Finite(g.uv[i].x) || !Finite(g.uv[i].y))
                    bad++;
            }
            Assert.True(bad == 0, bad + " of 16 UVs are not finite");
        }

        // Swapped radii: every triangle faces down while every normal is +Y. Refusing them is fine as well.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void PuncturedDisc_InnerLargerThanOuter_FacesItsNormals()
        {
            var problems = new List<string>();
            try {
                CheckDisc("punctured disc", new PuncturedDiscGenerator() { InnerRadius = 2, OuterRadius = 1 }.Generate(), 3 * Math.PI, problems);
            } catch (ArgumentException) { }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // The flat underside of the arrow head (triangles 32 to 63, all at y = StickLength) has one V for both rings.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void Arrow_HeadUnderside_HasUVArea()
        {
            var g = new Radial3DArrowGenerator() { Slices = 16 };
            g.Generate();
            int flat = 0, noUV = 0;
            for (int t = 0; t < g.triangles.Count; ++t) {
                Index3i tri = g.triangles[t];
                if (g.vertices[tri.a].y != 1 || g.vertices[tri.b].y != 1 || g.vertices[tri.c].y != 1)
                    continue;
                flat++;
                Vector2f a = g.uv[tri.a], b = g.uv[tri.b], c = g.uv[tri.c];
                double area2 = ((double)b.x - a.x) * ((double)c.y - a.y) - ((double)b.y - a.y) * ((double)c.x - a.x);
                if (Math.Abs(area2) < 1e-9)
                    noUV++;
            }
            Assert.Equal(32, flat);
            Assert.True(noUV == 0, noUV + " of 32 triangles under the head have no UV area");
        }
    }
}
