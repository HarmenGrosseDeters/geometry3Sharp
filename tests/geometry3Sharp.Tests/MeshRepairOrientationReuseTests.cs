// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3930: one MeshRepairOrientation used again, for another mesh or after it turned triangles, gives what a new one gives.
    /// The tree of the first mesh was kept: the rays then met nothing, or the wrong surface, and a part that was inside out stayed so.
    /// </summary>
    public class MeshRepairOrientationReuseTests
    {
        static DMesh3 Sphere(Vector3d center, double radius, bool insideOut)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            if (insideOut) m.ReverseOrientation();
            return m;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        static List<Index3i> Triangles(DMesh3 m) => m.TriangleIndices().Select(t => m.GetTriangle(t)).ToList();

        static void Solve(MeshRepairOrientation r) { r.OrientComponents(); r.SolveGlobalOrientation(); }

        public static IEnumerable<object[]> Names() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Names))]
        public void AnotherMesh_IsTurnedByItsOwnSurface(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 first = Invariance.Transformed(Sphere(Vector3d.Zero, 1, false), s);
            // (at another place; round the first one; and at the same place, but smaller)
            foreach (DMesh3 other in new[] { Sphere(new Vector3d(5, 1, 0), 1, true), Sphere(Vector3d.Zero, 3, true), Sphere(Vector3d.Zero, 0.5, true) }) {
                DMesh3 second = Invariance.Transformed(other, s), fresh = new DMesh3(second);
                var repair = new MeshRepairOrientation(new DMesh3(first)) { SplitLongTriangles = false };
                Solve(repair);
                Assert.Equal(Triangles(first), Triangles(repair.Mesh));
                repair.Mesh = second;
                Solve(repair);
                Solve(new MeshRepairOrientation(fresh) { SplitLongTriangles = false });
                Assert.True(Volume(second) > 0, "still inside out");
                Assert.Equal(Triangles(fresh), Triangles(second));
            }
        }

        [Fact]
        public void SameMesh_AfterItsTrianglesWereTurned()
        {
            DMesh3 m = Sphere(Vector3d.Zero, 1, true);
            var repair = new MeshRepairOrientation(m) { SplitLongTriangles = false };
            Solve(repair);
            Assert.True(Volume(m) > 0);
            m.ReverseOrientation();
            Solve(repair);
            Assert.True(Volume(m) > 0);
        }

        [Fact]
        public void GivenTree_FromBeforeOrientComponents()
        {
            DMesh3 m = Sphere(Vector3d.Zero, 1, true);
            foreach (int t in m.TriangleIndices().Take(5).ToArray()) m.ReverseTriOrientation(t);
            var repair = new MeshRepairOrientation(m, new DMeshAABBTree3(m, true)) { SplitLongTriangles = false };
            Solve(repair);
            Assert.True(Volume(m) > 0);
            Assert.All(m.EdgeIndices(), e => Assert.True(Consistent(m, e)));
        }

        static bool Consistent(DMesh3 m, int e)
        {
            Index2i ev = m.GetEdgeV(e), et = m.GetEdgeT(e);
            bool along(int t) { Index3i v = m.GetTriangle(t); return (v.a == ev.a && v.b == ev.b) || (v.b == ev.a && v.c == ev.b) || (v.c == ev.a && v.a == ev.b); }
            return along(et.a) != along(et.b);
        }

        /// <summary> the parts found by OrientComponents are triangle ids of the mesh it ran on: another mesh gets its own </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AnotherMesh_WithoutOrientComponents_GetsItsOwnParts(bool sameStamp)
        {
            DMesh3 first = Sphere(Vector3d.Zero, 1, false), second = new DMesh3();
            // (the part inside out has the ids that the first mesh doesn't have)
            MeshEditor.Append(second, Sphere(new Vector3d(5, 0, 0), 1, false));
            MeshEditor.Append(second, Sphere(new Vector3d(9, 0, 0), 1, true));
            while (sameStamp && first.ShapeTimestamp != second.ShapeTimestamp) {
                DMesh3 older = first.ShapeTimestamp < second.ShapeTimestamp ? first : second;
                older.SetVertex(0, older.GetVertex(0));
            }
            var repair = new MeshRepairOrientation(first) { SplitLongTriangles = false };
            Solve(repair);
            Assert.Equal(sameStamp, first.ShapeTimestamp == second.ShapeTimestamp);
            repair.Mesh = second;
            repair.SolveGlobalOrientation();
            DMesh3[] parts = MeshConnectedComponents.Separate(second);
            Assert.Equal(2, parts.Length);
            Assert.All(parts, p => Assert.True(Volume(p) > 0));
        }

        /// <summary> a part added, or a part taken away, after OrientComponents: the parts are found again </summary>
        [Theory]
        [InlineData(true, true)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(false, false)]
        public void SameMesh_ChangedAfterOrientComponents(bool keepShortSeams, bool solvedBefore)
        {
            DMesh3 m = Sphere(Vector3d.Zero, 1, true);
            var repair = new MeshRepairOrientation(m) { SplitLongTriangles = false, KeepShortSeams = keepShortSeams };
            repair.OrientComponents();
            if (solvedBefore) repair.SolveGlobalOrientation();
            MeshEditor.Append(m, Sphere(new Vector3d(5, 0, 0), 1, true));
            repair.SolveGlobalOrientation();
            DMesh3[] parts = MeshConnectedComponents.Separate(m);
            Assert.Equal(2, parts.Length);
            Assert.All(parts, p => Assert.True(Volume(p) > 0));

            // (the first sphere goes: the ids of its part are no triangles any more)
            int first = m.TriangleCount / 2;
            for (int t = 0; t < first; ++t) m.RemoveTriangle(t);
            repair.SolveGlobalOrientation();
            Assert.True(m.IsClosed() && Volume(m) > 0);
        }

        /// <summary> turning the parts is no change that makes them stale: they are not searched again </summary>
        [Fact]
        public void SolveGlobalOrientation_KeepsItsParts()
        {
            DMesh3 m = Sphere(Vector3d.Zero, 1, true);
            var repair = new MeshRepairOrientation(m) { SplitLongTriangles = false };
            Solve(repair);
            repair.SolveGlobalOrientation(); repair.ComputeStatistics();
            Assert.Equal(1, repair.partSearches);
            Assert.True(Volume(m) > 0);
        }

        /// <summary> the largest patch keeps its orientation; without KeepShortSeams the first triangle does </summary>
        [Fact]
        public void OrientComponents_FollowsKeepShortSeams()
        {
            foreach (bool keepShortSeams in new[] { true, false }) {
                DMesh3 m = Sphere(Vector3d.Zero, 1, false);
                m.ReverseTriOrientation(m.TriangleIndices().First());
                new MeshRepairOrientation(m) { SplitLongTriangles = false, KeepShortSeams = keepShortSeams }.OrientComponents();
                Assert.Equal(keepShortSeams, Volume(m) > 0);
            }
        }

        /// <summary> as documented: nothing happens before the first OrientComponents </summary>
        [Fact]
        public void WithoutOrientComponents_NothingIsTurned()
        {
            DMesh3 m = Sphere(Vector3d.Zero, 1, true);
            var repair = new MeshRepairOrientation(Sphere(Vector3d.Zero, 1, false)) { Mesh = m };
            repair.SolveGlobalOrientation();
            Assert.True(Volume(m) < 0);
        }
    }
}
