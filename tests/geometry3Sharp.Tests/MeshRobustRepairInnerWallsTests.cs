using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair repairs an open wall of a hollow space with a repair of its own, which puts the walls in that wall back, but starts no further ones (#3248) </summary>
    public class MeshRobustRepairInnerWallsTests
    {
        // A box with two hollow spaces that have torn walls, a body in the second and a hollow space in that body. Thin strips and needles join them by an edge, so
        // that a wall is repaired together with what is in it. (found by the review of PR 3661 among 561 random ones)
        sealed class Scene
        {
            public readonly DMesh3 Mesh = new DMesh3();
            public readonly List<(Vector3d Center, double Half, double SpaceHalf)> Bodies = new List<(Vector3d, double, double)>();
            readonly Random r;
            readonly bool loose;        // each triangle with its own corners
            readonly double damage;     // times the holes

            public Scene(int seed, double damage = 1)
            {
                this.damage = damage;
                r = new Random(seed);
                DMesh3 outer = Box(Vector3d.Zero, 5, 2 + r.Next(3), false);
                loose = r.Next(4) != 0;
                Tear(outer, r.Next(3) == 0 ? 0.05 * r.NextDouble() : 0);
                int spaces = 1 + r.Next(3);
                var walls = new List<DMesh3>();
                for (int i = 0; i < spaces; ++i) {
                    double half = r.Next(2) == 0 ? 0.05 * Math.Pow(8, r.NextDouble()) : 0.4 + 1.6 * r.NextDouble();
                    Vector3d c = spaces == 1 && r.Next(2) == 0 ? Vector3d.Zero : (8.5 - 2 * half) * Around();
                    // (none that meets another one)
                    if (walls.Exists(w => (w.GetBounds().Center - c).MaxAbs < 1.1 * (0.5 * w.GetBounds().Width + half) + 0.05)) continue;
                    DMesh3 wall = Box(c, half, 1 + r.Next(4), true);
                    walls.Add(wall);
                    Tear(wall, r.Next(4) == 0 ? 0 : 0.35 * r.NextDouble());
                    for (int needles = r.Next(3); needles > 0; --needles)
                        Needle(wall, c, r.Next(3) == 0 ? -1 : 1);
                    if (r.Next(4) == 0) continue;
                    double halfBody = half * (0.3 + 0.4 * r.NextDouble());
                    Bodies.Add((c, halfBody, 0.0));
                    DMesh3 body = Box(c, halfBody, 1 + r.Next(3), false);
                    Tear(body, r.Next(2) == 0 ? 0 : 0.2 * r.NextDouble());
                    if (r.Next(4) != 0) Strip(wall, body);
                    if (r.Next(5) == 0) continue;
                    double halfSpace = halfBody * (0.3 + 0.4 * r.NextDouble());
                    Bodies[Bodies.Count - 1] = (c, halfBody, halfSpace);
                    DMesh3 space = Box(c, halfSpace, 1 + r.Next(3), true);
                    Tear(space, r.Next(2) == 0 ? 0 : 0.25 * r.NextDouble());
                    if (r.Next(4) != 0) Strip(body, space);
                    if (r.Next(2) == 0) Strip(wall, space);
                }
                if (walls.Count > 1 && r.Next(2) == 0) Strip(walls[0], walls[1]);
                if (r.Next(4) == 0) Strip(walls[0], outer);
            }

            static DMesh3 Box(Vector3d center, double half, int cells, bool inward)
            {
                DMesh3 m = new GridBox3Generator { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
                if (inward) m.ReverseOrientation();
                return m;
            }
            Vector3d Around() { return new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5); }
            void Tri(Vector3d a, Vector3d b, Vector3d c) { Mesh.AppendTriangle(Mesh.AppendVertex(a), Mesh.AppendVertex(b), Mesh.AppendVertex(c)); }
            void Tear(DMesh3 m, double share)
            {
                var part = new DMesh3(m);
                foreach (int t in m.TriangleIndices())
                    if (r.NextDouble() < damage * share) part.RemoveTriangle(t);
                if (loose == false) MeshEditor.Append(Mesh, part);
                else foreach (int t in part.TriangleIndices()) Tri(m.GetTriVertex(t, 0), m.GetTriVertex(t, 1), m.GetTriVertex(t, 2));
            }
            void Edge(DMesh3 m, out Vector3d p, out Vector3d q)
            {
                int e;
                do e = r.Next(m.MaxEdgeID); while (m.IsEdge(e) == false);
                p = m.GetVertex(m.GetEdgeV(e).a);
                q = m.GetVertex(m.GetEdgeV(e).b);
            }
            void Strip(DMesh3 a, DMesh3 b)
            {
                Edge(a, out Vector3d p, out Vector3d q);
                Edge(b, out Vector3d s, out Vector3d t);
                Tri(p, q, s);
                Tri(q, t, s);
                if (r.Next(2) == 0) {
                    Tri(p, s, t);
                    Tri(p, t, q);
                }
            }
            void Needle(DMesh3 wall, Vector3d center, double direction)
            {
                Edge(wall, out Vector3d p, out Vector3d q);
                double size = (p - q).Length * Math.Pow(10, -2 * r.NextDouble());
                Vector3d mid = (p + q) * 0.5, into = direction * 0.5 * (center - mid).Normalized;
                Vector3d s = mid + size * (into + 0.4 * Around()), t = mid + size * (into + 0.4 * Around());
                Tri(p, q, s);
                Tri(p, s, t);
                Tri(q, t, s);
                if (r.Next(2) == 0) Tri(p, t, q);
            }
        }

        [Fact]
        public void TheWallsInAWall_ArePutBack_AndTheRepairsEnd()
        {
            int calls = 0, repairs = 0;
            var r = new MeshRobustRepair(new Scene(5236).Mesh) { ExactResolve = false, SolidifyResolution = 48, AlphaWrapFallback = false };
            r.CancelF = () => {
                if (System.Threading.Interlocked.Increment(ref calls) % 20 == 1) {
                    int inside = new StackTrace(false).GetFrames().Count(f => f.GetMethod()?.DeclaringType == typeof(MeshRobustRepair) && f.GetMethod().Name == nameof(r.Apply));
                    lock (r) repairs = Math.Max(repairs, inside);
                }
                return repairs > 5;
            };
            bool ok = r.Apply();
            Assert.Equal(3, repairs);       // the model, a wall, and a wall in that wall; more than 5 before
            Assert.True(ok, r.ResultReason);
            Assert.Equal(0, r.HollowSpacesFilled);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        // (#4098: a strip between two walls is closed by itself, and touches a torn wall along an edge. The torn walls that are put back without it are put back with it, too)
        [Theory]
        [InlineData(2)]
        [InlineData(6)]
        [InlineData(21)]
        [InlineData(80)]
        public void StripsBetweenTornWalls_DoNotRefuseTheResult(int seed)
        {
            var r = new MeshRobustRepair(new Scene(seed).Mesh) { ExactResolve = false, SolidifyResolution = 48, AlphaWrapFallback = false };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(0, r.HollowSpacesFilled);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        // (what closes the torn wall of a space that touches others is not always the shape of the space: cut out exactly, it was accepted with the space in the body solid)
        [Fact]
        public void ATornWallThatTouchesOthers_IsNotCutOut()
        {
            var r = new MeshRobustRepair(new Scene(23).Mesh) { ExactResolve = false, SolidifyResolution = 48, AlphaWrapFallback = false };
            Assert.False(r.Apply());
            Assert.StartsWith(MeshRobustRepair.HollowFilled, r.ResultReason);
        }

        // (where the sides at an edge are not solid and empty in turn, walls are not told apart: joined all the same, a torn wall became part of another one and its space was called filled)
        [Fact]
        public void SidesThatAreNotSolidAndEmptyInTurn_AreNotToldApart()
        {
            var r = new MeshRobustRepair(new Scene(111, 0.1).Mesh) { ExactResolve = false, SolidifyResolution = 48, AlphaWrapFallback = false };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(0, r.HollowSpacesFilled);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        // (of the reading that takes touching walls apart only the closed ones are put back: a torn one has other triangles at its edges there, and what closes it cut a corner off a body)
        [Fact]
        public void TornWalls_ArePutBackAsTheWeldedReadingHasThem()
        {
            var scene = new Scene(64);
            var r = new MeshRobustRepair(scene.Mesh) { ExactResolve = false, SolidifyResolution = 48, AlphaWrapFallback = false };
            Assert.True(r.Apply(), r.ResultReason);
            var tree = new DMeshAABBTree3(r.Mesh, true);
            var at = new Random(1);
            foreach ((Vector3d center, double half, double spaceHalf) in scene.Bodies) {
                int asked = 0, solid = 0;
                while (asked < 400) {
                    var d = new Vector3d(2 * at.NextDouble() - 1, 2 * at.NextDouble() - 1, 2 * at.NextDouble() - 1) * half;
                    if (d.MaxAbs < spaceHalf)
                        continue;
                    ++asked;
                    if (tree.WindingNumber(center + d) > 0.5) ++solid;
                }
                Assert.InRange(solid, 380, 400);
            }
        }
    }
}
