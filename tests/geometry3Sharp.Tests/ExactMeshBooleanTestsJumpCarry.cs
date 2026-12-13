// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 B2: the partner jump in ExactMeshBoolean.trace_open_winding (TracedJumpCarry): the threshold of an own-mesh piece carried across a
    /// constraint edge of its input triangle, by the signs of the edge's same-mesh partners. Procedural inputs only.
    /// </summary>
    public class ExactMeshBooleanTestsJumpCarry
    {
        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        static DMesh3 Merge(DMesh3 a, DMesh3 b)
        {
            var m = new DMesh3(a);
            new MeshEditor(m).AppendMesh(b);
            return m;
        }

        // an open mesh that intersects itself: two open boxes crossing each other
        static DMesh3 CrossedBoxes(int edgeVertices)
        {
            return Merge(OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), edgeVertices, true),
                OpenBox(new Vector3d(0.3, 0.35, 0.4), new Vector3d(1.3, 1.35, 1.4), edgeVertices, false));
        }

        // a grid plate (nu x nv cells) from o along u and v, its normal u x v
        static DMesh3 Plate(Vector3d o, Vector3d u, Vector3d v, int nu, int nv)
        {
            var m = new DMesh3();
            var id = new int[nu + 1, nv + 1];
            for (int i = 0; i <= nu; ++i)
                for (int j = 0; j <= nv; ++j)
                    id[i, j] = m.AppendVertex(o + u * ((double)i / nu) + v * ((double)j / nv));
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    Assert.True(m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]) >= 0);
                    Assert.True(m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]) >= 0);
                }
            return m;
        }

        static DMesh3 ClosedBox(Vector3d min, Vector3d max, int edgeVertices)
        {
            return new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        // the base plate z = 0 (dyadic grid, no vertex on a crossing plane's line) and a plate tilted through it
        static DMesh3 BasePlate()
        {
            return HoledBox(new Vector3d(-3.0625, -3.0625, 0), new Vector3d(2.9375, 2.9375, 3), 13);
        }

        static DMesh3 HoledBox(Vector3d min, Vector3d max, int edgeVertices)
        {
            // a box of side 6 on z in [0, 3] with a small hole in its top face (so that the winding number stays away from the half-integers
            // and the boundary is far from the bottom face's triangles, whose edges the plates cross)
            DMesh3 m = ClosedBox(min, max, edgeVertices);
            int removed = 0;
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > max.z - 0.01 && Math.Abs(c.x - 0.5 * (min.x + max.x)) < 0.3 && Math.Abs(c.y - 0.5 * (min.y + max.y)) < 0.3 && removed < 2) {
                    m.RemoveTriangle(t, true, false);
                    removed++;
                }
            }
            Assert.Equal(2, removed);
            return m;
        }

        // two plates that cross along the line y = 0.25, z = 0 inside the base plate: y = 0.25 + a z and y = 0.25 + b z (z grid never 0),
        // each spanning x in [-2.5, 2.5]; reverse flips the second one's orientation
        static DMesh3 CrossingPair(double a, double b, bool reverse2)
        {
            DMesh3 p2 = Plate(new Vector3d(-2.5, 0.25 - a * 1.40625, -1.40625), new Vector3d(5, 0, 0), new Vector3d(0, 3 * a, 3), 10, 6);
            DMesh3 p3 = reverse2
                ? Plate(new Vector3d(-2.5, 0.25 - b * 1.40625, -1.40625), new Vector3d(0, 3 * b, 3), new Vector3d(5, 0, 0), 6, 10)
                : Plate(new Vector3d(-2.5, 0.25 - b * 1.40625, -1.40625), new Vector3d(5, 0, 0), new Vector3d(0, 3 * b, 3), 10, 6);
            return Merge(p2, p3);
        }

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op, bool jump)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                TracedSurfaceCarry = true,
                TracedJumpCarry = jump
            };
        }

        static string Run(string what, DMesh3 a, DMesh3 b, Ops op, out ExactMeshBoolean on)
        {
            ExactMeshBoolean off = NewOp(a, b, op, false);
            Assert.True(off.Compute(), $"{what} {op} off: {off.Error}");
            off.VerifyTracedOpenWinding = false;
            var offV = NewOp(a, b, op, false);
            offV.VerifyTracedOpenWinding = true;
            Assert.True(offV.Compute(), $"{what} {op} offV: {offV.Error}");
            Console.WriteLine($"{what} {op}: master-path verify mismatches {offV.TracedMismatches}");
            on = NewOp(a, b, op, true);
            on.VerifyTracedOpenWinding = true;
            Assert.True(on.Compute(), $"{what} {op} on: {on.Error}");
            Console.WriteLine($"{what} {op}: mismatches {on.TracedMismatches} carried {on.TracedJumpCarried} margins {(on.TracedMismatchMargins == null ? "" : string.Join(",", on.TracedMismatchMargins.Take(8)))}");
            Assert.Equal(offV.TracedMismatches, on.TracedMismatches);
            Assert.Equal(0L, off.TracedJumpCarried);
            return Invariance.Difference(off.Result, on.Result);
        }

        public static IEnumerable<object[]> Fixtures()
        {
            yield return new object[] { "one crossing sheet" };
            yield return new object[] { "stack, same sense" };
            yield return new object[] { "stack, opposite sense" };
            yield return new object[] { "partner block first" };
        }

        static DMesh3 FixtureMesh(string what)
        {
            DMesh3 plate = BasePlate();
            switch (what) {
                case "one crossing sheet":
                    return Merge(plate, HoledBox(new Vector3d(-1.40625, -1.28125, 1.34375), new Vector3d(4.59375, 4.71875, 4.34375), 13));
                case "stack, same sense":
                    return Merge(plate, CrossingPair(0.5, -0.25, false));
                case "stack, opposite sense":
                    return Merge(plate, CrossingPair(0.5, -0.25, true));
                default:
                    return Merge(HoledBox(new Vector3d(-1.40625, -1.28125, 1.34375), new Vector3d(4.59375, 4.71875, 4.34375), 13), plate);
            }
        }

        [Theory]
        [MemberData(nameof(Fixtures))]
        public void JumpCarry_SameResultAsOff_VerifyClean_AndTheJumpIsUsed(string what)
        {
            DMesh3 a = FixtureMesh(what);
            DMesh3 b = ClosedBox(new Vector3d(-0.9, -1.1, -0.7), new Vector3d(1.1, 0.9, 0.8), 4);
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                ExactMeshBoolean on;
                Assert.Equal("", Run(what, a, b, op, out on));
                Console.WriteLine($"{what} {op}: carried {on.TracedJumpCarried} nonzero {on.TracedJumpNonZero} fallback {on.TracedJumpFallbackSteps} refused {on.TracedJumpRefusedTriangles} surf {on.TracedSurfaceCarried}");
                Assert.True(on.TracedJumpCarried > 0, $"{what} {op}: no step was carried by the jump");
                if (what != "stack, opposite sense")
                    Assert.True(on.TracedJumpNonZero > 0, $"{what} {op}: no nonzero jump");
            }
        }

        // a closed tetrahedron with outward faces
        static DMesh3 Tetra(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            var m = new DMesh3();
            int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c), id = m.AppendVertex(d);
            // (a, b, c, d positively oriented: the faces seen from outside run counter-clockwise)
            bool positive = (b - a).Cross(c - a).Dot(d - a) > 0;
            int[][] faces = { new[] { ia, ib, ic }, new[] { ia, id, ib }, new[] { ia, ic, id }, new[] { ib, id, ic } };
            foreach (int[] f in faces) {
                Assert.True((positive ? m.AppendTriangle(f[0], f[1], f[2]) : m.AppendTriangle(f[0], f[2], f[1])) >= 0);
            }
            return m;
        }

        // the base box and a closed tetrahedron whose edge E lies in the plane z = 0 inside one bottom triangle t: the apexes on both sides of the
        // plane (pass-through: the front path crosses one face), both above it (a ridge in front: no face), both below it (a ridge behind)
        public static IEnumerable<object[]> ContactFixtures()
        {
            yield return new object[] { "pass-through" };
            yield return new object[] { "ridge front" };
            yield return new object[] { "ridge back" };
            yield return new object[] { "one corner" };
        }

        static DMesh3 ContactMesh(string what)
        {
            if (what == "one corner")      // a corner of the tetrahedron in plane(t), inside t; its faces cross the plane through it
                return Merge(BasePlate(), Tetra(new Vector3d(0.25, 0.0625, 0), new Vector3d(0.1, 0.3, 0.6), new Vector3d(0.45, -0.1, -0.5), new Vector3d(0.6, 0.25, 0.4)));
            var e1 = new Vector3d(0.1875, 0, 0);
            var e2 = new Vector3d(0.3125, 0.0625, 0);
            double z1 = what == "ridge back" ? -0.625 : 0.625, z2 = what == "ridge front" ? 0.5 : -0.5;
            if (what == "ridge back") z2 = -0.5;
            var a1 = new Vector3d(0.15625, 0.34375, z1);
            var a2 = new Vector3d(0.40625, -0.15625, z2);
            return Merge(BasePlate(), Tetra(e1, e2, a1, a2));
        }

        [Theory]
        [MemberData(nameof(ContactFixtures))]
        public void JumpCarry_ContactFixtures_SameResultAsOff_VerifyClean_AndTheTriangleIsRefused(string what)
        {
            DMesh3 a = ContactMesh(what);
            DMesh3 b = ClosedBox(new Vector3d(-0.9, -1.1, -0.7), new Vector3d(1.1, 0.9, 0.8), 4);
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                ExactMeshBoolean on;
                Assert.Equal("", Run(what, a, b, op, out on));
                Console.WriteLine($"{what} {op}: carried {on.TracedJumpCarried} nonzero {on.TracedJumpNonZero} fallback {on.TracedJumpFallbackSteps} refused {on.TracedJumpRefusedTriangles} surf {on.TracedSurfaceCarried}");
                // (a ridge touches the plane along E only: the pair gives no segment, so no partner and nothing to refuse)
                if (what == "one corner")
                    Assert.True(on.TracedJumpOneCornerTriangles > 0, $"{what} {op}: no triangle with a one-corner partner");
                if (what == "pass-through")
                    Assert.True(on.TracedJumpRefusedTriangles > 0, $"{what} {op}: the triangle with the corner in its plane was not refused");
            }
        }

        [Fact]
        public void JumpCarry_SerialEqualsParallel_Reused_SimilarityAll_AndSameAsOff()
        {
            DMesh3 a = FixtureMesh("stack, same sense");
            DMesh3 b = ClosedBox(new Vector3d(-0.9, -1.1, -0.7), new Vector3d(1.1, 0.9, 0.8), 4);
            ExactMeshBoolean off = NewOp(a, b, Ops.Union, false);
            Assert.True(off.Compute(), off.Error);
            ExactMeshBoolean serial;
            gParallel.SerialOnThisThread = true;
            try {
                serial = NewOp(a, b, Ops.Union, true);
                Assert.True(serial.Compute(), serial.Error);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.Equal("", Invariance.Difference(off.Result, serial.Result));
            Assert.True(serial.TracedJumpNonZero > 0);
            // (one instance computed twice, in parallel: the same result and the same counters as the serial run)
            ExactMeshBoolean reused = NewOp(a, b, Ops.Union, true);
            for (int run = 0; run < 2; ++run) {
                Assert.True(reused.Compute(), reused.Error);
                Assert.Equal("", Invariance.Difference(off.Result, reused.Result));
                Assert.Equal(serial.TracedJumpCarried, reused.TracedJumpCarried);
                Assert.Equal(serial.TracedJumpNonZero, reused.TracedJumpNonZero);
                Assert.Equal(serial.TracedJumpFallbackSteps, reused.TracedJumpFallbackSteps);
                Assert.Equal(serial.TracedSurfaceCarried, reused.TracedSurfaceCarried);
                Assert.Equal(serial.TracedSurfaceReplayed, reused.TracedSurfaceReplayed);
            }
            // (every similarity: the result equals the run without the jump; a power-of-two scale gives the plain run's result and counters)
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim), tb = Invariance.Transformed(b, sim);
                ExactMeshBoolean tOff = NewOp(ta, tb, Ops.Union, false), tOn = NewOp(ta, tb, Ops.Union, true);
                Assert.True(tOff.Compute(), $"{sim.Name} off: {tOff.Error}");
                Assert.True(tOn.Compute(), $"{sim.Name} on: {tOn.Error}");
                Assert.Equal("", Invariance.Difference(tOff.Result, tOn.Result));
                if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(serial.Result, Invariance.MappedBack(tOn.Result, sim)));
                    Assert.Equal(serial.TracedJumpCarried, tOn.TracedJumpCarried);
                    Assert.Equal(serial.TracedJumpNonZero, tOn.TracedJumpNonZero);
                    Assert.Equal(serial.TracedJumpRefusedTriangles, tOn.TracedJumpRefusedTriangles);
                }
            }
        }

        [Fact]
        public void JumpCarry_TwoOpenSelfIntersectingMeshes_EachJumpIsOnItsOwnMeshOnly()
        {
            // both inputs are open and cross themselves: a piece of B takes the jump only when the traced mesh is B (its partners are B's sheets), not for A's winding
            DMesh3 a = FixtureMesh("one crossing sheet");
            DMesh3 b = Merge(HoledBox(new Vector3d(-2.0625, -1.8125, -0.4375), new Vector3d(2.9375, 3.1875, 2.5625), 11),
                HoledBox(new Vector3d(-0.03125, -2.53125, 0.96875), new Vector3d(3.96875, 1.46875, 3.96875), 11));
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                ExactMeshBoolean on;
                Assert.Equal("", Run("two open meshes", a, b, op, out on));
                Console.WriteLine($"two open {op}: carried {on.TracedJumpCarried} nonzero {on.TracedJumpNonZero} fallback {on.TracedJumpFallbackSteps} refused {on.TracedJumpRefusedTriangles}");
                Assert.True(on.TracedJumpNonZero > 0);
            }
        }

        // the base box and a second box that crosses it, joined by a ribbon of triangles from a grid line of the first box's top face to a grid
        // line of the second box's top face: one connected mesh, so a bottom triangle t of the first box and the second box's triangles that cut it
        // are in one cluster; secondFirst puts the second box and the ribbon before the first box
        static DMesh3 JoinedBoxes(bool secondFirst)
        {
            DMesh3 box1 = BasePlate();
            DMesh3 box2 = HoledBox(new Vector3d(-3.0625, -1.5625, -1.4375), new Vector3d(2.9375, 4.4375, 1.5625), 13);
            var ribbon = new DMesh3();
            var lineA = new int[13];
            var lineB = new int[13];
            for (int i = 0; i < 13; ++i) {
                lineA[i] = ribbon.AppendVertex(new Vector3d(-3.0625 + 0.5 * i, 1.4375, 3));
                lineB[i] = ribbon.AppendVertex(new Vector3d(-3.0625 + 0.5 * i, 1.4375, 1.5625));
            }
            for (int i = 0; i < 12; ++i) {
                Assert.True(ribbon.AppendTriangle(lineA[i], lineA[i + 1], lineB[i + 1]) >= 0);
                Assert.True(ribbon.AppendTriangle(lineA[i], lineB[i + 1], lineB[i]) >= 0);
            }
            return secondFirst ? Merge(Merge(box2, ribbon), box1) : Merge(Merge(box1, ribbon), box2);
        }

        [Fact]
        public void JumpCarry_TheOrderOfTheClustersTriangles_DoesNotChangeWhatIsCarried()
        {
            // where the partner's pieces come before the triangle's in the cluster, the cluster's own adjacency links t's pieces to the partner's
            // piece instead of to each other (one piece per edge key), so without B2's own adjacency the jump carries less
            DMesh3 b = ClosedBox(new Vector3d(-0.9, -1.1, -0.7), new Vector3d(1.1, 0.9, 0.8), 4);
            ExactMeshBoolean last, first;
            Assert.Equal("", Run("first box first", JoinedBoxes(false), b, Ops.Union, out last));
            Assert.Equal("", Run("second box first", JoinedBoxes(true), b, Ops.Union, out first));
            Console.WriteLine($"joined boxes: last carried {last.TracedJumpCarried} nonzero {last.TracedJumpNonZero} fallback {last.TracedJumpFallbackSteps}; first carried {first.TracedJumpCarried} nonzero {first.TracedJumpNonZero} fallback {first.TracedJumpFallbackSteps}");
            Assert.True(last.TracedJumpNonZero > 0);
            Assert.Equal(last.TracedJumpCarried, first.TracedJumpCarried);
            Assert.Equal(last.TracedJumpNonZero, first.TracedJumpNonZero);
        }

        [Fact]
        public void JumpCarry_EdgePartners_AreSortedAndDistinct()
        {
            DMesh3 a = FixtureMesh("stack, same sense");
            var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(a) }) { SelfIntersections = true, RecordEdgePartners = true };
            arr.Compute();
            int withData = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                long[] keys;
                int[] partners;
                if (arr.EdgePartnerArrays(ti, out keys, out partners) == false)
                    continue;
                withData++;
                Assert.Equal(keys.Length, partners.Length);
                for (int k = 1; k < keys.Length; ++k)
                    Assert.True(keys[k - 1] < keys[k] || (keys[k - 1] == keys[k] && partners[k - 1] < partners[k]), $"triangle {ti}: pair {k} is not after pair {k - 1}");
                foreach (int u in partners)
                    Assert.Equal(arr.Triangles[ti].Mesh, arr.Triangles[u].Mesh);
            }
            Assert.True(withData > 20, $"only {withData} triangles with partners");
        }
    }
}
