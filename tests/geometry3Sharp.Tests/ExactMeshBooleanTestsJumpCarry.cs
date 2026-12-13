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

        [Fact]
        public void JumpCarry_DbgArrangement()
        {
            DMesh3 a = FixtureMesh("stack, same sense");
            var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(a) }) { SelfIntersections = true, RecordEdgePartners = true };
            arr.Compute();
            int withData = 0, constraintEdges = 0, missing = 0, shown = 0;
            foreach (var g in arr.Output.GroupBy(o => o.Source)) {
                long[] keys; int[] partners;
                bool has = arr.EdgePartnerArrays(g.Key, out keys, out partners);
                if (has) withData++;
                foreach (var o in g)
                    foreach (long e in new[] { ExactMeshArrangement.EdgeKey(o.A, o.B), ExactMeshArrangement.EdgeKey(o.B, o.C), ExactMeshArrangement.EdgeKey(o.C, o.A) })
                        if (arr.ConstraintEdges.Contains(e)) {
                            constraintEdges++;
                            if (has == false || Array.BinarySearch(keys, e) < 0) {
                                missing++;
                                if (shown++ < 6)
                                    Console.WriteLine($"DBGA src {g.Key} mesh {arr.Triangles[g.Key].Mesh} missing edge {e >> 32}-{e & 0xffffffff} has {has} keys {(has ? string.Join(";", keys.Select(k => (k >> 32) + "-" + (k & 0xffffffff))) : "")}");
                            }
                        }
            }
            Console.WriteLine($"DBGA withData {withData} constraintEdges(piece edges) {constraintEdges} missing {missing}");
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
                Console.WriteLine("DBGJ " + string.Join(",", ExactMeshBoolean.DbgJump));
                Console.WriteLine($"{what} {op}: carried {on.TracedJumpCarried} nonzero {on.TracedJumpNonZero} fallback {on.TracedJumpFallbackSteps} refused {on.TracedJumpRefusedTriangles} surf {on.TracedSurfaceCarried}");
                Assert.True(on.TracedJumpCarried > 0, $"{what} {op}: no step was carried by the jump");
                if (what != "stack, opposite sense")
                    Assert.True(on.TracedJumpNonZero > 0, $"{what} {op}: no nonzero jump");
            }
        }
    }
}
