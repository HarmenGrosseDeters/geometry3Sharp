using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Boolean bug cases that geogram fixed in November 2026, rebuilt procedurally from the public issue and PR texts only
    /// (BrunoLevy/geogram #413 and PR #414 "solids that touch only at a vertex", PR #409 "translated intersection volume
    /// classification"): the texts name the configurations, the inputs here are our own. Existing tests of touching solids
    /// (ExactBooleanInputContactsTests: two unit boxes at an edge and a corner, Union only; ExactTouchOnlyCoplanarTests;
    /// BooleanComparisonPinchesTests) do not cover all operations in both orders, a vertex on a face or an edge, partial edge
    /// overlap, or nesting far from the origin.
    /// Documented contract (docs/guides/booleans-and-imprint.md, "Touching solids"): a union of solids that touch at an edge or a
    /// vertex is closed, with duplicated vertices at the contact (<c>Contacts</c>: 1 for a vertex, 2 for the two ends of an edge), no
    /// non-manifold triangle, one shell per solid, and <c>NotCleanReason</c> says "self-intersections" there while
    /// <c>NotCleanReason(checkSelfIntersections: false)</c> is empty. Face contacts merge. Exact expectations apply in the frames
    /// that keep the inputs exact (identity and the 2^k scales); in the other frames the input corners round, so only the volume
    /// (within 1e-8 of the inputs' volume), closedness, finiteness and the shell count are asserted.
    /// </summary>
    public class GeogramIssueCasesTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var box = new Box3d(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2));
            DMesh3 mesh = new TrivialBox3Generator() { Box = box, NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int vid in mesh.VertexIndices().ToArray()) {   // exact corners (center +- extent can round)
                Vector3d v = mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(v.x < box.Center.x ? x0 : x1, v.y < box.Center.y ? y0 : y1, v.z < box.Center.z ? z0 : z1));
            }
            return mesh;
        }

        /// <summary> a closed tetrahedron, outward oriented whatever the order of the corners </summary>
        static DMesh3 Tetra(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3)
        {
            if ((p1 - p0).Dot((p2 - p0).Cross(p3 - p0)) < 0) { Vector3d t = p1; p1 = p2; p2 = t; }
            var m = new DMesh3();
            m.AppendVertex(p0); m.AppendVertex(p1); m.AppendVertex(p2); m.AppendVertex(p3);
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(0, 3, 2);
            return m;
        }

        static DMesh3 Shift(DMesh3 m, double dx, double dy, double dz)
        {
            var c = new DMesh3(m);
            foreach (int v in c.VertexIndices().ToArray()) c.SetVertex(v, c.GetVertex(v) + new Vector3d(dx, dy, dz));
            return c;
        }

        const double Unset = -1;

        /// <summary> expected result of one operation: volume, number of shells (-1: not asserted), contact positions of the exact result (-1: not asserted) </summary>
        readonly struct Expect
        {
            public readonly double Volume; public readonly int Shells; public readonly int Contacts;
            public Expect(double volume, int shells, int contacts = 0) { Volume = volume; Shells = shells; Contacts = contacts; }
        }

        static int ShellCount(DMesh3 r) => r.TriangleCount == 0 ? 0 : MeshConnectedComponents.Separate(r).Length;

        static void CheckResult(string what, Similarity sim, DMesh3 input, double inputVolumeScale, DMesh3 r, ExactMeshBoolean b, Expect e)
        {
            string at = $"{what} in frame '{sim.Name}'";
            Assert.True(Invariance.AllFinite(r), at);
            Assert.True(r.CheckValidity(true, FailMode.ReturnOnly), at);
            // the corners of the inputs round in the frames that are not exact: a volume is off by about (area x the coordinate resolution)
            double m = input.Vertices().Max(p => Math.Max(Math.Abs(sim.Inverse(p).x), Math.Max(Math.Abs(sim.Inverse(p).y), Math.Abs(sim.Inverse(p).z))));
            double tol = (1e-9 * inputVolumeScale + 100 * sim.Resolution(m) * Math.Pow(inputVolumeScale, 2.0 / 3)) * Math.Pow(sim.Scale, 3);
            double v = r.TriangleCount == 0 ? 0 : Invariance.Volume(r);
            Assert.True(Math.Abs(v - e.Volume * Math.Pow(sim.Scale, 3)) <= tol, $"{at}: volume {v}, expected {e.Volume * Math.Pow(sim.Scale, 3)}");
            if (r.TriangleCount > 0) {
                Assert.True(r.IsClosed(), at + ": not closed");
                Assert.Equal(0, b.NonManifoldTriangles);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r, checkSelfIntersections: false));
            }
            if (sim.IsExact || sim == Similarity.Identity) {
                // (a rotated frame rounds the corners, which moves a contact into or out of the other solid: the shells can then merge or part)
                if (e.Shells >= 0) Assert.True(ShellCount(r) == e.Shells, $"{at}: {ShellCount(r)} shells, expected {e.Shells}");
                Assert.Equal(e.Contacts, b.Contacts);
                if (r.TriangleCount > 0)   // (NotCleanReason says "empty" for an empty mesh)
                    Assert.Equal(b.Contacts == 0 ? "" : "self-intersections", MeshRobustRepair.NotCleanReason(r));
                Assert.True(b.RoundingClean, at);
            }
        }

        static ExactMeshBoolean RunExact(DMesh3 a, DMesh3 b, Ops op)
        {
            var eb = new ExactMeshBoolean(a, b, op);
            Assert.True(eb.Compute(), eb.Error);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, eb.Status);
            return eb;
        }

        /// <summary> all of Union, Intersection, Difference with both operand orders, over Similarity.All(); the 2^k scales bit-identical to the identity </summary>
        static void CheckAllOperations(string name, DMesh3 a, DMesh3 b, Expect union, Expect inter, Expect diffAB, Expect diffBA, double volumeScale)
        {
            var identity = new Dictionary<string, DMesh3>();
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim), tb = Invariance.Transformed(b, sim);
                var runs = new (string, DMesh3, DMesh3, Ops, Expect)[] {
                    ("A+B", ta, tb, Ops.Union, union), ("B+A", tb, ta, Ops.Union, union),
                    ("A*B", ta, tb, Ops.Intersection, inter), ("B*A", tb, ta, Ops.Intersection, inter),
                    ("A-B", ta, tb, Ops.Difference, diffAB), ("B-A", tb, ta, Ops.Difference, diffBA) };
                foreach ((string label, DMesh3 x, DMesh3 y, Ops op, Expect e) in runs) {
                    ExactMeshBoolean eb = RunExact(x, y, op);
                    string what = name + " " + label;
                    CheckResult(what, sim, x, volumeScale, eb.Result, eb, e);
                    if (sim == Similarity.Identity) identity[label] = eb.Result;
                    else if (sim.IsExact) {
                        string d = Invariance.Difference(identity[label], Invariance.MappedBack(eb.Result, sim));
                        Assert.True(d == "", $"{what} in frame '{sim.Name}' differs from identity: {d}");
                    }
                }
            }
        }

        // ---- geogram #413 / #414: solids that touch only at a vertex ----

        [Fact]
        public void CubesTouchingAtOneVertex_AllOperationsBothOrders()
        {
            // A = [0,1]^3, B = [1,2]^3 share only (1,1,1). Union: 2 (two shells, one contact); Intersection: empty; Difference: the minuend, 1
            CheckAllOperations("cube-vertex-cube", Box(0, 0, 0, 1, 1, 1), Box(1, 1, 1, 2, 2, 2),
                union: new Expect(2, 2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1, 1), 2);
        }

        [Theory]
        [InlineData(1, 1, -1)]   // contact at the corner (1, 1, 0) of a cube of the lower layer
        [InlineData(-1, 1, 1)]
        [InlineData(1, -1, 1)]
        [InlineData(-1, -1, -1)]
        public void CubesTouchingAtOneVertex_OtherDirections(int sx, int sy, int sz)
        {
            // the eight corner directions: B = A shifted by (sx, sy, sz) in {-1, 1}^3 touches A at one corner
            DMesh3 a = Box(0, 0, 0, 1, 1, 1), b = Shift(a, sx, sy, sz);
            CheckAllOperations("cube-vertex-cube", a, b,
                union: new Expect(2, 2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1, 1), 2);
        }

        [Fact]
        public void CubeAndTetrahedronTouchingAtOneVertex()
        {
            // the tetrahedron has the cube's corner (1,1,1) as one corner and lies in x, y, z >= 1: volume 1/6
            DMesh3 cube = Box(0, 0, 0, 1, 1, 1);
            DMesh3 tet = Tetra(new Vector3d(1, 1, 1), new Vector3d(2, 1, 1), new Vector3d(1, 2, 1), new Vector3d(1, 1, 2));
            CheckAllOperations("cube-vertex-tetra", cube, tet,
                union: new Expect(1 + 1.0 / 6, 2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1.0 / 6, 1), 1);
        }

        [Fact]
        public void TetrahedronVertexOnFaceInterior_OfACube()
        {
            // apex (0.5, 0.5, 1) is in the interior of the top face; base triangle (area 2) at z = 2: volume 2/3, no volume shared
            DMesh3 cube = Box(0, 0, 0, 1, 1, 1);
            DMesh3 tet = Tetra(new Vector3d(0.5, 0.5, 1), new Vector3d(-0.5, -0.5, 2), new Vector3d(1.5, -0.5, 2), new Vector3d(0.5, 1.5, 2));
            CheckAllOperations("tetra-apex-on-face", cube, tet,
                union: new Expect(1 + 2.0 / 3, 2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(2.0 / 3, 1), 1);
        }

        [Fact]
        public void TetrahedronVertexOnEdgeInterior_OfACube()
        {
            // apex (0.5, 0, 1) is in the interior of the top edge y = 0, z = 1; the tetrahedron lies in z >= 1
            DMesh3 cube = Box(0, 0, 0, 1, 1, 1);
            DMesh3 tet = Tetra(new Vector3d(0.5, 0, 1), new Vector3d(-0.5, -1, 2), new Vector3d(1.5, -1, 2), new Vector3d(0.5, 1, 2));
            CheckAllOperations("tetra-apex-on-edge", cube, tet,
                union: new Expect(1 + 2.0 / 3, 2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(2.0 / 3, 1), 1);
        }

        [Fact]
        public void PyramidApexOnFaceInterior_OfABigBox()
        {
            // a pyramid (square base [-1,1]^2 at z = 2, apex (0, 0, 1), volume 4/3) on the top face of [-2,2]x[-2,2]x[-1,1] (volume 32): the
            // apex is in the interior of that face
            DMesh3 big = Box(-2, -2, -1, 2, 2, 1);
            var pyr = new DMesh3();
            pyr.AppendVertex(new Vector3d(0, 0, 1)); pyr.AppendVertex(new Vector3d(-1, -1, 2)); pyr.AppendVertex(new Vector3d(1, -1, 2));
            pyr.AppendVertex(new Vector3d(1, 1, 2)); pyr.AppendVertex(new Vector3d(-1, 1, 2));
            pyr.AppendTriangle(0, 2, 1); pyr.AppendTriangle(0, 3, 2); pyr.AppendTriangle(0, 4, 3); pyr.AppendTriangle(0, 1, 4);
            pyr.AppendTriangle(1, 2, 3); pyr.AppendTriangle(1, 3, 4);
            Assert.True(Invariance.Volume(pyr) > 0);
            CheckAllOperations("pyramid-apex-on-face", big, pyr,
                union: new Expect(32 + 4.0 / 3, 2, 1), inter: new Expect(0, 0), diffAB: new Expect(32, 1), diffBA: new Expect(4.0 / 3, 1), 32);
        }

        // ---- geogram #414: two cubes touching along a common edge, and a common face ----

        [Fact]
        public void CubesTouchingAlongAFullEdge()
        {
            // A = [0,1]^3, B = [1,2] x [1,2] x [0,1] share the edge x = y = 1, z in [0,1]: two contact positions
            CheckAllOperations("cube-edge-cube", Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1),
                union: new Expect(2, 2, 2), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1, 1), 2);
        }

        [Fact]
        public void CubesTouchingAlongAPartialEdge()
        {
            // B = [1,2] x [1,2] x [0.5,1.5]: the shared piece of the edge is z in [0.5, 1], whose ends are two contact positions
            CheckAllOperations("cube-partial-edge-cube", Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0.5, 2, 2, 1.5),
                union: new Expect(2, 2, 2), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1, 1), 2);
        }

        [Fact]
        public void CubesTouchingAlongAFace_FullAndPartial()
        {
            // a face contact merges: one shell, no contact. Full: [1,2] x [0,1]^2 gives the 2 x 1 x 1 box; partial: shifted by 0.5 in y and z, the
            // faces overlap in a 0.5 x 0.5 square: union 2, one shell (a pinch-free merge), Intersection empty, Difference the minuend
            DMesh3 a = Box(0, 0, 0, 1, 1, 1);
            CheckAllOperations("cube-face-cube", a, Box(1, 0, 0, 2, 1, 1),
                union: new Expect(2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1, 1), 2);
            CheckAllOperations("cube-partial-face-cube", a, Box(1, 0.5, 0.5, 2, 1.5, 1.5),
                union: new Expect(2, 1), inter: new Expect(0, 0), diffAB: new Expect(1, 1), diffBA: new Expect(1, 1), 2);
        }

        // ---- geogram #409: classification far from the origin ----

        public static IEnumerable<object[]> Offsets()
        {
            yield return new object[] { 1e6, 1e6, 1e6 };
            yield return new object[] { 1e8, 1e8, 1e8 };
            yield return new object[] { 5e5, 5.6e6, 0.0 };   // UTM-like easting / northing
            yield return new object[] { 134217728.0, 268435456.0, 67108864.0 };   // 2^27, 2^28, 2^26: the sizes at which a coordinate sum of unit boxes cancels
        }

        [Theory]
        [MemberData(nameof(Offsets))]
        public void NestedBoxes_FarFromTheOrigin(double ox, double oy, double oz)
        {
            // B = [1,3]^3 inside A = [0,4]^3: Union 64, Intersection 8, A - B a hollow box (56, two shells), B - A empty
            DMesh3 a = Shift(Box(0, 0, 0, 4, 4, 4), ox, oy, oz), b = Shift(Box(1, 1, 1, 3, 3, 3), ox, oy, oz);
            CheckAllOperations("nested", a, b,
                union: new Expect(64, 1), inter: new Expect(8, 1), diffAB: new Expect(56, 2), diffBA: new Expect(0, 0), 64);
        }

        [Theory]
        [MemberData(nameof(Offsets))]
        public void OverlappingBoxes_FarFromTheOrigin(double ox, double oy, double oz)
        {
            // A = [0,2]^3 and B = [1,3]^3 overlap in [1,2]^3: Union 15, Intersection 1, A - B 7, B - A 7
            DMesh3 a = Shift(Box(0, 0, 0, 2, 2, 2), ox, oy, oz), b = Shift(Box(1, 1, 1, 3, 3, 3), ox, oy, oz);
            CheckAllOperations("overlap", a, b,
                union: new Expect(15, 1), inter: new Expect(1, 1), diffAB: new Expect(7, 1), diffBA: new Expect(7, 1), 8);
        }

        [Theory]
        [MemberData(nameof(Offsets))]
        public void SmallBoxesWithCavity_FarFromTheOrigin(double ox, double oy, double oz)
        {
            // a unit box with a cavity [0.25, 0.75]^3 (two shells), united with a box that overlaps the wall and cuts into the cavity
            DMesh3 outer = Shift(Box(0, 0, 0, 1, 1, 1), ox, oy, oz), cavity = Shift(Box(0.25, 0.25, 0.25, 0.75, 0.75, 0.75), ox, oy, oz);
            DMesh3 shell = RunExact(outer, cavity, Ops.Difference).Result;
            Assert.Equal(2, ShellCount(shell));
            DMesh3 partner = Shift(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5), ox, oy, oz);   // overlaps the wall and the cavity corner [0.5,0.75]^3
            ExactMeshBoolean u = RunExact(shell, partner, Ops.Union);
            // exact volume: shell 1 - 1/8 = 0.875; partner 1; their overlap with the shell: [0.5,1]^3 minus the cavity part [0.5,0.75]^3 = 0.125 - 0.015625
            double expected = 0.875 + 1 - (0.125 - 0.015625);
            Assert.True(Math.Abs(Invariance.Volume(u.Result) - expected) < 1e-9, $"volume {Invariance.Volume(u.Result)}, expected {expected}");
            Assert.True(u.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(u.Result));
        }

        // ---- the public entry point ----

        [Fact]
        public void Pipeline_VertexAndEdgeContact_AllOperations()
        {
            var cases = new (string, DMesh3, DMesh3, double[])[] {
                ("vertex", Box(0, 0, 0, 1, 1, 1), Box(1, 1, 1, 2, 2, 2), new[] { 2.0, 0, 1, 1 }),
                ("edge", Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), new[] { 2.0, 0, 1, 1 }),
                ("partial edge", Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0.5, 2, 2, 1.5), new[] { 2.0, 0, 1, 1 }),
                ("face", Box(0, 0, 0, 1, 1, 1), Box(1, 0, 0, 2, 1, 1), new[] { 2.0, 0, 1, 1 }),
                ("nested far", Shift(Box(0, 0, 0, 4, 4, 4), 5e5, 5.6e6, 100), Shift(Box(1, 1, 1, 3, 3, 3), 5e5, 5.6e6, 100), new[] { 64.0, 8, 56, 0 }) };
            foreach ((string name, DMesh3 a, DMesh3 b, double[] v) in cases) {
                var runs = new (Ops, DMesh3, DMesh3, double)[] { (Ops.Union, a, b, v[0]), (Ops.Union, b, a, v[0]), (Ops.Intersection, a, b, v[1]),
                    (Ops.Intersection, b, a, v[1]), (Ops.Difference, a, b, v[2]), (Ops.Difference, b, a, v[3]) };
                foreach ((Ops op, DMesh3 x, DMesh3 y, double volume) in runs) {
                    var p = new SolidBooleanPipeline(x, y, op);
                    Assert.True(p.Compute(), p.Error);
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, p.Status);
                    DMesh3 r = p.Result;
                    string at = $"{name} {op}";
                    Assert.True(Invariance.AllFinite(r), at);
                    double got = r.TriangleCount == 0 ? 0 : Invariance.Volume(r);
                    Assert.True(Math.Abs(got - volume) < 1e-9 * Math.Max(1, volume), $"{at}: volume {got}, expected {volume}");
                    if (r.TriangleCount > 0) {
                        Assert.True(r.IsClosed(), at);
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(r, checkSelfIntersections: false));
                    }
                }
            }
        }

        [Fact]
        public void ComputeTwice_OnOneInstance_AndSerialEqualsParallel()
        {
            DMesh3 a = Box(0, 0, 0, 1, 1, 1), b = Box(1, 1, 1, 2, 2, 2);
            var eb = new ExactMeshBoolean(a, b, Ops.Union);
            Assert.True(eb.Compute(), eb.Error);
            DMesh3 first = new DMesh3(eb.Result);
            Assert.True(eb.Compute(), eb.Error);
            Assert.Equal("", Invariance.Difference(first, eb.Result));
            gParallel.SerialOnThisThread = true;
            try {
                var serial = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(serial.Compute(), serial.Error);
                Assert.Equal("", Invariance.Difference(first, serial.Result));
            } finally { gParallel.SerialOnThisThread = false; }
        }
    }
}
