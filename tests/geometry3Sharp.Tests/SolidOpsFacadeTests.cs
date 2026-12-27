using System;
using System.Collections.Generic;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the safe-by-default <see cref="GeometryResult{T}"/>, <see cref="SolidOps"/>, and <see cref="MeshOps"/> facade:
    /// input immutability, refusal of invalid/unclean inputs, verified success paths, warning surfacing,
    /// Similarity.All() invariance, cancellation, and determinism.
    /// </summary>
    public class SolidOpsFacadeTests
    {
        private sealed class MeshSnapshot
        {
            public readonly int Timestamp;
            public readonly int VertexCount;
            public readonly int TriangleCount;
            public readonly int MaxVertexId;
            public readonly int MaxTriangleId;
            public readonly bool HasNormals;
            public readonly bool HasColors;
            public readonly bool HasUVs;
            public readonly bool HasGroups;
            public readonly Dictionary<int, long[]> Vertices = new Dictionary<int, long[]>();
            public readonly Dictionary<int, Index3i> Triangles = new Dictionary<int, Index3i>();
            public readonly Dictionary<int, int[]> Normals = new Dictionary<int, int[]>();
            public readonly Dictionary<int, int[]> Colors = new Dictionary<int, int[]>();
            public readonly Dictionary<int, int[]> UVs = new Dictionary<int, int[]>();
            public readonly Dictionary<int, int> Groups = new Dictionary<int, int>();

            private MeshSnapshot(DMesh3 m)
            {
                Timestamp = m.Timestamp;
                VertexCount = m.VertexCount;
                TriangleCount = m.TriangleCount;
                MaxVertexId = m.MaxVertexID;
                MaxTriangleId = m.MaxTriangleID;
                HasNormals = m.HasVertexNormals;
                HasColors = m.HasVertexColors;
                HasUVs = m.HasVertexUVs;
                HasGroups = m.HasTriangleGroups;
                foreach (int v in m.VertexIndices())
                {
                    Vector3d p = m.GetVertex(v);
                    Vertices[v] = new[]
                    {
                        BitConverter.DoubleToInt64Bits(p.x),
                        BitConverter.DoubleToInt64Bits(p.y),
                        BitConverter.DoubleToInt64Bits(p.z)
                    };
                    if (HasNormals)
                    {
                        Vector3f n = m.GetVertexNormal(v);
                        Normals[v] = new[] { FloatBits(n.x), FloatBits(n.y), FloatBits(n.z) };
                    }
                    if (HasColors)
                    {
                        Vector3f c = m.GetVertexColor(v);
                        Colors[v] = new[] { FloatBits(c.x), FloatBits(c.y), FloatBits(c.z) };
                    }
                    if (HasUVs)
                    {
                        Vector2f uv = m.GetVertexUV(v);
                        UVs[v] = new[] { FloatBits(uv.x), FloatBits(uv.y) };
                    }
                }
                foreach (int t in m.TriangleIndices())
                {
                    Triangles[t] = m.GetTriangle(t);
                    if (HasGroups)
                        Groups[t] = m.GetTriangleGroup(t);
                }
            }

            public static MeshSnapshot Capture(DMesh3 m) => new MeshSnapshot(m);

            public void AssertMatches(DMesh3 m, string context)
            {
                Assert.True(Timestamp == m.Timestamp, context + ": Timestamp changed");
                Assert.True(VertexCount == m.VertexCount, context + ": VertexCount changed");
                Assert.True(TriangleCount == m.TriangleCount, context + ": TriangleCount changed");
                Assert.True(MaxVertexId == m.MaxVertexID, context + ": MaxVertexID changed");
                Assert.True(MaxTriangleId == m.MaxTriangleID, context + ": MaxTriangleID changed");
                Assert.True(HasNormals == m.HasVertexNormals, context + ": HasVertexNormals changed");
                Assert.True(HasColors == m.HasVertexColors, context + ": HasVertexColors changed");
                Assert.True(HasUVs == m.HasVertexUVs, context + ": HasVertexUVs changed");
                Assert.True(HasGroups == m.HasTriangleGroups, context + ": HasTriangleGroups changed");
                foreach (var kv in Vertices)
                {
                    Assert.True(m.IsVertex(kv.Key), context + ": missing vertex " + kv.Key);
                    Vector3d p = m.GetVertex(kv.Key);
                    Assert.Equal(kv.Value[0], BitConverter.DoubleToInt64Bits(p.x));
                    Assert.Equal(kv.Value[1], BitConverter.DoubleToInt64Bits(p.y));
                    Assert.Equal(kv.Value[2], BitConverter.DoubleToInt64Bits(p.z));
                }
                foreach (var kv in Triangles)
                {
                    Assert.True(m.IsTriangle(kv.Key), context + ": missing triangle " + kv.Key);
                    Assert.Equal(kv.Value, m.GetTriangle(kv.Key));
                }
                if (HasNormals)
                {
                    foreach (var kv in Normals)
                    {
                        Vector3f n = m.GetVertexNormal(kv.Key);
                        Assert.Equal(kv.Value[0], FloatBits(n.x));
                        Assert.Equal(kv.Value[1], FloatBits(n.y));
                        Assert.Equal(kv.Value[2], FloatBits(n.z));
                    }
                }
                if (HasColors)
                {
                    foreach (var kv in Colors)
                    {
                        Vector3f c = m.GetVertexColor(kv.Key);
                        Assert.Equal(kv.Value[0], FloatBits(c.x));
                        Assert.Equal(kv.Value[1], FloatBits(c.y));
                        Assert.Equal(kv.Value[2], FloatBits(c.z));
                    }
                }
                if (HasUVs)
                {
                    foreach (var kv in UVs)
                    {
                        Vector2f uv = m.GetVertexUV(kv.Key);
                        Assert.Equal(kv.Value[0], FloatBits(uv.x));
                        Assert.Equal(kv.Value[1], FloatBits(uv.y));
                    }
                }
                if (HasGroups)
                {
                    foreach (var kv in Groups)
                        Assert.Equal(kv.Value, m.GetTriangleGroup(kv.Key));
                }
            }

            private static int FloatBits(float f) => BitConverter.ToInt32(BitConverter.GetBytes(f), 0);
        }

        private static DMesh3 Box(Vector3d center, double half, int edgeVertices = 3)
        {
            return new GridBox3Generator
            {
                Box = new Box3d(center, new Vector3d(half, half, half)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        private static DMesh3 Sphere(Vector3d center, double radius, int edgeVertices = 5)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube
            {
                Radius = radius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        private static DMesh3 OpenBox(Vector3d center, double half)
        {
            DMesh3 m = Box(center, half, 2);
            int firstTri = -1;
            foreach (int t in m.TriangleIndices()) { firstTri = t; break; }
            m.RemoveTriangle(firstTri);
            return m;
        }

        private static DMesh3 InconsistentBox(Vector3d center, double half)
        {
            DMesh3 m = Box(center, half, 2);
            int firstTri = -1;
            foreach (int t in m.TriangleIndices()) { firstTri = t; break; }
            Index3i tv = m.GetTriangle(firstTri);
            m.RemoveTriangle(firstTri, bRemoveIsolatedVertices: false);
            m.AppendTriangle(tv.a, tv.c, tv.b);
            return m;
        }

        private static DMesh3 InsideOutBox(Vector3d center, double half)
        {
            DMesh3 m = Box(center, half, 2);
            m.ReverseOrientation(false);
            return m;
        }

        private static DMesh3 SelfIntersectingBoxes()
        {
            DMesh3 m = new DMesh3(Box(Vector3d.Zero, 1, 2));
            MeshEditor.Append(m, Box(new Vector3d(0.5, 0, 0), 1, 2));
            return m;
        }

        private static DMesh3 DegenerateSliver()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(2, 0, 0));
            m.AppendTriangle(v0, v1, v2);
            return m;
        }

        private static DMesh3 ClosedBowtie()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(Vector3d.Zero);
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v1, v3);
            m.AppendTriangle(v1, v2, v3);
            m.AppendTriangle(v2, v0, v3);

            int v4 = m.AppendVertex(new Vector3d(-1, 0, 0));
            int v5 = m.AppendVertex(new Vector3d(0, -1, 0));
            int v6 = m.AppendVertex(new Vector3d(0, 0, -1));
            m.AppendTriangle(v0, v4, v5);
            m.AppendTriangle(v0, v5, v6);
            m.AppendTriangle(v5, v4, v6);
            m.AppendTriangle(v4, v0, v6);
            return m;
        }

        private static DMesh3 ClosedDegenerate()
        {
            DMesh3 m = Box(new Vector3d(5, 0, 0), 1, 2);
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(2, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 2, 0));
            int v3 = m.AppendVertex(new Vector3d(1, 0, 0)); // exact midpoint of v0..v1 -> collinear zero-area face
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v1, v3);
            m.AppendTriangle(v1, v2, v3);
            m.AppendTriangle(v2, v0, v3);
            return m;
        }

        private static DMesh3 NonFiniteBox(double badValue)
        {
            DMesh3 m = Box(Vector3d.Zero, 1, 2);
            int v0 = -1;
            foreach (int v in m.VertexIndices()) { v0 = v; break; }
            Vector3d p = m.GetVertex(v0);
            m.SetVertex(v0, new Vector3d(badValue, p.y, p.z));
            return m;
        }

        private static DMesh3 FlatGrid(int n, double size)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    mesh.AppendVertex(new Vector3d(size * i / n, size * j / n, 0));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            return mesh;
        }

        private static void AssertCleanSolid(GeometryResult<DMesh3> result, string label = "")
        {
            Assert.True(result.IsSuccess, label + " failed: " + result.Status + " / " + result.Error);
            Assert.NotNull(result.Value);
            Assert.True(result.Value.TriangleCount > 0, label + " returned empty mesh");
            Assert.True(Invariance.AllFinite(result.Value), label + " has non-finite vertices");
            Assert.True(result.Value.IsClosed(), label + " is not closed");
            Assert.True(result.Value.CheckValidity(false, FailMode.ReturnOnly), label + " failed CheckValidity");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result.Value, checkSelfIntersections: true));
        }

        private static bool NormalsBitEqual(DMesh3 a, DMesh3 b)
        {
            if (a.MaxVertexID != b.MaxVertexID || a.HasVertexNormals != b.HasVertexNormals)
                return false;
            for (int v = 0; v < a.MaxVertexID; ++v)
            {
                if (a.IsVertex(v) != b.IsVertex(v))
                    return false;
                if (a.IsVertex(v))
                {
                    Vector3f na = a.GetVertexNormal(v);
                    Vector3f nb = b.GetVertexNormal(v);
                    if (BitConverter.ToInt32(BitConverter.GetBytes(na.x), 0) != BitConverter.ToInt32(BitConverter.GetBytes(nb.x), 0) ||
                        BitConverter.ToInt32(BitConverter.GetBytes(na.y), 0) != BitConverter.ToInt32(BitConverter.GetBytes(nb.y), 0) ||
                        BitConverter.ToInt32(BitConverter.GetBytes(na.z), 0) != BitConverter.ToInt32(BitConverter.GetBytes(nb.z), 0))
                        return false;
                }
            }
            return true;
        }

        [Fact]
        public void GeometryResult_FactoriesAndValidation()
        {
            var ok = GeometryResult<int>.Ok(42);
            Assert.True(ok.IsSuccess);
            Assert.Equal(GeometryStatus.Success, ok.Status);
            Assert.Equal(42, ok.Value);
            Assert.Equal("", ok.Error);
            Assert.Empty(ok.Warnings);

            var list = new List<string> { "w1" };
            var warned = GeometryResult<int>.OkWithWarnings(7, list);
            list[0] = "mutated";
            Assert.True(warned.IsSuccess);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, warned.Status);
            Assert.Equal("w1", warned.Warnings[0]);

            var noWarn = GeometryResult<int>.OkWithWarnings(7, new string[0]);
            Assert.Equal(GeometryStatus.Success, noWarn.Status);

            var fail = GeometryResult<string>.Fail(GeometryStatus.InvalidInput, "bad", new[] { "note" });
            Assert.False(fail.IsSuccess);
            Assert.Equal(GeometryStatus.InvalidInput, fail.Status);
            Assert.Null(fail.Value);
            Assert.Equal("bad", fail.Error);
            Assert.Single(fail.Warnings);

            Assert.Throws<ArgumentException>(() => GeometryResult<int>.Fail(GeometryStatus.Success, "nope"));
            Assert.Throws<ArgumentException>(() => GeometryResult<int>.Fail(GeometryStatus.SuccessWithWarnings, "nope"));
        }

        [Fact]
        public void AllFacadeMethods_DoNotMutateInputs()
        {
            DMesh3 a = Box(Vector3d.Zero, 1, 3);
            a.EnableVertexColors(new Vector3f(0.2f, 0.4f, 0.6f));
            a.EnableVertexUVs(new Vector2f(0.25f, 0.75f));
            a.EnableTriangleGroups(7);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1, 3);
            DMesh3 c = Box(new Vector3d(0.5, 1, 0), 0.75, 2);
            DMesh3 s = Sphere(Vector3d.Zero, 1, 5);
            DMesh3 broken = InsideOutBox(Vector3d.Zero, 1);
            DMesh3 grid = FlatGrid(4, 2);
            grid.EnableVertexColors(new Vector3f(1f, 0f, 0f));
            grid.EnableVertexUVs(new Vector2f(0.5f, 0.5f));
            grid.EnableTriangleGroups(3);

            var snapA = MeshSnapshot.Capture(a);
            var snapB = MeshSnapshot.Capture(b);
            var snapC = MeshSnapshot.Capture(c);
            var snapS = MeshSnapshot.Capture(s);
            var snapBroken = MeshSnapshot.Capture(broken);
            var snapGrid = MeshSnapshot.Capture(grid);

            AssertCleanSolid(SolidOps.Union(a, b), "Union");
            AssertCleanSolid(SolidOps.Difference(a, b), "Difference");
            AssertCleanSolid(SolidOps.Intersection(a, b), "Intersection");
            AssertCleanSolid(SolidOps.UnionAll(new[] { a, b, c }), "UnionAll");
            AssertCleanSolid(SolidOps.UnionAll(new[] { a }), "UnionAll(single)");
            AssertCleanSolid(SolidOps.Repair(broken, new SolidRepairFacadeOptions { CheckInsideOut = true }), "Repair");
            AssertCleanSolid(SolidOps.Simplify(s, new SolidSimplifyFacadeOptions { TargetTriangleCount = 60 }), "Simplify");
            AssertCleanSolid(SolidOps.Remesh(s, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, Passes = 3 }), "Remesh");
            AssertCleanSolid(SolidOps.Offset(a, 0.25, new SolidOffsetFacadeOptions { RelativeCellSize = 0.5 }), "Offset");
            AssertCleanSolid(SolidOps.Offset(a, 0.0), "Offset(0)");
            AssertCleanSolid(SolidOps.PlaneCut(a, Vector3d.Zero, Vector3d.AxisX), "PlaneCut");

            AssertCleanSolid(MeshOps.Repair(broken, new SolidRepairFacadeOptions { CheckInsideOut = true }), "MeshOps.Repair");
            GeometryResult<DMesh3> openSimp = MeshOps.Simplify(grid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 16 });
            Assert.True(openSimp.IsSuccess, openSimp.Error);
            GeometryResult<DMesh3> normals = MeshOps.ComputeNormals(grid);
            Assert.True(normals.IsSuccess, normals.Error);
            Assert.NotSame(grid, normals.Value);
            GeometryResult<MeshSummary> summary = MeshOps.Measure(a);
            Assert.True(summary.IsSuccess, summary.Error);

            snapA.AssertMatches(a, "a");
            snapB.AssertMatches(b, "b");
            snapC.AssertMatches(c, "c");
            snapS.AssertMatches(s, "s");
            snapBroken.AssertMatches(broken, "broken");
            snapGrid.AssertMatches(grid, "grid");
        }

        [Fact]
        public void InvalidInputs_RefusedSafely()
        {
            DMesh3 valid = Box(Vector3d.Zero, 1, 2);
            DMesh3 empty = new DMesh3();
            DMesh3 nan = NonFiniteBox(double.NaN);
            DMesh3 posInf = NonFiniteBox(double.PositiveInfinity);
            DMesh3 negInf = NonFiniteBox(double.NegativeInfinity);

            // Null meshes / lists / options
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(null, valid).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(valid, null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Difference(null, valid).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Intersection(valid, null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(new DMesh3[0]).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(new DMesh3[] { valid, null }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(null, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(null, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(valid, null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(null, 0.2).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.PlaneCut(null, Vector3d.Zero, Vector3d.AxisX).Status);
            Assert.Equal(GeometryStatus.InvalidInput, MeshOps.Repair(null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, MeshOps.Simplify(null, new SolidSimplifyFacadeOptions { TargetTriangleCount = 8 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, MeshOps.ComputeNormals(null).Status);
            Assert.Equal(GeometryStatus.InvalidInput, MeshOps.Measure(null).Status);

            // Empty meshes
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(empty, valid).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(empty).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(empty, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(empty, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(empty, 0.2).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.PlaneCut(empty, Vector3d.Zero, Vector3d.AxisX).Status);
            Assert.Equal(GeometryStatus.InvalidInput, MeshOps.Simplify(empty, new SolidSimplifyFacadeOptions { TargetTriangleCount = 8 }).Status);

            // Non-finite vertices
            foreach (DMesh3 bad in new[] { nan, posInf, negInf })
            {
                Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(bad, valid).Status);
                Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(bad).Status);
                Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(bad, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12 }).Status);
                Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(bad, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5 }).Status);
                Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(bad, 0.2).Status);
                Assert.Equal(GeometryStatus.InvalidInput, SolidOps.PlaneCut(bad, Vector3d.Zero, Vector3d.AxisX).Status);
                Assert.Equal(GeometryStatus.InvalidInput, MeshOps.ComputeNormals(bad).Status);
                Assert.Equal(GeometryStatus.InvalidInput, MeshOps.Measure(bad).Status);
            }

            // Invalid scalar/option parameters
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, double.NaN).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, double.PositiveInfinity).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, 0.2, new SolidOffsetFacadeOptions { CellSize = 0.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, 0.0, new SolidOffsetFacadeOptions { CellSize = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, 0.0, new SolidOffsetFacadeOptions { CellSize = double.NaN }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, 0.2, new SolidOffsetFacadeOptions { RelativeCellSize = 0.8 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, 0.2, new SolidOffsetFacadeOptions { BandTolerance = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Offset(valid, 0.2, new SolidOffsetFacadeOptions { MaxGridNodes = 0 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.PlaneCut(valid, new Vector3d(double.NaN, 0, 0), Vector3d.AxisX).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.PlaneCut(valid, Vector3d.Zero, Vector3d.Zero).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.PlaneCut(valid, Vector3d.Zero, new Vector3d(double.PositiveInfinity, 0, 0)).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions()).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12, TargetEdgeLength = 0.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 0 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions { MaxDeviationTwoSided = true }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12, MinTriangleQuality = 1.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12, FeatureAngle = 181 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Simplify(valid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12, MaxDeviation = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(valid, new SolidRemeshFacadeOptions { TargetEdgeLength = 0 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(valid, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, Passes = 0 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(valid, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, MinTriangleQuality = 1.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(valid, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, MaxDeviation = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Remesh(valid, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, MaxRerunWork = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(valid, new SolidRepairFacadeOptions { SolidifyResolution = 0 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(valid, new SolidRepairFacadeOptions { MinVolumeIoU = 1.5 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(valid, new SolidRepairFacadeOptions { MinVolumeIoU = -0.1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(valid, new SolidRepairFacadeOptions { WrapRelativeAlpha = 0 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Repair(valid, new SolidRepairFacadeOptions { WrapRelativeOffset = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(valid, valid, new SolidBooleanFacadeOptions { InputGrid = -1 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(valid, valid, new SolidBooleanFacadeOptions { InputGrid = 0.3 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(new[] { valid }, new SolidBooleanFacadeOptions { InputGrid = 0.3 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(new[] { valid }, new SolidBooleanFacadeOptions { BatchUnion = (SolidBooleanPipeline.BatchUnionModes)99 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(new[] { valid }, new SolidBooleanFacadeOptions { AutomaticSteps = (SolidBooleanPipeline.AutomaticStepModes)128 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.UnionAll(new[] { valid }, new SolidBooleanFacadeOptions { Verification = (SolidBooleanPipeline.VerificationModes)256 }).Status);
            Assert.Equal(GeometryStatus.InvalidInput, SolidOps.Union(valid, valid, new SolidBooleanFacadeOptions { SeparateSelfContacts = double.NaN }).Status);
        }

        [Fact]
        public void SolidOps_NonBooleanOps_RefuseDefectiveInputsAndNameRepair()
        {
            DMesh3 open = OpenBox(Vector3d.Zero, 1);
            DMesh3 bowtie = ClosedBowtie();
            DMesh3 degenerate = ClosedDegenerate();
            DMesh3 inconsistent = InconsistentBox(Vector3d.Zero, 1);
            DMesh3 insideOut = InsideOutBox(Vector3d.Zero, 1);
            DMesh3 selfIntersecting = SelfIntersectingBoxes();

            Assert.True(bowtie.IsClosed());
            Assert.True(bowtie.IsBowtieVertex(0));
            Assert.True(degenerate.IsClosed());
            Assert.True(MeshRobustRepair.HasDegenerateTriangles(degenerate));

            var cases = new (string Name, DMesh3 Mesh, string ExpectedToken)[]
            {
                ("open", open, "not closed"),
                ("bowtie", bowtie, "bowtie"),
                ("degenerate", degenerate, "degenerate"),
                ("inconsistent", inconsistent, "inconsistent"),
                ("insideOut", insideOut, "inside-out"),
                ("selfIntersecting", selfIntersecting, "self-intersections")
            };

            foreach (var c in cases)
            {
                GeometryResult<DMesh3> simp = SolidOps.Simplify(c.Mesh, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12 });
                Assert.Equal(GeometryStatus.NotClean, simp.Status);
                Assert.Contains(c.ExpectedToken, simp.Error);
                Assert.Contains("SolidOps.Repair", simp.Error);

                GeometryResult<DMesh3> remesh = SolidOps.Remesh(c.Mesh, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, Passes = 2 });
                Assert.Equal(GeometryStatus.NotClean, remesh.Status);
                Assert.Contains(c.ExpectedToken, remesh.Error);
                Assert.Contains("SolidOps.Repair", remesh.Error);

                GeometryResult<DMesh3> offset = SolidOps.Offset(c.Mesh, 0.2);
                Assert.Equal(GeometryStatus.NotClean, offset.Status);
                Assert.Contains(c.ExpectedToken, offset.Error);
                Assert.Contains("SolidOps.Repair", offset.Error);

                GeometryResult<DMesh3> offsetZero = SolidOps.Offset(c.Mesh, 0.0);
                Assert.Equal(GeometryStatus.NotClean, offsetZero.Status);
                Assert.Contains(c.ExpectedToken, offsetZero.Error);
                Assert.Contains("SolidOps.Repair", offsetZero.Error);

                GeometryResult<DMesh3> cut = SolidOps.PlaneCut(c.Mesh, Vector3d.Zero, Vector3d.AxisX);
                Assert.Equal(GeometryStatus.NotClean, cut.Status);
                Assert.Contains(c.ExpectedToken, cut.Error);
                Assert.Contains("SolidOps.Repair", cut.Error);
            }
        }

        [Fact]
        public void DefaultFacadeOptions_PreserveUnderlyingDefaults()
        {
            AssertAllNullablePropertiesNull(new SolidBooleanFacadeOptions());
            AssertAllNullablePropertiesNull(new SolidRepairFacadeOptions());
            AssertAllNullablePropertiesNull(new SolidSimplifyFacadeOptions());
            AssertAllNullablePropertiesNull(new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5 });
            AssertAllNullablePropertiesNull(new SolidOffsetFacadeOptions());
            AssertAllNullablePropertiesNull(new SolidPlaneCutFacadeOptions());

            DMesh3 box = Box(Vector3d.Zero, 1, 2);

            var pipeline = new SolidBooleanPipeline(new[] { box }, ExactMeshBoolean.Operations.Union);
            var pipelineBefore = SnapshotPublicMembers(pipeline);
            SolidOps.ApplyBooleanOptions(pipeline, new SolidBooleanFacadeOptions());
            AssertPublicMembersUnchanged(pipelineBefore, pipeline, "SolidBooleanPipeline");

            var repair = new MeshRobustRepair(box);
            var repairBefore = SnapshotPublicMembers(repair);
            SolidOps.ApplyRepairOptions(repair, new SolidRepairFacadeOptions());
            AssertPublicMembersUnchanged(repairBefore, repair, "MeshRobustRepair");

            var offset = new MeshOffset(box, 0.25);
            var offsetBefore = SnapshotPublicMembers(offset);
            SolidOps.ApplyOffsetOptions(offset, new SolidOffsetFacadeOptions());
            AssertPublicMembersUnchanged(offsetBefore, offset, "MeshOffset");

            var cut = new SolidPlaneCut(box, Vector3d.Zero, Vector3d.AxisX);
            var cutBefore = SnapshotPublicMembers(cut);
            SolidOps.ApplyPlaneCutOptions(cut, new SolidPlaneCutFacadeOptions());
            AssertPublicMembersUnchanged(cutBefore, cut, "SolidPlaneCut");

            // Reducer defaults PreventSelfIntersections to false; SolidOps.Simplify intentionally enables true when null.
            var reducer = new Reducer(box);
            var reducerBefore = SnapshotPublicMembers(reducer);
            SolidOps.ApplySimplifyOptions(reducer, new SolidSimplifyFacadeOptions());
            Assert.True(reducer.PreventSelfIntersections);
            AssertPublicMembersUnchanged(reducerBefore, reducer, "Reducer", "PreventSelfIntersections");

            var remesher = new Remesher(box);
            var remesherBefore = SnapshotPublicMembers(remesher);
            SolidOps.ApplyRemeshOptions(remesher, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5 });
            AssertPublicMembersUnchanged(remesherBefore, remesher, "Remesher");

            // Explicit MaxDeviation = 0.0 is forwarded faithfully rather than silently ignored (N4).
            reducer.MaxDeviation = 1.0;
            SolidOps.ApplySimplifyOptions(reducer, new SolidSimplifyFacadeOptions { MaxDeviation = 0.0 });
            Assert.Equal(0.0, reducer.MaxDeviation);

            remesher.MaxDeviation = 1.0;
            SolidOps.ApplyRemeshOptions(remesher, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, MaxDeviation = 0.0 });
            Assert.Equal(0.0, remesher.MaxDeviation);
        }

        [Theory]
        [InlineData("Union", "Sound")]
        [InlineData("Union", "Hole")]
        [InlineData("Union", "TurnedTriangle")]
        [InlineData("Union", "InsideOut")]
        [InlineData("Union", "Unrepairable")]
        [InlineData("Difference", "Sound")]
        [InlineData("Difference", "Hole")]
        [InlineData("Difference", "TurnedTriangle")]
        [InlineData("Difference", "InsideOut")]
        [InlineData("Difference", "Unrepairable")]
        [InlineData("Intersection", "Sound")]
        [InlineData("Intersection", "Hole")]
        [InlineData("Intersection", "TurnedTriangle")]
        [InlineData("Intersection", "InsideOut")]
        [InlineData("Intersection", "Unrepairable")]
        [InlineData("UnionAll", "Sound")]
        [InlineData("UnionAll", "Hole")]
        [InlineData("UnionAll", "TurnedTriangle")]
        [InlineData("UnionAll", "InsideOut")]
        [InlineData("UnionAll", "Unrepairable")]
        public void Booleans_ParityWithPipeline_Defaults(string opName, string caseName)
        {
            AssertBooleanParity(opName, caseName, repairOnRefusal: null);
        }

        [Theory]
        [InlineData("Union", "Sound")]
        [InlineData("Union", "Hole")]
        [InlineData("Union", "TurnedTriangle")]
        [InlineData("Union", "InsideOut")]
        [InlineData("Union", "Unrepairable")]
        [InlineData("Difference", "Sound")]
        [InlineData("Difference", "Hole")]
        [InlineData("Difference", "TurnedTriangle")]
        [InlineData("Difference", "InsideOut")]
        [InlineData("Difference", "Unrepairable")]
        [InlineData("Intersection", "Sound")]
        [InlineData("Intersection", "Hole")]
        [InlineData("Intersection", "TurnedTriangle")]
        [InlineData("Intersection", "InsideOut")]
        [InlineData("Intersection", "Unrepairable")]
        [InlineData("UnionAll", "Sound")]
        [InlineData("UnionAll", "Hole")]
        [InlineData("UnionAll", "TurnedTriangle")]
        [InlineData("UnionAll", "InsideOut")]
        [InlineData("UnionAll", "Unrepairable")]
        public void Booleans_ParityWithPipeline_RepairOnRefusalTrue(string opName, string caseName)
        {
            AssertBooleanParity(opName, caseName, repairOnRefusal: true);
        }

        [Fact]
        public void Booleans_RepairOnRefusalFalse_OptsOut()
        {
            DMesh3 valid = Box(new Vector3d(1, 0, 0), 1, 2);
            var strict = new SolidBooleanFacadeOptions { RepairOnRefusal = false };

            foreach (DMesh3 bad in new[] { OpenBox(Vector3d.Zero, 1), InconsistentBox(Vector3d.Zero, 1), InsideOutBox(Vector3d.Zero, 1) })
            {
                Assert.Equal(GeometryStatus.NotClean, SolidOps.Union(bad, valid, strict).Status);
                Assert.Equal(GeometryStatus.NotClean, SolidOps.Difference(bad, valid, strict).Status);
                Assert.Equal(GeometryStatus.NotClean, SolidOps.Intersection(bad, valid, strict).Status);
                Assert.Equal(GeometryStatus.NotClean, SolidOps.UnionAll(new[] { bad, valid }, strict).Status);
            }
        }

        [Fact]
        public void Booleans_RepairOnRefusalTrue_ExercisesRepairAndWarningStatus()
        {
            DMesh3 valid = Box(new Vector3d(1, 0, 0), 1, 2);
            var opts = new SolidBooleanFacadeOptions { RepairOnRefusal = true };

            GeometryResult<DMesh3> holeUnion = SolidOps.Union(OpenBox(Vector3d.Zero, 1), valid, opts);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, holeUnion.Status);
            AssertCleanSolid(holeUnion, "Union(hole, RepairOnRefusal=true)");
            Assert.Contains(holeUnion.Warnings, w => w.Contains("Input 0") && w.Contains("repaired"));

            DMesh3 insideOut = InsideOutBox(Vector3d.Zero, 1);
            var pipe = new SolidBooleanPipeline(new DMesh3(insideOut), new DMesh3(valid), ExactMeshBoolean.Operations.Union)
            {
                RepairOnRefusal = true
            };
            Assert.True(pipe.Compute());
            Assert.True(pipe.Report.TurnedInputs.Count > 0 || pipe.Report.RepairedInputs.Count > 0);

            GeometryResult<DMesh3> insideOutUnion = SolidOps.Union(insideOut, valid, opts);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, insideOutUnion.Status);
            AssertCleanSolid(insideOutUnion, "Union(insideOut, RepairOnRefusal=true)");
            if (pipe.Report.TurnedInputs.Count > 0)
                Assert.Contains(insideOutUnion.Warnings, w => w.Contains("Input 0") && w.Contains("inside-out") && w.Contains("turned outward"));
            else
                Assert.Contains(insideOutUnion.Warnings, w => w.Contains("Input 0") && w.Contains("repaired via"));
        }

        [Fact]
        public void Booleans_BuildBooleanResult_SurfacesRepairedTurnedUnconfirmed()
        {
            DMesh3 a = Box(Vector3d.Zero, 1, 2);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1, 2);
            var opts = new SolidBooleanFacadeOptions();

            // RepairedInputs + TurnedInputs + RepairVolumeNotConfirmed + N5 diagnostics -> SuccessWithWarnings naming each.
            var okPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union)
            {
                Status = SolidBooleanPipeline.PipelineStatus.Success,
                Result = a
            };
            okPipe.Report.ResultKind = SolidBooleanResultKind.Solid;
            okPipe.Report.RepairedInputs.Add(new SolidBooleanInputRepair
            {
                Index = 0,
                Method = "MeshRobustRepair",
                RepairPath = MeshRobustRepair.ResultPaths.ExactResolve,
                WallsAcrossBodies = 3,
                WallsUnderAHole = 4
            });
            okPipe.Report.TurnedInputs.Add(new SolidBooleanTurnedInput
            {
                Index = 1,
                Parts = 1
            });
            okPipe.Report.RepairVolumeNotConfirmed = true;
            okPipe.Report.RepairResultRefused = true;
            okPipe.Report.ThinComponentsKept = 2;
            okPipe.Report.SelfContactMovesRevertedAsWorse = true;

            GeometryResult<DMesh3> okRes = SolidOps.BuildBooleanResult(okPipe, opts, ok: true);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, okRes.Status);
            Assert.Contains(okRes.Warnings, w => w.Contains("Input 0") && w.Contains("MeshRobustRepair") && w.Contains("ExactResolve"));
            Assert.Contains(okRes.Warnings, w => w.Contains("Input 0") && w.Contains("3 wall(s) in several bodies") && w.Contains("4 wall(s) under a hole"));
            Assert.Contains(okRes.Warnings, w => w.Contains("Input 1") && w.Contains("inside-out"));
            Assert.Contains(okRes.Warnings, w => w.Contains("not confirmed"));
            Assert.Contains(okRes.Warnings, w => w.Contains("repaired result was refused"));
            Assert.Contains(okRes.Warnings, w => w.Contains("2 thin component(s)"));
            Assert.Contains(okRes.Warnings, w => w.Contains("reverted"));

            // Repair TopologyChanged warning (N5).
            var repairProbe = new MeshRobustRepair(a)
            {
                TopologyChanged = true,
                GenusBefore = 0,
                GenusAfter = 1
            };
            List<string> repairWarnings = SolidOps.CollectRepairWarnings(repairProbe);
            Assert.Contains(repairWarnings, w => w.Contains("topology") && w.Contains("0") && w.Contains("1"));

            // Ambiguous TurnedInput with Parts == 0 still emits a warning naming the input.
            var ambPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union)
            {
                Status = SolidBooleanPipeline.PipelineStatus.Success,
                Result = a
            };
            ambPipe.Report.ResultKind = SolidBooleanResultKind.Solid;
            ambPipe.Report.TurnedInputs.Add(new SolidBooleanTurnedInput
            {
                Index = 0,
                Parts = 0,
                UnclearParts = 2
            });
            GeometryResult<DMesh3> ambRes = SolidOps.BuildBooleanResult(ambPipe, opts, ok: true);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, ambRes.Status);
            Assert.Contains(ambRes.Warnings, w => w.Contains("Input 0") && w.Contains("ambiguous"));

            // Refused pipeline run with Report.UnconfirmedResult != null hints to re-run with SolidBooleanPipeline directly (N6).
            var refusedPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union)
            {
                Status = SolidBooleanPipeline.PipelineStatus.OpenInput,
                Error = "input 0 is not closed"
            };
            refusedPipe.Report.UnconfirmedResult = a;
            GeometryResult<DMesh3> refusedRes = SolidOps.BuildBooleanResult(refusedPipe, opts, ok: false);
            Assert.Equal(GeometryStatus.NotClean, refusedRes.Status);
            Assert.Null(refusedRes.Value);
            Assert.Contains("re-run", refusedRes.Error);
            Assert.Contains("SolidBooleanPipeline", refusedRes.Error);
            Assert.Contains("Report.UnconfirmedResult", refusedRes.Error);

            // SolidNotClean refusal with Report.UnconfirmedResult != null also hints to re-run with SolidBooleanPipeline directly.
            var notCleanPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union)
            {
                Status = SolidBooleanPipeline.PipelineStatus.Success,
                Result = a
            };
            notCleanPipe.Report.ResultKind = SolidBooleanResultKind.SolidNotClean;
            notCleanPipe.Report.NotCleanReason = "self-intersections";
            notCleanPipe.Report.UnconfirmedResult = a;
            GeometryResult<DMesh3> notCleanRes = SolidOps.BuildBooleanResult(notCleanPipe, opts, ok: true);
            Assert.Equal(GeometryStatus.NotClean, notCleanRes.Status);
            Assert.Contains("re-run", notCleanRes.Error);
            Assert.Contains("SolidBooleanPipeline", notCleanRes.Error);
            Assert.Contains("Report.UnconfirmedResult", notCleanRes.Error);
        }

        private static void AssertAllNullablePropertiesNull(object options)
        {
            foreach (PropertyInfo prop in options.GetType().GetProperties(BindingFlags.Public | BindingFlags.Instance))
            {
                if (Nullable.GetUnderlyingType(prop.PropertyType) != null)
                {
                    object val = prop.GetValue(options, null);
                    Assert.True(val == null, options.GetType().Name + "." + prop.Name + " must default to null, got " + val);
                }
            }
        }

        private static Dictionary<string, object> SnapshotPublicMembers(object target)
        {
            var values = new Dictionary<string, object>();
            Type t = target.GetType();
            foreach (FieldInfo f in t.GetFields(BindingFlags.Public | BindingFlags.Instance))
                values["F:" + f.Name] = f.GetValue(target);
            foreach (PropertyInfo p in t.GetProperties(BindingFlags.Public | BindingFlags.Instance))
            {
                if (p.CanRead && p.CanWrite && p.GetIndexParameters().Length == 0)
                    values["P:" + p.Name] = p.GetValue(target, null);
            }
            return values;
        }

        private static void AssertPublicMembersUnchanged(
            Dictionary<string, object> before,
            object target,
            string typeName,
            string ignoredName = null)
        {
            Type t = target.GetType();
            foreach (FieldInfo f in t.GetFields(BindingFlags.Public | BindingFlags.Instance))
            {
                if (f.Name == ignoredName)
                    continue;
                AssertMemberEqual(before["F:" + f.Name], f.GetValue(target), typeName + "." + f.Name);
            }
            foreach (PropertyInfo p in t.GetProperties(BindingFlags.Public | BindingFlags.Instance))
            {
                if (!p.CanRead || !p.CanWrite || p.GetIndexParameters().Length != 0 || p.Name == ignoredName)
                    continue;
                AssertMemberEqual(before["P:" + p.Name], p.GetValue(target, null), typeName + "." + p.Name);
            }
        }

        private static void AssertMemberEqual(object expected, object actual, string label)
        {
            if (expected is double ed && actual is double ad)
            {
                Assert.True(
                    BitConverter.DoubleToInt64Bits(ed) == BitConverter.DoubleToInt64Bits(ad),
                    label + " changed: " + ed + " -> " + ad);
            }
            else if (expected == null || actual == null)
            {
                Assert.True(expected == null && actual == null, label + " changed nullness");
            }
            else if (expected.GetType().IsValueType || expected is string)
            {
                Assert.True(expected.Equals(actual), label + " changed: " + expected + " -> " + actual);
            }
            else
            {
                Assert.True(ReferenceEquals(expected, actual), label + " reference changed");
            }
        }

        private static DMesh3[] BuildBooleanInputs(string opName, string caseName)
        {
            DMesh3 first;
            switch (caseName)
            {
                case "Sound":
                    first = Box(Vector3d.Zero, 1, 2);
                    break;
                case "Hole":
                    first = OpenBox(Vector3d.Zero, 1);
                    break;
                case "TurnedTriangle":
                    first = InconsistentBox(Vector3d.Zero, 1);
                    break;
                case "InsideOut":
                    first = InsideOutBox(Vector3d.Zero, 1);
                    break;
                case "Unrepairable":
                    first = DegenerateSliver();
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(caseName), caseName);
            }

            DMesh3 second = Box(new Vector3d(1, 0, 0), 1, 2);
            if (opName == "UnionAll")
                return new[] { first, second, Box(new Vector3d(2, 0, 0), 1, 2) };
            return new[] { first, second };
        }

        private static void AssertBooleanParity(string opName, string caseName, bool? repairOnRefusal)
        {
            string ctx = opName + "/" + caseName + "/RepairOnRefusal=" + (repairOnRefusal.HasValue ? repairOnRefusal.Value.ToString() : "default");

            DMesh3[] facadeInputs = BuildBooleanInputs(opName, caseName);
            var snapshots = new MeshSnapshot[facadeInputs.Length];
            for (int i = 0; i < facadeInputs.Length; ++i)
                snapshots[i] = MeshSnapshot.Capture(facadeInputs[i]);

            DMesh3[] pipeInputs = BuildBooleanInputs(opName, caseName);
            ExactMeshBoolean.Operations pipeOp = opName == "Difference"
                ? ExactMeshBoolean.Operations.Difference
                : opName == "Intersection"
                    ? ExactMeshBoolean.Operations.Intersection
                    : ExactMeshBoolean.Operations.Union;

            var pipeline = new SolidBooleanPipeline(pipeInputs, pipeOp);
            if (repairOnRefusal.HasValue)
                pipeline.RepairOnRefusal = repairOnRefusal.Value;
            bool pipeOk = pipeline.Compute();

            SolidBooleanFacadeOptions opts = repairOnRefusal.HasValue
                ? new SolidBooleanFacadeOptions { RepairOnRefusal = repairOnRefusal.Value }
                : null;
            GeometryResult<DMesh3> res;
            switch (opName)
            {
                case "Union":
                    res = SolidOps.Union(facadeInputs[0], facadeInputs[1], opts);
                    break;
                case "Difference":
                    res = SolidOps.Difference(facadeInputs[0], facadeInputs[1], opts);
                    break;
                case "Intersection":
                    res = SolidOps.Intersection(facadeInputs[0], facadeInputs[1], opts);
                    break;
                case "UnionAll":
                    res = SolidOps.UnionAll(facadeInputs, opts);
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(opName), opName);
            }

            for (int i = 0; i < facadeInputs.Length; ++i)
                snapshots[i].AssertMatches(facadeInputs[i], ctx + " input " + i);

            SolidBooleanReport report = pipeline.Report;
            if (!pipeOk || pipeline.Status != SolidBooleanPipeline.PipelineStatus.Success)
            {
                Assert.False(res.IsSuccess, ctx + ": facade succeeded while pipeline failed with " + pipeline.Status);
                Assert.Null(res.Value);
                GeometryStatus expectedStatus =
                    pipeline.Status == SolidBooleanPipeline.PipelineStatus.InvalidInput ||
                    pipeline.Status == SolidBooleanPipeline.PipelineStatus.ThinInput ||
                    pipeline.Status == SolidBooleanPipeline.PipelineStatus.DoubledInput
                        ? GeometryStatus.InvalidInput
                        : pipeline.Status == SolidBooleanPipeline.PipelineStatus.OpenInput ||
                          pipeline.Status == SolidBooleanPipeline.PipelineStatus.InconsistentOrientation ||
                          pipeline.Status == SolidBooleanPipeline.PipelineStatus.InsideOutInput
                            ? GeometryStatus.NotClean
                            : GeometryStatus.OperationFailed;
                Assert.Equal(expectedStatus, res.Status);
                if (report.UnconfirmedResult != null)
                {
                    Assert.Contains("re-run", res.Error);
                    Assert.Contains("SolidBooleanPipeline", res.Error);
                    Assert.Contains("Report.UnconfirmedResult", res.Error);
                }
                return;
            }

            if (report.ResultKind == SolidBooleanResultKind.SolidNotClean)
            {
                Assert.Equal(GeometryStatus.NotClean, res.Status);
                Assert.Null(res.Value);
                if (report.UnconfirmedResult != null)
                {
                    Assert.Contains("re-run", res.Error);
                    Assert.Contains("SolidBooleanPipeline", res.Error);
                    Assert.Contains("Report.UnconfirmedResult", res.Error);
                }
                return;
            }

            Assert.True(res.IsSuccess, ctx + ": facade failed: " + res.Status + " / " + res.Error);
            Assert.NotNull(res.Value);

            double expectedVol = pipeline.Result.TriangleCount == 0 ? 0.0 : Invariance.Volume(pipeline.Result);
            double actualVol = res.Value.TriangleCount == 0 ? 0.0 : Invariance.Volume(res.Value);
            Assert.True(Math.Abs(actualVol - expectedVol) <= 1e-9, ctx + ": volume mismatch " + actualVol + " vs " + expectedVol);

            if (report.ResultKind == SolidBooleanResultKind.Solid)
                AssertCleanSolid(res, ctx);

            bool expectWarnings =
                report.ResultKind == SolidBooleanResultKind.SolidWithContacts ||
                report.ResultKind == SolidBooleanResultKind.EmptyAfterRounding ||
                report.RepairedInputs.Count > 0 ||
                report.TurnedInputs.Count > 0 ||
                report.LeftOutParts.Count > 0 ||
                report.LeftOutVolumeShare > 0 ||
                report.RepairLostParts > 0 ||
                (MathUtil.IsFinite(report.RepairResultError) && report.RepairResultError > 0) ||
                report.InputSnappedVertices > 0 ||
                report.InputsUsedUnsnapped.Count > 0 ||
                report.RoundingRemoved.Count > 0 ||
                report.DroppedInsideOutComponents.Count > 0 ||
                report.RemovedThinSolids.Count > 0 ||
                report.ThinInputs.Count > 0 ||
                report.InputsWithWindingOutsideZeroOne.Count > 0 ||
                report.InputsWithFilledHollows.Count > 0 ||
                report.InsideOutCells > 0 ||
                report.InsideOutUndecided > 0 ||
                report.RepairVolumeNotConfirmed ||
                report.RepairResultRefused ||
                report.ThinComponentsKept > 0 ||
                report.InputDegenerateKept > 0 ||
                report.InventedTriangles > 0 ||
                report.SelfContactMovesRevertedAsWorse ||
                report.ClosedOpeningNotConfirmed ||
                (report.SheetExtensions != null && report.SheetExtensions.Exists(x => x.InResult)) ||
                (report.DoubledInputs != null && report.DoubledInputs.Exists(d => d.Parts > 0 || d.OpenParts > 0 || d.UnclearSides || d.NestedParts > 0));

            Assert.Equal(expectWarnings ? GeometryStatus.SuccessWithWarnings : GeometryStatus.Success, res.Status);

            foreach (SolidBooleanInputRepair r in report.RepairedInputs)
            {
                Assert.Contains(
                    res.Warnings,
                    w => w.Contains("Input " + r.Index) &&
                         (string.IsNullOrEmpty(r.Method) || w.Contains(r.Method)) &&
                         (r.RepairPath == MeshRobustRepair.ResultPaths.None || w.Contains(r.RepairPath.ToString())));
            }
            foreach (SolidBooleanTurnedInput t in report.TurnedInputs)
                Assert.Contains(res.Warnings, w => w.Contains("Input " + t.Index));
            foreach (SolidBooleanLeftOutPart p in report.LeftOutParts)
                Assert.Contains(res.Warnings, w => w.Contains("Input " + p.Index) && w.Contains("left out"));
            if (report.RepairLostParts > 0)
                Assert.Contains(res.Warnings, w => w.Contains("lost " + report.RepairLostParts));
            if (report.RepairVolumeNotConfirmed)
                Assert.Contains(res.Warnings, w => w.Contains("not confirmed"));
        }

        [Fact]
        public void Booleans_TwoSidedTriangleAndLooseTriangle_WarnLeftOutParts()
        {
            // Reproducer from review: closed box plus a triangle away from it stored with both windings
            // (a zero-thickness part; input 0 is winding-closed so no repair runs, yet the pipeline drops it in LeftOutParts).
            DMesh3 boxWithTwoSidedTri = Box(Vector3d.Zero, 1, 2);
            Vector3d p0 = new Vector3d(5, 0, 0);
            Vector3d p1 = new Vector3d(6, 0, 0);
            Vector3d p2 = new Vector3d(5, 1, 0);
            int a0 = boxWithTwoSidedTri.AppendVertex(p0);
            int a1 = boxWithTwoSidedTri.AppendVertex(p1);
            int a2 = boxWithTwoSidedTri.AppendVertex(p2);
            boxWithTwoSidedTri.AppendTriangle(a0, a1, a2);
            int b0 = boxWithTwoSidedTri.AppendVertex(p0);
            int b1 = boxWithTwoSidedTri.AppendVertex(p1);
            int b2 = boxWithTwoSidedTri.AppendVertex(p2);
            boxWithTwoSidedTri.AppendTriangle(b0, b2, b1);

            DMesh3 boxB = Box(new Vector3d(1, 0, 0), 1, 2);
            MeshSnapshot snapA = MeshSnapshot.Capture(boxWithTwoSidedTri);
            MeshSnapshot snapB = MeshSnapshot.Capture(boxB);

            var pipe = new SolidBooleanPipeline(new DMesh3(boxWithTwoSidedTri), new DMesh3(boxB), ExactMeshBoolean.Operations.Union);
            Assert.True(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipe.Status);
            Assert.Empty(pipe.Report.RepairedInputs);
            SolidBooleanLeftOutPart dropped = Assert.Single(pipe.Report.LeftOutParts);
            Assert.Equal(0, dropped.Index);

            GeometryResult<DMesh3> res = SolidOps.Union(boxWithTwoSidedTri, boxB);
            snapA.AssertMatches(boxWithTwoSidedTri, "Union(two-sided triangle) input 0");
            snapB.AssertMatches(boxB, "Union(two-sided triangle) input 1");
            Assert.Equal(GeometryStatus.SuccessWithWarnings, res.Status);
            AssertCleanSolid(res, "Union(two-sided triangle)");
            Assert.Equal(12.0, Invariance.Volume(res.Value), 6);
            Assert.Contains(res.Warnings, w => w.Contains("Input 0") && w.Contains("1 part(s)") && w.Contains("left out"));

            // Closed box plus one loose open triangle away from it under RepairOnRefusal = true:
            // facade must warn both that input 0 was repaired and that part(s) were left out.
            DMesh3 boxWithLooseTri = Box(Vector3d.Zero, 1, 2);
            int l0 = boxWithLooseTri.AppendVertex(p0);
            int l1 = boxWithLooseTri.AppendVertex(p1);
            int l2 = boxWithLooseTri.AppendVertex(p2);
            boxWithLooseTri.AppendTriangle(l0, l1, l2);

            GeometryResult<DMesh3> looseRes = SolidOps.Union(
                boxWithLooseTri,
                boxB,
                new SolidBooleanFacadeOptions { RepairOnRefusal = true });
            Assert.Equal(GeometryStatus.SuccessWithWarnings, looseRes.Status);
            AssertCleanSolid(looseRes, "Union(loose triangle, RepairOnRefusal=true)");
            Assert.Contains(looseRes.Warnings, w => w.Contains("Input 0") && w.Contains("repaired"));
            Assert.Contains(looseRes.Warnings, w => w.Contains("Input 0") && w.Contains("left out"));
        }

        [Fact]
        public void Booleans_BuildBooleanResult_SurfacesAllPipelineLossFields()
        {
            DMesh3 a = Box(Vector3d.Zero, 1, 2);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1, 2);
            var opts = new SolidBooleanFacadeOptions();

            // Clean default report must produce plain Success with zero warnings.
            var cleanPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union)
            {
                Status = SolidBooleanPipeline.PipelineStatus.Success,
                Result = a
            };
            cleanPipe.Report.ResultKind = SolidBooleanResultKind.Solid;
            cleanPipe.Report.SheetExtensions.Add(new SolidBooleanSheetExtension { Input = 1, Applied = true, InResult = false, AddedTriangles = 4 });
            GeometryResult<DMesh3> cleanRes = SolidOps.BuildBooleanResult(cleanPipe, opts, ok: true);
            Assert.Equal(GeometryStatus.Success, cleanRes.Status);
            Assert.Empty(cleanRes.Warnings);

            // Populate every loss / alteration diagnostic on SolidBooleanReport and confirm each reaches Warnings.
            var lossPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union)
            {
                Status = SolidBooleanPipeline.PipelineStatus.Success,
                Result = a
            };
            lossPipe.Report.ResultKind = SolidBooleanResultKind.Solid;
            lossPipe.Report.LeftOutParts.Add(new SolidBooleanLeftOutPart { Index = 1, Triangles = 3 });
            lossPipe.Report.LeftOutParts.Add(new SolidBooleanLeftOutPart { Index = 0, Triangles = 2 });
            lossPipe.Report.LeftOutParts.Add(new SolidBooleanLeftOutPart { Index = 0, Triangles = 4 });
            lossPipe.Report.LeftOutVolumeShare = 0.05;
            lossPipe.Report.RepairLostParts = 2;
            lossPipe.Report.RepairResultError = 0.025;
            lossPipe.Report.ThinInputs.Add(new SolidBooleanThinInput { Index = 1, Thickness = 1e-6, Closed = true });
            lossPipe.Report.InputDegenerateKept = 3;
            lossPipe.Report.InsideOutCells = 1;
            lossPipe.Report.InsideOutUndecided = 2;
            lossPipe.Report.SheetExtensions.Add(new SolidBooleanSheetExtension { Input = 1, Applied = true, InResult = true, AddedTriangles = 6 });
            lossPipe.Report.InventedTriangles = 5;
            lossPipe.Report.InventedSurfaceShare = 0.01;
            lossPipe.Report.DoubledInputs.Add(new SolidBooleanDoubledInput { Index = 0, Parts = 0, OpenParts = 1 });
            lossPipe.Report.ClosedOpeningNotConfirmed = true;
            lossPipe.Report.ClosedOpeningVolumeShare = 0.04;

            GeometryResult<DMesh3> lossRes = SolidOps.BuildBooleanResult(lossPipe, opts, ok: true);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, lossRes.Status);
            Assert.Contains(lossRes.Warnings, w => w.Contains("Input 0") && w.Contains("2 part(s)") && w.Contains("6 triangle(s)") && w.Contains("left out"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("Input 1") && w.Contains("1 part(s)") && w.Contains("3 triangle(s)") && w.Contains("left out"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("Left-out input parts") && w.Contains("5%"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("lost 2 part(s)"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("RepairResultError") && w.Contains("2.5%"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("thinner than MinThickness") && w.Contains("1"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("3 degenerate input triangle(s)"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("1 inside-out component(s)"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("2 component(s)") && w.Contains("could not be decided"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("Sheet input 1") && w.Contains("6 triangle(s)"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("5 triangle(s)") && w.Contains("InventedSurfaceShare"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("Input 0") && w.Contains("OpenParts=1"));
            Assert.Contains(lossRes.Warnings, w => w.Contains("ClosedOpeningVolumeShare") && w.Contains("4%"));

            // Empty result with positive-infinity LeftOutVolumeShare emits finite-free empty-result warning.
            var emptyLeftOutPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Intersection)
            {
                Status = SolidBooleanPipeline.PipelineStatus.Success,
                Result = new DMesh3()
            };
            emptyLeftOutPipe.Report.ResultKind = SolidBooleanResultKind.EmptyExact;
            emptyLeftOutPipe.Report.LeftOutParts.Add(new SolidBooleanLeftOutPart { Index = 0, Triangles = 2 });
            emptyLeftOutPipe.Report.LeftOutVolumeShare = double.PositiveInfinity;
            GeometryResult<DMesh3> emptyLeftOutRes = SolidOps.BuildBooleanResult(emptyLeftOutPipe, opts, ok: true);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, emptyLeftOutRes.Status);
            Assert.Contains(emptyLeftOutRes.Warnings, w => w.Contains("Input 0") && w.Contains("left out"));
            Assert.Contains(emptyLeftOutRes.Warnings, w => w.Contains("result is empty"));
        }

        [Fact]
        public void Booleans_VolumesContactsAndEmptyResults()
        {
            DMesh3 a = Box(new Vector3d(0, 0, 0), 1, 3);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1, 3);
            DMesh3 c = Box(new Vector3d(2, 0, 0), 1, 3);

            GeometryResult<DMesh3> u = SolidOps.Union(a, b);
            AssertCleanSolid(u, "Union");
            Assert.Equal(12.0, Invariance.Volume(u.Value), 6);

            GeometryResult<DMesh3> d = SolidOps.Difference(a, b);
            AssertCleanSolid(d, "Difference");
            Assert.Equal(4.0, Invariance.Volume(d.Value), 6);

            GeometryResult<DMesh3> i = SolidOps.Intersection(a, b);
            AssertCleanSolid(i, "Intersection");
            Assert.Equal(4.0, Invariance.Volume(i.Value), 6);

            GeometryResult<DMesh3> ua = SolidOps.UnionAll(new[] { a, b, c });
            AssertCleanSolid(ua, "UnionAll");
            Assert.Equal(16.0, Invariance.Volume(ua.Value), 6);

            // Duplicate reference in UnionAll preserves immutability and returns exact single-box volume.
            GeometryResult<DMesh3> dup = SolidOps.UnionAll(new[] { a, a });
            AssertCleanSolid(dup, "UnionAll(dup)");
            Assert.Equal(8.0, Invariance.Volume(dup.Value), 6);

            // Disjoint intersection yields empty success result.
            DMesh3 far = Box(new Vector3d(10, 0, 0), 1, 2);
            GeometryResult<DMesh3> emptyInter = SolidOps.Intersection(a, far);
            Assert.True(emptyInter.IsSuccess);
            Assert.NotNull(emptyInter.Value);
            Assert.Equal(0, emptyInter.Value.TriangleCount);

            // Edge-touching solids yield contacts warning when allowed, NotClean when rejected.
            DMesh3 touch = Box(new Vector3d(2, 2, 0), 1, 2);
            GeometryResult<DMesh3> touchAllowed = SolidOps.Union(a, touch, new SolidBooleanFacadeOptions { AllowContacts = true });
            Assert.True(touchAllowed.IsSuccess, touchAllowed.Error);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, touchAllowed.Status);
            Assert.NotEmpty(touchAllowed.Warnings);

            GeometryResult<DMesh3> touchRejected = SolidOps.Union(a, touch, new SolidBooleanFacadeOptions { AllowContacts = false });
            Assert.Equal(GeometryStatus.NotClean, touchRejected.Status);
            Assert.Null(touchRejected.Value);

            // Single-element UnionAll on a mesh with edge-touching boxes matches binary Union behavior.
            DMesh3 twoTouching = new DMesh3(Box(new Vector3d(0, 0, 0), 1, 2));
            MeshEditor.Append(twoTouching, touch);
            GeometryResult<DMesh3> singleTouchAllowed = SolidOps.UnionAll(new[] { twoTouching }, new SolidBooleanFacadeOptions { AllowContacts = true });
            Assert.True(singleTouchAllowed.IsSuccess, singleTouchAllowed.Error);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, singleTouchAllowed.Status);
            Assert.NotEmpty(singleTouchAllowed.Warnings);

            GeometryResult<DMesh3> singleTouchRejected = SolidOps.UnionAll(new[] { twoTouching }, new SolidBooleanFacadeOptions { AllowContacts = false });
            Assert.Equal(GeometryStatus.NotClean, singleTouchRejected.Status);
            Assert.Null(singleTouchRejected.Value);
        }

        [Fact]
        public void Repair_FixesBrokenMeshAndSurfacesWarnings()
        {
            // Inside-out box with CheckInsideOut = true must succeed with warning and produce outward clean solid.
            DMesh3 insideOut = InsideOutBox(Vector3d.Zero, 1);
            GeometryResult<DMesh3> fixedReversed = SolidOps.Repair(insideOut, new SolidRepairFacadeOptions { CheckInsideOut = true });
            Assert.Equal(GeometryStatus.SuccessWithWarnings, fixedReversed.Status);
            Assert.NotEmpty(fixedReversed.Warnings);
            AssertCleanSolid(fixedReversed, "Repair(insideOut)");
            Assert.Equal(8.0, Invariance.Volume(fixedReversed.Value), 6);

            // Open box with a missing triangle is closed cleanly.
            DMesh3 open = OpenBox(Vector3d.Zero, 1);
            GeometryResult<DMesh3> fixedOpen = SolidOps.Repair(open);
            AssertCleanSolid(fixedOpen, "Repair(open)");
            Assert.Equal(8.0, Invariance.Volume(fixedOpen.Value), 5);

            // Self-overlapping two boxes in one mesh must resolve or solidify cleanly and remain manifold.
            DMesh3 overlap = new DMesh3(Box(Vector3d.Zero, 1, 2));
            DMesh3 second = Box(new Vector3d(0.5, 0, 0), 1, 2);
            MeshEditor.Append(overlap, second);
            GeometryResult<DMesh3> fixedOverlap = SolidOps.Repair(overlap, new SolidRepairFacadeOptions { SolidifyResolution = 32 });
            AssertCleanSolid(fixedOverlap, "Repair(overlap)");
            Assert.True(Invariance.Volume(fixedOverlap.Value) > 8.0);
        }

        [Fact]
        public void SimplifyAndRemesh_KeepResultClean()
        {
            DMesh3 sphere = Sphere(Vector3d.Zero, 1, 6);
            int origTris = sphere.TriangleCount;

            GeometryResult<DMesh3> simpCount = SolidOps.Simplify(
                sphere,
                new SolidSimplifyFacadeOptions { TargetTriangleCount = origTris / 2, PreventSelfIntersections = true });
            AssertCleanSolid(simpCount, "Simplify(count)");
            Assert.True(simpCount.Value.TriangleCount < origTris);

            GeometryResult<DMesh3> simpDev = SolidOps.Simplify(
                sphere,
                new SolidSimplifyFacadeOptions { MaxDeviation = 0.05, MaxDeviationTwoSided = true, PreventSelfIntersections = true });
            AssertCleanSolid(simpDev, "Simplify(dev)");
            Assert.True(simpDev.Value.TriangleCount < origTris);

            GeometryResult<DMesh3> simpEdge = SolidOps.Simplify(
                sphere,
                new SolidSimplifyFacadeOptions { TargetEdgeLength = 0.5, PreventSelfIntersections = true });
            AssertCleanSolid(simpEdge, "Simplify(edge)");

            // Open grid simplified with MeshOps stays valid, finite, and open with reduced triangles.
            DMesh3 grid = FlatGrid(8, 4);
            GeometryResult<DMesh3> openSimp = MeshOps.Simplify(grid, new SolidSimplifyFacadeOptions { TargetTriangleCount = 40 });
            Assert.True(openSimp.IsSuccess, openSimp.Error);
            Assert.NotNull(openSimp.Value);
            Assert.True(Invariance.AllFinite(openSimp.Value));
            Assert.True(openSimp.Value.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(openSimp.Value.TriangleCount < grid.TriangleCount);
            Assert.False(openSimp.Value.IsClosed());
            Assert.False(MeshRepairMetrics.HasSelfIntersections(openSimp.Value));

            // Guarded remesh keeps sphere closed, manifold, finite, and near original volume.
            GeometryResult<DMesh3> remeshed = SolidOps.Remesh(
                sphere,
                new SolidRemeshFacadeOptions { TargetEdgeLength = 0.4, Passes = 5, ProjectToInput = true });
            AssertCleanSolid(remeshed, "Remesh");
            double volRatio = Invariance.Volume(remeshed.Value) / Invariance.Volume(sphere);
            Assert.InRange(volRatio, 0.9, 1.1);

            // Folded thin tube triggers GuardedRemesh rerun when self-intersections appear without the guard.
            DMesh3 tube = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);
            GeometryResult<DMesh3> tubeGuarded = SolidOps.Remesh(
                tube,
                new SolidRemeshFacadeOptions { TargetEdgeLength = 0.8, Passes = 20, ProjectToInput = true });
            AssertCleanSolid(tubeGuarded, "Remesh(tube guarded)");

            // Budget-capped rerun on the same folding tube refuses to claim clean success.
            GeometryResult<DMesh3> tubeCapped = SolidOps.Remesh(
                tube,
                new SolidRemeshFacadeOptions { TargetEdgeLength = 0.8, Passes = 20, ProjectToInput = true, MaxRerunWork = 1 });
            Assert.Equal(GeometryStatus.NotClean, tubeCapped.Status);
            Assert.Contains(tubeCapped.Warnings, w => w.Contains("MaxRerunWork"));
        }

        [Fact]
        public void OffsetAndPlaneCut_ProduceValidSolids()
        {
            DMesh3 box = Box(Vector3d.Zero, 1, 2);

            // Distance 0 strips unused vertices and warns when a positive CellSize is ignored.
            DMesh3 boxWithOutlier = new DMesh3(box);
            boxWithOutlier.AppendVertex(new Vector3d(100, 100, 100));
            GeometryResult<DMesh3> zero = SolidOps.Offset(boxWithOutlier, 0.0);
            AssertCleanSolid(zero, "Offset(0)");
            Assert.Equal(box.VertexCount, zero.Value.VertexCount);
            Assert.Equal(8.0, Invariance.Volume(zero.Value), 12);

            GeometryResult<DMesh3> zeroCellWarn = SolidOps.Offset(box, 0.0, new SolidOffsetFacadeOptions { CellSize = 0.25 });
            Assert.Equal(GeometryStatus.SuccessWithWarnings, zeroCellWarn.Status);
            Assert.Contains(zeroCellWarn.Warnings, w => w.Contains("CellSize"));
            AssertCleanSolid(zeroCellWarn, "Offset(0, CellSize)");

            // Analytical +0.5 offset of [-1,1]^3 is ~25.24; -0.25 inset is 1.5^3 = 3.375.
            GeometryResult<DMesh3> grow = SolidOps.Offset(box, 0.5, new SolidOffsetFacadeOptions { RelativeCellSize = 0.5 });
            AssertCleanSolid(grow, "Offset(+0.5)");
            Assert.InRange(Invariance.Volume(grow.Value), 23.0, 27.0);

            GeometryResult<DMesh3> shrink = SolidOps.Offset(box, -0.25, new SolidOffsetFacadeOptions { RelativeCellSize = 0.5 });
            AssertCleanSolid(shrink, "Offset(-0.25)");
            Assert.InRange(Invariance.Volume(shrink.Value), 2.8, 4.0);

            GeometryResult<DMesh3> gone = SolidOps.Offset(box, -2.0, new SolidOffsetFacadeOptions { RelativeCellSize = 0.5 });
            Assert.Equal(GeometryStatus.SuccessWithWarnings, gone.Status);
            Assert.NotNull(gone.Value);
            Assert.Equal(0, gone.Value.TriangleCount);

            GeometryResult<DMesh3> cut = SolidOps.PlaneCut(box, Vector3d.Zero, Vector3d.AxisX, new SolidPlaneCutFacadeOptions { TagCutFaces = true });
            AssertCleanSolid(cut, "PlaneCut");
            Assert.Equal(4.0, Invariance.Volume(cut.Value), 6);
            Assert.True(cut.Value.HasTriangleGroups);

            GeometryResult<DMesh3> emptyCut = SolidOps.PlaneCut(box, new Vector3d(-5, 0, 0), Vector3d.AxisX);
            Assert.True(emptyCut.IsSuccess, emptyCut.Error);
            Assert.NotNull(emptyCut.Value);
            Assert.Equal(0, emptyCut.Value.TriangleCount);

            // Nested same-orientation shells force SolidPlaneCut onto its exact boolean fallback (IsExact warning).
            DMesh3 nested = new DMesh3(Box(Vector3d.Zero, 2, 2));
            MeshEditor.Append(nested, Box(Vector3d.Zero, 0.5, 2));
            GeometryResult<DMesh3> exactCut = SolidOps.PlaneCut(nested, Vector3d.Zero, Vector3d.AxisX);
            AssertCleanSolid(exactCut, "PlaneCut(nested exact)");
            Assert.Equal(GeometryStatus.SuccessWithWarnings, exactCut.Status);
            Assert.Contains(exactCut.Warnings, w => w.Contains("exact boolean fallback"));

            // Edge-touching boxes cut across the shared edge keep SolidWithContacts and respect AllowContacts.
            DMesh3 touchingPair = new DMesh3(Box(new Vector3d(0, 0, 0), 1, 2));
            MeshEditor.Append(touchingPair, Box(new Vector3d(2, 2, 0), 1, 2));
            GeometryResult<DMesh3> contactCutAllowed = SolidOps.PlaneCut(touchingPair, Vector3d.Zero, Vector3d.AxisZ, new SolidPlaneCutFacadeOptions { AllowContacts = true });
            Assert.True(contactCutAllowed.IsSuccess, contactCutAllowed.Error);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, contactCutAllowed.Status);
            Assert.Contains(contactCutAllowed.Warnings, w => w.Contains("SolidWithContacts"));

            GeometryResult<DMesh3> contactCutRejected = SolidOps.PlaneCut(touchingPair, Vector3d.Zero, Vector3d.AxisZ, new SolidPlaneCutFacadeOptions { AllowContacts = false });
            Assert.Equal(GeometryStatus.NotClean, contactCutRejected.Status);
            Assert.Null(contactCutRejected.Value);
        }

        [Fact]
        public void MeshOps_MeasureAndComputeNormals_ScaleSafe()
        {
            DMesh3 box = Box(Vector3d.Zero, 1, 2);
            // Add an unused far vertex: Measure.Bounds must ignore it.
            box.AppendVertex(new Vector3d(1e6, -1e6, 1e6));

            GeometryResult<MeshSummary> m = MeshOps.Measure(box);
            Assert.True(m.IsSuccess, m.Error);
            Assert.True(m.Value.IsClosed);
            Assert.Equal(0, m.Value.BoundaryEdgeCount);
            Assert.Equal(8.0, m.Value.Volume, 12);
            Assert.Equal(24.0, m.Value.SurfaceArea, 12);
            Assert.True(m.Value.Bounds.DiagonalLength < 4.0);
            Assert.Equal("", m.Value.NotCleanReason);

            GeometryResult<MeshSummary> empty = MeshOps.Measure(new DMesh3());
            Assert.True(empty.IsSuccess);
            Assert.Equal(0, empty.Value.TriangleCount);
            Assert.False(empty.Value.IsClosed);
            Assert.Equal(0.0, empty.Value.Volume);
            Assert.Equal("empty", empty.Value.NotCleanReason);

            DMesh3 grid = FlatGrid(3, 2);
            GeometryResult<MeshSummary> open = MeshOps.Measure(grid);
            Assert.True(open.IsSuccess);
            Assert.False(open.Value.IsClosed);
            Assert.Equal(12, open.Value.BoundaryEdgeCount);
            Assert.True(double.IsNaN(open.Value.Volume));
            Assert.Equal(4.0, open.Value.SurfaceArea, 12);
            Assert.Equal("not closed", open.Value.NotCleanReason);

            // Measure at extreme power-of-two scales surfaces overflow warnings at 2^550 and stays finite at 2^-550.
            DMesh3 tinyBox = Box(Vector3d.Zero, 1, 2);
            MeshTransforms.Scale(tinyBox, Math.Pow(2.0, -550));
            GeometryResult<MeshSummary> mTiny = MeshOps.Measure(tinyBox);
            Assert.True(mTiny.IsSuccess);
            Assert.True(mTiny.Value.IsClosed);
            Assert.True(MathUtil.IsFinite(mTiny.Value.Volume) && MathUtil.IsFinite(mTiny.Value.SurfaceArea));

            DMesh3 hugeBox = Box(Vector3d.Zero, 1, 2);
            MeshTransforms.Scale(hugeBox, Math.Pow(2.0, 550));
            GeometryResult<MeshSummary> mHuge = MeshOps.Measure(hugeBox);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, mHuge.Status);
            Assert.True(double.IsPositiveInfinity(mHuge.Value.SurfaceArea));
            Assert.True(double.IsPositiveInfinity(mHuge.Value.Volume));
            Assert.NotEmpty(mHuge.Warnings);

            // Extreme scales: 2^-550 and 2^550 must produce unit normals matching scale 1 bit for bit.
            DMesh3 baseSphere = Sphere(Vector3d.Zero, 1, 4);
            baseSphere.DiscardVertexNormals();
            GeometryResult<DMesh3> nBase = MeshOps.ComputeNormals(baseSphere);
            Assert.True(nBase.IsSuccess);
            Assert.False(baseSphere.HasVertexNormals);
            Assert.True(nBase.Value.HasVertexNormals);
            foreach (int v in nBase.Value.VertexIndices())
            {
                Vector3f nv = nBase.Value.GetVertexNormal(v);
                Assert.InRange((double)nv.Length, 0.999, 1.001);
                Assert.True(nv.Dot((Vector3f)baseSphere.GetVertex(v)) > 0.9f);
            }

            foreach (double factor in new[] { Math.Pow(2.0, -550), Math.Pow(2.0, 550) })
            {
                DMesh3 scaled = new DMesh3(baseSphere);
                MeshTransforms.Scale(scaled, factor);
                GeometryResult<DMesh3> nScaled = MeshOps.ComputeNormals(scaled);
                Assert.True(nScaled.IsSuccess);
                Assert.True(NormalsBitEqual(nBase.Value, nScaled.Value), "Normals differed at scale " + factor);
            }

            // Mixed-exponent right triangle (2^501 leg with 2^-570 perpendicular leg) keeps valid unit normal.
            var mixed = new DMesh3(bWantNormals: false);
            int mv0 = mixed.AppendVertex(Vector3d.Zero);
            int mv1 = mixed.AppendVertex(new Vector3d(Math.Pow(2.0, 501), 0, 0));
            int mv2 = mixed.AppendVertex(new Vector3d(0, Math.Pow(2.0, -570), 0));
            mixed.AppendTriangle(mv0, mv1, mv2);
            GeometryResult<DMesh3> nMixed = MeshOps.ComputeNormals(mixed);
            Assert.True(nMixed.IsSuccess);
            foreach (int v in nMixed.Value.VertexIndices())
            {
                Vector3f nv = nMixed.Value.GetVertexNormal(v);
                Assert.InRange((double)nv.z, 0.999, 1.001);
            }

            // Huge collinear triangle sharing a vertex with a small valid triangle must not zero out its normal.
            var collinearMix = new DMesh3(bWantNormals: false);
            int cv0 = collinearMix.AppendVertex(Vector3d.Zero);
            int cv1 = collinearMix.AppendVertex(new Vector3d(1, 0, 0));
            int cv2 = collinearMix.AppendVertex(new Vector3d(0, 1, 0));
            int cv3 = collinearMix.AppendVertex(new Vector3d(Math.Pow(2.0, 501), 0, 0));
            int cv4 = collinearMix.AppendVertex(new Vector3d(Math.Pow(2.0, 502), 0, 0));
            collinearMix.AppendTriangle(cv0, cv1, cv2);
            collinearMix.AppendTriangle(cv0, cv3, cv4);
            GeometryResult<DMesh3> nCollinear = MeshOps.ComputeNormals(collinearMix);
            Assert.True(nCollinear.IsSuccess);
            Assert.InRange((double)nCollinear.Value.GetVertexNormal(cv0).z, 0.999, 1.001);
        }

        [Fact]
        public void SimilarityAll_Invariance_UnionPlaneCutMeasureNormals()
        {
            DMesh3 baseA = Box(new Vector3d(0, 0, 0), 1, 2);
            DMesh3 baseB = Box(new Vector3d(1, 0, 0), 1, 2);
            GeometryResult<DMesh3> refUnion = SolidOps.Union(baseA, baseB);
            AssertCleanSolid(refUnion, "refUnion");
            double refUnionVol = Invariance.Volume(refUnion.Value);

            GeometryResult<DMesh3> refCut = SolidOps.PlaneCut(baseA, Vector3d.Zero, Vector3d.AxisX);
            AssertCleanSolid(refCut, "refCut");
            double refCutVol = Invariance.Volume(refCut.Value);

            GeometryResult<MeshSummary> refMeasure = MeshOps.Measure(baseA);
            Assert.True(refMeasure.IsSuccess);
            GeometryResult<DMesh3> refNormals = MeshOps.ComputeNormals(baseA);
            Assert.True(refNormals.IsSuccess);

            foreach (Similarity s in Similarity.All())
            {
                DMesh3 a = Invariance.Transformed(baseA, s);
                DMesh3 b = Invariance.Transformed(baseB, s);

                // Union
                GeometryResult<DMesh3> u = SolidOps.Union(a, b);
                AssertCleanSolid(u, "Union " + s.Name);
                DMesh3 uBack = Invariance.MappedBack(u.Value, s);
                double uVol = Invariance.Volume(uBack);
                Assert.InRange(uVol / refUnionVol, 0.999999, 1.000001);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(refUnion.Value, uBack));

                // PlaneCut
                GeometryResult<DMesh3> cut = SolidOps.PlaneCut(a, s.Apply(Vector3d.Zero), s.ApplyDirection(Vector3d.AxisX));
                AssertCleanSolid(cut, "PlaneCut " + s.Name);
                DMesh3 cutBack = Invariance.MappedBack(cut.Value, s);
                double cutVol = Invariance.Volume(cutBack);
                Assert.InRange(cutVol / refCutVol, 0.999999, 1.000001);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(refCut.Value, cutBack));

                // Measure
                GeometryResult<MeshSummary> m = MeshOps.Measure(a);
                Assert.True(m.IsSuccess, s.Name);
                Assert.Equal(refMeasure.Value.VertexCount, m.Value.VertexCount);
                Assert.Equal(refMeasure.Value.TriangleCount, m.Value.TriangleCount);
                Assert.Equal(refMeasure.Value.BoundaryEdgeCount, m.Value.BoundaryEdgeCount);
                Assert.Equal(refMeasure.Value.IsClosed, m.Value.IsClosed);
                Assert.Equal(refMeasure.Value.NotCleanReason, m.Value.NotCleanReason);
                double invScale2 = 1.0 / (s.Scale * s.Scale);
                double invScale3 = invScale2 / s.Scale;
                if (s.IsExact)
                {
                    Assert.Equal(refMeasure.Value.SurfaceArea, m.Value.SurfaceArea * invScale2);
                    Assert.Equal(refMeasure.Value.Volume, m.Value.Volume * invScale3);
                }
                else
                {
                    Assert.InRange((m.Value.SurfaceArea * invScale2) / refMeasure.Value.SurfaceArea, 0.999999, 1.000001);
                    Assert.InRange((m.Value.Volume * invScale3) / refMeasure.Value.Volume, 0.999999, 1.000001);
                }

                // ComputeNormals
                GeometryResult<DMesh3> n = MeshOps.ComputeNormals(a);
                Assert.True(n.IsSuccess, s.Name);
                if (s.IsExact)
                {
                    Assert.True(NormalsBitEqual(refNormals.Value, n.Value), "Normals not bit-identical for " + s.Name);
                }
                else
                {
                    foreach (int v in refNormals.Value.VertexIndices())
                    {
                        Vector3d expected = s.ApplyDirection(refNormals.Value.GetVertexNormal(v));
                        Vector3d actual = n.Value.GetVertexNormal(v);
                        Assert.True(expected.Dot(actual) > 0.9999, s.Name + " normal mismatch at " + v);
                    }
                }
            }
        }

        [Fact]
        public void Cancellation_PreCancelledAndMidRun()
        {
            DMesh3 a = Box(Vector3d.Zero, 1, 2);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1, 2);
            using var pre = new CancellationTokenSource();
            pre.Cancel();

            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Union(a, b, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Difference(a, b, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Intersection(a, b, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.UnionAll(new[] { a, b }, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Repair(a, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Simplify(a, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12 }, pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Remesh(a, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, Passes = 2 }, pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.Offset(a, 0.2, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, SolidOps.PlaneCut(a, Vector3d.Zero, Vector3d.AxisX, cancel: pre.Token).Status);
            Assert.Equal(GeometryStatus.Cancelled, MeshOps.ComputeNormals(a, pre.Token).Status);

            // Deterministic mid-run cancellation in Simplify (cancels strictly after Reducer enters DoReduce).
            DMesh3 sphere = Sphere(Vector3d.Zero, 1, 6);
            using var midSimp = new CancellationTokenSource();
            int simplifyPolls = 0;
            SolidOps.OnSimplifyCancelPollForTests = () =>
            {
                simplifyPolls++;
                if (simplifyPolls == 2)
                    midSimp.Cancel();
            };
            try
            {
                GeometryResult<DMesh3> midResult = SolidOps.Simplify(
                    sphere,
                    new SolidSimplifyFacadeOptions { TargetTriangleCount = 12, PreventSelfIntersections = true },
                    midSimp.Token);
                Assert.True(simplifyPolls >= 2, "Reducer did not poll cancellation mid-run");
                Assert.Equal(GeometryStatus.Cancelled, midResult.Status);
                Assert.Null(midResult.Value);
            }
            finally
            {
                SolidOps.OnSimplifyCancelPollForTests = null;
            }

            // Deterministic mid-run cancellation in Remesh (cancels strictly after pass 1 executes and unwinds immediately).
            using var midRemesh = new CancellationTokenSource();
            int remeshPasses = 0;
            SolidOps.OnRemeshPassForTests = () =>
            {
                remeshPasses++;
                midRemesh.Cancel();
            };
            try
            {
                GeometryResult<DMesh3> remeshResult = SolidOps.Remesh(
                    sphere,
                    new SolidRemeshFacadeOptions { TargetEdgeLength = 0.4, Passes = 5, ProjectToInput = true },
                    midRemesh.Token);
                Assert.Equal(1, remeshPasses);
                Assert.Equal(GeometryStatus.Cancelled, remeshResult.Status);
                Assert.Null(remeshResult.Value);
            }
            finally
            {
                SolidOps.OnRemeshPassForTests = null;
            }
        }

        [Fact]
        public void Determinism_RepeatedRunsAreBitIdentical()
        {
            DMesh3 a = Box(Vector3d.Zero, 1, 3);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1, 3);
            DMesh3 c = Box(new Vector3d(2, 0, 0), 1, 3);
            DMesh3 s = Sphere(Vector3d.Zero, 1, 5);
            DMesh3 open = OpenBox(Vector3d.Zero, 1);

            var u1 = SolidOps.Union(a, b);
            var u2 = SolidOps.Union(a, b);
            AssertCleanSolid(u1, "u1");
            AssertCleanSolid(u2, "u2");
            Assert.Equal("", Invariance.Difference(u1.Value, u2.Value));

            var ua1 = SolidOps.UnionAll(new[] { a, b, c });
            var ua2 = SolidOps.UnionAll(new[] { a, b, c });
            AssertCleanSolid(ua1, "ua1");
            AssertCleanSolid(ua2, "ua2");
            Assert.Equal("", Invariance.Difference(ua1.Value, ua2.Value));

            var rep1 = SolidOps.Repair(open);
            var rep2 = SolidOps.Repair(open);
            AssertCleanSolid(rep1, "rep1");
            AssertCleanSolid(rep2, "rep2");
            Assert.Equal("", Invariance.Difference(rep1.Value, rep2.Value));

            var c1 = SolidOps.PlaneCut(a, Vector3d.Zero, new Vector3d(1, 0.5, 0));
            var c2 = SolidOps.PlaneCut(a, Vector3d.Zero, new Vector3d(1, 0.5, 0));
            AssertCleanSolid(c1, "c1");
            AssertCleanSolid(c2, "c2");
            Assert.Equal("", Invariance.Difference(c1.Value, c2.Value));

            var r1 = SolidOps.Simplify(s, new SolidSimplifyFacadeOptions { TargetTriangleCount = 80 });
            var r2 = SolidOps.Simplify(s, new SolidSimplifyFacadeOptions { TargetTriangleCount = 80 });
            AssertCleanSolid(r1, "r1");
            AssertCleanSolid(r2, "r2");
            Assert.Equal("", Invariance.Difference(r1.Value, r2.Value));

            var rm1 = SolidOps.Remesh(s, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, Passes = 3 });
            var rm2 = SolidOps.Remesh(s, new SolidRemeshFacadeOptions { TargetEdgeLength = 0.5, Passes = 3 });
            AssertCleanSolid(rm1, "rm1");
            AssertCleanSolid(rm2, "rm2");
            Assert.Equal("", Invariance.Difference(rm1.Value, rm2.Value));

            var o1 = SolidOps.Offset(a, 0.25, new SolidOffsetFacadeOptions { RelativeCellSize = 0.5, UseParallel = true });
            var o2 = SolidOps.Offset(a, 0.25, new SolidOffsetFacadeOptions { RelativeCellSize = 0.5, UseParallel = false });
            AssertCleanSolid(o1, "o1");
            AssertCleanSolid(o2, "o2");
            Assert.Equal("", Invariance.Difference(o1.Value, o2.Value));

            var n1 = MeshOps.ComputeNormals(s);
            var n2 = MeshOps.ComputeNormals(s);
            Assert.True(n1.IsSuccess && n2.IsSuccess);
            Assert.True(NormalsBitEqual(n1.Value, n2.Value));
        }
    }
}
