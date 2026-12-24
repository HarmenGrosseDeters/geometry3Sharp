using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ReadOneSide of MeshOffset, ExactMeshMinkowskiSum and SolidFracture (#3729): solids stored with both sides of every triangle, which cancel to nothing in a winding number.
    /// SolidPlaneCut has tests of its own
    /// </summary>
    public class DoubledPartsReadingTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                new MeshEditor(m).AppendMesh(p);
            return m;
        }

        static DMesh3 BothSides(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return Join(m, r);
        }

        static readonly DMesh3 First = Box(0, 0, 0, 2, 2, 2), Second = Box(4, 0, 0, 6, 2, 2);
        static DMesh3 Tool() => Box(0, 0, 0, 0.5, 0.5, 0.5);
        static List<Vector3d> Seeds() => new List<Vector3d> { new Vector3d(0.3, 0.5, 0.7), new Vector3d(1.6, 1.1, 0.4), new Vector3d(4.3, 0.6, 1.2), new Vector3d(5.5, 1.4, 1.1), new Vector3d(5, 0.4, 0.3) };

        // what an operation gives: the meshes of the result, the entry of the input, and the mesh it holds afterwards
        sealed class Outcome { public bool Ok; public string Status; public List<DMesh3> Meshes; public SolidBooleanDoubledInput Doubled; public DMesh3 Held; }

        static Outcome Run(string operation, DMesh3 m, bool readOneSide) => Run(operation, m, readOneSide, Similarity.Identity);

        static Outcome Run(string operation, DMesh3 m, bool readOneSide, Similarity f)
        {
            DMesh3 tool = Invariance.Transformed(Tool(), f);
            switch (operation) {
                case "offset": case "inset": {
                    var o = new MeshOffset(m, f.ApplyLength(operation == "offset" ? 0.2 : -0.2)) { ReadOneSide = readOneSide, RelativeCellSize = 0.5 };
                    bool ok = o.Compute();
                    return new Outcome { Ok = ok, Status = o.ResultStatus.ToString(), Meshes = new List<DMesh3> { o.Result }, Doubled = o.DoubledInput, Held = o.Mesh };
                }
                case "minkowski": case "minkowski, second": {
                    bool second = operation != "minkowski";
                    var o = new ExactMeshMinkowskiSum(second ? tool : m, second ? m : tool) { ReadOneSide = readOneSide };
                    bool ok = o.Compute();
                    Assert.Null(second ? o.DoubledInputA : o.DoubledInputB);
                    return new Outcome { Ok = ok, Status = o.Status.ToString(), Meshes = new List<DMesh3> { o.Result }, Doubled = second ? o.DoubledInputB : o.DoubledInputA, Held = second ? o.MeshB : o.MeshA };
                }
                default: {
                    var o = new SolidFracture(m, Seeds().ConvertAll(f.Apply)) { ReadOneSide = readOneSide };
                    bool ok = o.Compute();
                    return new Outcome { Ok = ok, Status = o.Status.ToString(), Meshes = o.Pieces.Select(p => p.Mesh).ToList(), Doubled = o.DoubledInput, Held = o.Solid };
                }
            }
        }

        static double Volume(Outcome o) => o.Meshes.Sum(Invariance.Volume);

        static void AssertSame(Outcome a, Outcome b)
        {
            Assert.Equal((a.Ok, a.Status, a.Meshes.Count), (b.Ok, b.Status, b.Meshes.Count));
            for (int i = 0; i < a.Meshes.Count; ++i) {
                Assert.Equal(a.Meshes[i].VertexIndices().Select(a.Meshes[i].GetVertex), b.Meshes[i].VertexIndices().Select(b.Meshes[i].GetVertex));
                Assert.Equal(a.Meshes[i].TriangleIndices().Select(a.Meshes[i].GetTriangle), b.Meshes[i].TriangleIndices().Select(b.Meshes[i].GetTriangle));
            }
        }

        public static IEnumerable<object[]> Operations => new[] { "offset", "inset", "minkowski", "minkowski, second", "fracture" }.Select(o => new object[] { o });

        [Theory]
        [MemberData(nameof(Operations))]
        public void ADoubledSolid_CountsLikeThePlainOne_InEveryFrame(string operation)
        {
            foreach (Similarity f in Similarity.All())
                foreach (bool alone in operation.EndsWith("set") && f.Name != "identity" ? new[] { false } : new[] { false, true }) {
                    DMesh3 Of(DMesh3 second) => Invariance.Transformed(alone ? second : Join(First, second), f);
                    DMesh3 plain = Of(Second), file = Of(BothSides(Second)), before = new DMesh3(file);
                    Outcome want = Run(operation, plain, true, f), got = Run(operation, file, true, f);
                    Assert.Equal(want.Status, got.Status);
                    Assert.Equal((1, true, false), (got.Doubled.Parts, got.Doubled.ReadOneSide, got.Doubled.UnclearSides));
                    // (a turned box is no longer exactly convex, so the Minkowski sum refuses it there)
                    if (want.Ok == false && operation.StartsWith("minkowski") && f.Name.Contains("rotated"))
                        continue;
                    Assert.True(want.Ok && got.Ok, want.Status);
                    foreach (DMesh3 m in got.Meshes)
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                    Assert.InRange(Volume(got) / Volume(want), 1 - 1e-6, 1 + 1e-6);
                    Assert.Null(want.Doubled);
                    Assert.Same(file, got.Held);
                    Assert.True(before.IsSameMesh(file, true));
                }
        }

        [Theory]
        [MemberData(nameof(Operations))]
        public void TheMeshAsGiven_LosesIt_AndNamesIt(string operation)
        {
            Outcome both = Run(operation, Join(First, Second), true), given = Run(operation, Join(First, BothSides(Second)), false);
            Assert.True(given.Ok);
            // (nothing is left of it; outward the offset is a shell of 0.2 on both sides of its surface)
            Assert.Equal(operation == "offset" ? Volume(both) - 1.6 * 1.6 * 1.6 : Volume(both) / 2, Volume(given), 1);
            Assert.Equal((1, false), (given.Doubled.Parts, given.Doubled.ReadOneSide));
        }

        [Theory]
        [MemberData(nameof(Operations))]
        public void WithoutADoubledPart_TheSwitchChangesNothing(string operation)
        {
            DMesh3 file = Join(First, Second);
            AssertSame(Run(operation, file, false), Run(operation, file, true));
        }

        [Theory]
        [MemberData(nameof(Operations))]
        public void AnOpenDoubledSolid_IsRefused(string operation)
        {
            DMesh3 open = new DMesh3(Second);
            open.RemoveTriangle(0);
            Outcome o = Run(operation, Join(First, BothSides(open)), true);
            Assert.False(o.Ok);
            Assert.Equal(1, o.Doubled.OpenParts);
        }

        [Fact]
        public void Offset_ReadsOnce_ForItsRetries()
        {
            // the finer grid is another MeshOffset on the mesh as read
            DMesh3 file = Join(First, BothSides(Second));
            var o = new MeshOffset(file, 0.2) { FallbackToFinerCell = true };
            for (int run = 0; run < 2; ++run) {
                Assert.True(o.Compute());
                Assert.Equal(1, o.DoubledInput.Parts);
                Assert.Same(file, o.Mesh);
            }
            var plain = new MeshOffset(Join(First, Second), 0.2) { FallbackToFinerCell = true };
            Assert.True(plain.Compute());
            Assert.Equal(plain.FinerCellUsed, o.FinerCellUsed);
            Assert.Equal(Invariance.Volume(plain.Result), Invariance.Volume(o.Result), 9);
        }

        [Fact]
        public void FractureSeeds_LieInADoubledSolid()
        {
            List<Vector3d> plain = SolidFracture.RandomSeeds(Second, 20, 3), both = SolidFracture.RandomSeeds(BothSides(Second), 20, 3);
            Assert.Equal(20, both.Count);
            Assert.Equal(plain, both);
            Assert.Equal(SolidFracture.ImpactSeeds(Second, new Vector3d(4, 0, 0), 3, 20, 3), SolidFracture.ImpactSeeds(BothSides(Second), new Vector3d(4, 0, 0), 3, 20, 3));
        }
    }
}
