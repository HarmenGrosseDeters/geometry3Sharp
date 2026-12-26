using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3930: of two open parts beside each other one is inside out. Turned as a whole (WindingContouring.OrientedCopy), one of the two keeps the winding number -1 inside and is read as empty
    /// </summary>
    public class OpenPartDirectionsTests
    {
        static readonly Vector3d X = Vector3d.AxisX;

        static DMesh3 Box(Vector3d center, double half, int n = 4)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }
        static DMesh3 Ball(Vector3d center, double radius)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 7 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return new DMesh3(m, false, MeshComponents.None);
        }
        // without its k highest triangles
        static DMesh3 Open(DMesh3 m, int k = 1)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().OrderByDescending(t => m.GetTriCentroid(t).z).ThenBy(t => t).Take(k).ToArray())
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }
        static DMesh3 Rev(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(); return m; }
        static DMesh3 All(params DMesh3[] parts)
        {
            var m = new DMesh3(parts[0]);
            foreach (DMesh3 p in parts.Skip(1))
                MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Soup(DMesh3 m)
        {
            var s = new DMesh3();
            foreach (Index3i t in m.Triangles())
                s.AppendTriangle(s.AppendVertex(m.GetVertex(t.a)), s.AppendVertex(m.GetVertex(t.b)), s.AppendVertex(m.GetVertex(t.c)));
            return s;
        }
        static DMesh3 Moved(DMesh3 m, Vector3d by) { MeshTransforms.Translate(m, by); return m; }

        // the scene as given and as it is meant: every open part outward, the wall of a hollow space inward
        sealed class Scene
        {
            public DMesh3 Given, Meant;
            public double Volume;       // of the solid that is meant, every hole closed
        }

        static Scene Make(string name)
        {
            DMesh3 a = Open(Box(Vector3d.Zero, 1)), b = Open(Box(2.2 * X, 1)), c = Open(Box(4.4 * X, 1)), wall = Open(Box(Vector3d.Zero, 0.6)), core = Open(Box(Vector3d.Zero, 0.3));
            double w = 8 * Math.Pow(0.6, 3), k = 8 * Math.Pow(0.3, 3);
            switch (name) {
            case "second": return new Scene { Given = All(a, Rev(b)), Meant = All(a, b), Volume = 16 };
            case "first": return new Scene { Given = All(Rev(a), b), Meant = All(a, b), Volume = 16 };
            case "both": return new Scene { Given = All(Rev(a), Rev(b)), Meant = All(a, b), Volume = 16 };
            case "none": return new Scene { Given = All(a, b), Meant = All(a, b), Volume = 16 };
            case "gap 0.05": return new Scene { Given = All(a, Rev(Moved(b, -0.15 * X))), Meant = All(a, b), Volume = 16 };
            case "gap 1.5": return new Scene { Given = All(a, Rev(Moved(b, 1.3 * X))), Meant = All(a, b), Volume = 16 };
            case "far from the origin": return new Scene { Given = Moved(All(a, Rev(b)), new Vector3d(500000, 500000, 0)), Meant = Moved(All(a, b), new Vector3d(500000, 500000, 0)), Volume = 16 };
            case "balls": { DMesh3 p = Ball(Vector3d.Zero, 1), q = Ball(2.3 * X, 1); return new Scene { Given = All(Open(p), Rev(Open(q))), Meant = All(Open(p), Open(q)), Volume = 2 * Invariance.Volume(p) }; }
            case "one of three": return new Scene { Given = All(a, Rev(b), c), Meant = All(a, b, c), Volume = 24 };
            case "two of three": return new Scene { Given = All(a, Rev(b), Rev(c)), Meant = All(a, b, c), Volume = 24 };
            case "small beside a closed one": { DMesh3 s = Open(Box(1.8 * X, 0.5)), l = Box(Vector3d.Zero, 1); return new Scene { Given = All(Rev(s), l), Meant = All(s, l), Volume = 9 }; }
            case "large beside a closed one": { DMesh3 s = Box(1.8 * X, 0.5); return new Scene { Given = All(Rev(a), s), Meant = All(a, s), Volume = 9 }; }
            case "stored twice": return new Scene { Given = All(a, Rev(b), Rev(b)), Meant = All(a, b, b), Volume = 16 };
            // (what lies in a part turns with it)
            case "with a hollow": return new Scene { Given = All(Rev(All(a, Rev(wall))), b), Meant = All(a, Rev(wall), b), Volume = 16 - w };
            case "with a hollow and a core": return new Scene { Given = All(Rev(All(a, Rev(wall), core)), b), Meant = All(a, Rev(wall), core, b), Volume = 16 - w + k };
            case "only the core in the hollow": return new Scene { Given = All(a, Rev(wall), Rev(core)), Meant = All(a, Rev(wall), core), Volume = 8 - w + k };
            // (nothing to turn: the inward parts are walls)
            case "a hollow, all right": return new Scene { Given = All(a, Rev(wall)), Meant = All(a, Rev(wall)), Volume = 8 - w };
            case "an open wall in a closed body": return new Scene { Given = All(Box(Vector3d.Zero, 1), Rev(wall)), Meant = All(Box(Vector3d.Zero, 1), Rev(wall)), Volume = 8 - w };
            case "the same, all else turned": { DMesh3 large = Open(Box(5 * X, 2)), body = Box(Vector3d.Zero, 1); return new Scene { Given = All(body, Rev(wall), Rev(large)), Meant = All(body, Rev(wall), large), Volume = 72 - w }; }
            default: throw new ArgumentException(name);
            }
        }

        static readonly string[] Scenes = { "second", "first", "both", "none", "gap 0.05", "gap 1.5", "far from the origin", "balls", "one of three", "two of three", "small beside a closed one",
            "large beside a closed one", "with a hollow", "with a hollow and a core", "only the core in the hollow", "stored twice", "a hollow, all right", "an open wall in a closed body",
            "the same, all else turned" };
        public static IEnumerable<object[]> SceneNames() => Scenes.Select(s => new object[] { s });

        static void SameTriangles(DMesh3 expected, DMesh3 actual, string what)
        {
            Assert.Equal(expected.TriangleCount, actual.TriangleCount);
            Assert.True(expected.TriangleIndices().Zip(actual.TriangleIndices(), (s, t) => expected.GetTriNormal(s).Dot(actual.GetTriNormal(t)) > 0.5).All(x => x), what);
        }

        [Theory]
        [MemberData(nameof(SceneNames))]
        public void TheOrientedCopyHasEveryPartAsItIsMeant(string name)
        {
            Scene scene = Make(name);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(scene.Given, s), meant = Invariance.Transformed(scene.Meant, s);
                SameTriangles(meant, OpenPartDirections.OrientedCopy(m), s.Name);
                DMesh3 copy = OpenPartDirections.OrientedCopy(m);
                Assert.True(copy.IsSameMesh(OpenPartDirections.OrientedCopy(copy), true, Epsilon: 0), s.Name + " twice");
            }
        }

        [Theory]
        [MemberData(nameof(SceneNames))]
        public void TheOrderOfTheTrianglesDoesNotMatter(string name)
        {
            Scene scene = Make(name);
            double meant = Invariance.Volume(scene.Meant);
            for (int seed = 1; seed <= 3; ++seed)
                Assert.Equal(meant, Invariance.Volume(OpenPartDirections.OrientedCopy(Invariance.Permuted(scene.Given, seed))), 9);
        }

        [Fact]
        public void PartsWithoutAClearDirectionFollowTheWhole()
        {
            // a sheet, a flat tray, loose triangles, a body whose triangles disagree: each beside an open box
            DMesh3 a = Open(Box(Vector3d.Zero, 1.3)), at = Box(2.4 * X, 1);
            var sheet = new DMesh3(at);
            foreach (int t in at.TriangleIndices()) if (at.GetTriCentroid(t).z < 0.999) sheet.RemoveTriangle(t);
            DMesh3 tray = Tray(at), half = Open(at, at.TriangleCount / 2), mixed = Open(at);
            foreach (int t in mixed.TriangleIndices().ToArray()) if (t % 3 == 0) mixed.ReverseTriOrientation(t);
            foreach ((string name, DMesh3 part) in new[] { ("sheet", new DMesh3(sheet, true)), ("tray", tray), ("soup", Soup(at)), ("mixed", mixed) }) {
                DMesh3 m = All(a, Rev(part));
                Assert.True(OpenPartDirections.AgainstTheWhole(m, false).Count == 0, name);
                SameTriangles(m, OpenPartDirections.OrientedCopy(m), name + " as given");
                SameTriangles(m, OpenPartDirections.OrientedCopy(Rev(m)), name + " turned as a whole");
            }
            // a box without its upper half has a clear direction
            SameTriangles(All(a, half), OpenPartDirections.OrientedCopy(All(a, Rev(half))), "half");
        }

        [Fact]
        public void EveryThirdOfManyPartsIsTurned()
        {
            DMesh3 given = new DMesh3(), meant = new DMesh3();
            for (int i = 0; i < 512; ++i) {
                // (each second one with a hollow space, so that parts have surroundings that count)
                DMesh3 box = Open(Box(new Vector3d(2.1 * (i % 8), 2.1 * (i / 8 % 8), 2.1 * (i / 64)), 1, 2));
                if (i % 2 == 0)
                    box = All(box, Rev(Open(Box(new Vector3d(2.1 * (i % 8), 2.1 * (i / 8 % 8), 2.1 * (i / 64)), 0.5, 2))));
                MeshEditor.Append(meant, box);
                MeshEditor.Append(given, i % 3 == 0 ? Rev(box) : box);
            }
            SameTriangles(meant, OpenPartDirections.OrientedCopy(given), "many parts");
        }

        [Fact]
        public void APartStoredTwiceIsReadTheSameWayTwice()
        {
            // in two bodies at the same place (the winding number of the others is 2 there: not clear) both copies follow the whole, which the large part turns
            DMesh3 body = Box(Vector3d.Zero, 1.5), part = Open(Box(Vector3d.Zero, 1)), large = Open(Box(8 * X, 3));
            SameTriangles(All(body, body, Rev(part), Rev(part), large), OpenPartDirections.OrientedCopy(All(body, body, part, part, Rev(large))), "whole turned");
            SameTriangles(All(body, body, part, part, large), OpenPartDirections.OrientedCopy(All(body, body, part, part, large)), "as given");
            // alone at its place it stands free: the copy of a part is no surroundings of it
            SameTriangles(All(part, part, large), OpenPartDirections.OrientedCopy(All(Rev(part), Rev(part), large)), "alone");
        }

        // a box and the wall of its hollow space, both torn, some of the wall stored twice, and a box that is inside out over the corner. (The torn wall is not clear by itself, or its two copies cancel
        // the body: it was turned apart from it, and the hollow space was solid twice)
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.35)]
        [InlineData(0.7)]
        [InlineData(1.0)]
        public void ATornWallStaysWithItsBody(double twice)
        {
            for (int seed = 1; seed <= 10; ++seed) {
                var rnd = new Random(seed);
                Func<DMesh3, double, DMesh3> torn = (m, missing) => {
                    m = new DMesh3(m);
                    foreach (int t in m.TriangleIndices().ToArray()) if (rnd.NextDouble() < missing) m.RemoveTriangle(t);
                    return new DMesh3(m, true);
                };
                DMesh3 body = torn(Box(Vector3d.Zero, 1), 0.1), wall = Rev(torn(Box(Vector3d.Zero, 0.75), 0.2)), corner = torn(Box(1.5 * Vector3d.One, 1.2), 0.1);
                DMesh3 given = All(body, wall, torn(wall, 1 - twice), Rev(corner)), read = OpenPartDirections.OrientedCopy(given);
                Func<Vector3d, double> w = new DMeshAABBTree3(read, true).WindingNumber;
                Assert.True(w(new Vector3d(-0.88, 0.1, 0.1)) > 0.5, $"body, seed {seed}");
                Assert.True(w(new Vector3d(1.9, 1.8, 1.7)) > 0.5, $"corner, seed {seed}");
                Assert.True(w(new Vector3d(-0.1, 0.03, 0.05)) < 0.5, $"hollow space, seed {seed}");
            }
        }

        // the lower side of the box with the lowest row of triangles around it
        static DMesh3 Tray(DMesh3 box)
        {
            var m = new DMesh3(box);
            foreach (int t in box.TriangleIndices()) if (box.GetTriCentroid(t).z > -0.7) m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        [Fact]
        public void AClosedMeshAndASinglePartAreLeftToTheWhole()
        {
            DMesh3 a = Box(Vector3d.Zero, 1), b = Box(2.2 * X, 1);
            Assert.Empty(OpenPartDirections.AgainstTheWhole(All(a, Rev(b)), false));
            Assert.Empty(OpenPartDirections.AgainstTheWhole(Rev(Open(a)), true));
            Assert.Empty(OpenPartDirections.AgainstTheWhole(new DMesh3(), false));
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(0.2)]
        [InlineData(0.4)]
        public void AHollowThatSticksOutOfTheOpeningStaysAHollow(double z)
        {
            // (the winding number of the open body goes on outside its box)
            DMesh3 body = Box(Vector3d.Zero, 1), open = new DMesh3(body), wall = Open(Box(new Vector3d(0, 0, z), 0.4));
            foreach (int t in body.TriangleIndices()) if (body.GetTriCentroid(t).z > 0.34) open.RemoveTriangle(t);
            DMesh3 meant = All(new DMesh3(open, true), Rev(wall));
            SameTriangles(meant, OpenPartDirections.OrientedCopy(Rev(meant)), "z " + z);
        }

#if NET
        [Fact]
        public void ManyLoosePartsTakeLittleMemory()
        {
            // (one tree for each part took 0.2 MB: 60,000 loose triangles did not fit in 15 GB)
            var m = new DMesh3(false, false, false, false);
            for (int i = 0; i < 5000; ++i) {
                var p = new Vector3d(3 * (i % 20), 3 * (i / 20 % 20), 3 * (i / 400));
                m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(p + new Vector3d(1, 0.1 * (i % 7), 0)), m.AppendVertex(p + new Vector3d(0, 1, 0.1 * (i % 5))));
            }
            DMesh3 boxes = All(Enumerable.Range(0, 300).Select(i => i % 7 == 3 ? Rev(Open(Box(new Vector3d(3 * i, -10, 0), 1, 2))) : Open(Box(new Vector3d(3 * i, -10, 0), 1, 2))).ToArray());
            m = All(m, boxes);
            long before = GC.GetAllocatedBytesForCurrentThread();
            OpenPartDirections.OrientedCopy(m);
            Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - before, 1, 200_000_000);
        }
#endif
    }
}
