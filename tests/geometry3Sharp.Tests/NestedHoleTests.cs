using System;
using System.Linq;
using g3;
using geometry3Sharp.Tests;
using Xunit;

namespace g3.Tests
{
    /// <summary> GeneralPolygon2d.AddHole keeps the holes apart: none may lie in another (#3954). </summary>
    public class NestedHoleTests
    {
        static Polygon2d Square(Similarity s, double x, double y, double size)
        {
            // clockwise: a hole in a counter-clockwise outer polygon
            return new Polygon2d(new[] { new Vector2d(x, y), new Vector2d(x, y + size), new Vector2d(x + size, y + size), new Vector2d(x + size, y) }
                .Select(s.Apply2d).ToArray());
        }

        static GeneralPolygon2d Plate(Similarity s)
        {
            Polygon2d outer = Square(s, 0, 0, 10);
            outer.Reverse();
            return new GeneralPolygon2d(outer);
        }

        public static TheoryData<string> Frames()
        {
            var data = new TheoryData<string>();
            foreach (Similarity s in Similarity.All2D())
                data.Add(s.Name);
            return data;
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void AddHole_InsideAnExistingHole_Throws(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            GeneralPolygon2d plate = Plate(s);
            plate.AddHole(Square(s, 1, 1, 6));
            Assert.ThrowsAny<Exception>(() => plate.AddHole(Square(s, 2, 2, 2)));
            Assert.Single(plate.Holes);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void AddHole_AroundAnExistingHole_Throws(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            GeneralPolygon2d plate = Plate(s);
            plate.AddHole(Square(s, 2, 2, 2));
            Assert.ThrowsAny<Exception>(() => plate.AddHole(Square(s, 1, 1, 6)));
            Assert.Single(plate.Holes);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void AddHole_BesideAnExistingHole_IsAdded(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            GeneralPolygon2d plate = Plate(s);
            plate.AddHole(Square(s, 1, 1, 2));
            plate.AddHole(Square(s, 5, 5, 3));
            Assert.Equal(2, plate.Holes.Count);
            double unit = s.Scale * s.Scale;
            Assert.Equal((100 - 4 - 9) * unit, plate.Area, 1e-6 * unit);
        }

        [Fact]
        public void AddHole_EmptyHole_DoesNotBlockTheNextOne()
        {
            Similarity s = Similarity.All2D().First();
            GeneralPolygon2d plate = Plate(s);
            plate.AddHole(Square(s, 1, 1, 2));
            plate.AddHole(new Polygon2d(), bCheckOrientation: false);
            plate.AddHole(Square(s, 5, 5, 3));
            Assert.Equal(3, plate.Holes.Count);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FindSolidRegions_TrustedHoleInAHole_IsListedAndCutOnce(bool innerFirst)
        {
            Similarity s = Similarity.All2D().First();
            Polygon2d outer = Square(s, 0, 0, 10);
            outer.Reverse();
            Polygon2d big = Square(s, 1, 1, 7), small = Square(s, 3, 3, 2);
            var complex = new PlanarComplex();
            foreach (Polygon2d loop in innerFirst ? new[] { small, big, outer } : new[] { outer, big, small })
                complex.Add(loop);
            var options = PlanarComplex.FindSolidsOptions.Default;
            options.TrustOrientations = true;
            options.AllowOverlappingHoles = false;
            PlanarComplex.SolidRegionInfo info = complex.FindSolidRegions(options);

            GeneralPolygon2d solid = Assert.Single(info.Polygons);
            Assert.Single(solid.Holes);
            Assert.Single(info.DroppedHoles);
            double unit = s.Scale * s.Scale;
            Assert.Equal((100 - 49) * unit, solid.Area, 1e-6 * unit);
        }

        [Fact]
        public void PlanarHoleFiller_CavityWallStoredTwice_ReportsTheOpenLoop()
        {
            static DMesh3 Cube(double half, bool inward)
            {
                var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(half, half, half)), NoSharedVertices = false };
                g.Generate();
                DMesh3 m = g.MakeDMesh();
                if (inward)
                    m.ReverseOrientation();
                return m;
            }
            var mesh = new DMesh3();
            var editor = new MeshEditor(mesh);
            foreach (DMesh3 part in new[] { Cube(5, false), Cube(3.5, true), Cube(3.4, true) })
                editor.AppendMesh(part, out _, -1);
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
            Assert.True(cut.Cut());

            var filler = new PlanarHoleFiller(cut);

            Assert.False(filler.Fill());
            Assert.Equal(1, filler.DroppedHoleLoops);
            Assert.True(filler.OutputHasCracks);
            Assert.Single(new MeshBoundaryLoops(mesh));
        }

        [Fact]
        public void AddHole_WithoutContainmentCheck_AcceptsANestedHole()
        {
            Similarity s = Similarity.All2D().First();
            GeneralPolygon2d plate = Plate(s);
            plate.AddHole(Square(s, 1, 1, 6));
            plate.AddHole(Square(s, 2, 2, 2), bCheckContainment: false);
            Assert.Equal(2, plate.Holes.Count);
        }
    }
}
