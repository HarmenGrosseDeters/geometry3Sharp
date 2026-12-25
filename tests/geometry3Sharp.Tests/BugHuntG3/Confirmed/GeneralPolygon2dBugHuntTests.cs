using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class GeneralPolygon2dBugHuntTests
    {
        private static Polygon2d MakeSquareCCW(double x0, double y0, double x1, double y1)
        {
            return new Polygon2d(new[] {
                new Vector2d(x0, y0),
                new Vector2d(x1, y0),
                new Vector2d(x1, y1),
                new Vector2d(x0, y1)
            });
        }

        private static Polygon2d MakeSquareCW(double x0, double y0, double x1, double y1)
        {
            return new Polygon2d(new[] {
                new Vector2d(x0, y0),
                new Vector2d(x0, y1),
                new Vector2d(x1, y1),
                new Vector2d(x1, y0)
            });
        }

        [Fact]
        public void AddHole_NestedOrEnclosingHole_Throws()
        {
            // Case 1: new hole strictly inside existing hole.
            GeneralPolygon2d gp1 = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            gp1.AddHole(MakeSquareCW(1, 1, 9, 9), bCheckContainment: true, bCheckOrientation: true);
            Exception exInside = Record.Exception(() => gp1.AddHole(MakeSquareCW(1.5, 1.5, 8.5, 8.5), bCheckContainment: true, bCheckOrientation: true));

            // Case 2: new hole strictly enclosing existing hole.
            GeneralPolygon2d gp2 = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            gp2.AddHole(MakeSquareCW(1.5, 1.5, 8.5, 8.5), bCheckContainment: true, bCheckOrientation: true);
            Exception exEnclosing = Record.Exception(() => gp2.AddHole(MakeSquareCW(1, 1, 9, 9), bCheckContainment: true, bCheckOrientation: true));

            Assert.True(exInside != null && exEnclosing != null,
                $"Expected AddHole to reject nested/enclosing holes, but succeeded (inside: Holes={gp1.Holes.Count}, Area={gp1.Area}; enclosing: Holes={gp2.Holes.Count}, Area={gp2.Area}).");
        }

        [Fact]
        public void AddHole_ZeroAreaOrEmptyHoleInClockwiseOuter_Throws()
        {
            Polygon2d emptyHole = new Polygon2d();
            Polygon2d collinearHole = new Polygon2d(new[] {
                new Vector2d(2, 5),
                new Vector2d(5, 5),
                new Vector2d(8, 5)
            });

            // CCW outer rejects both.
            GeneralPolygon2d gpCCW = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            Assert.NotNull(Record.Exception(() => gpCCW.AddHole(emptyHole, bCheckContainment: true, bCheckOrientation: true)));
            Assert.NotNull(Record.Exception(() => gpCCW.AddHole(collinearHole, bCheckContainment: true, bCheckOrientation: true)));

            // CW outer must reject both symmetrically rather than misclassifying SignedArea == 0 as CCW.
            GeneralPolygon2d gpCW1 = new GeneralPolygon2d(MakeSquareCW(0, 0, 10, 10));
            Exception exEmpty = Record.Exception(() => gpCW1.AddHole(emptyHole, bCheckContainment: true, bCheckOrientation: true));
            GeneralPolygon2d gpCW2 = new GeneralPolygon2d(MakeSquareCW(0, 0, 10, 10));
            Exception exCollinear = Record.Exception(() => gpCW2.AddHole(collinearHole, bCheckContainment: true, bCheckOrientation: true));

            Assert.True(exEmpty != null && exCollinear != null,
                $"Expected AddHole to reject empty and zero-area collinear holes in a CW outer, but succeeded (empty Holes={gpCW1.Holes.Count}; collinear Holes={gpCW2.Holes.Count}).");
        }

        [Fact]
        public void Area_AfterOuterReversedInPlace_SubtractsHoleArea()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(-5, -5, 5, 5)); // area 100
            gp.AddHole(MakeSquareCW(-2, -2, 2, 2)); // area 16
            Assert.Equal(84.0, gp.Area, 10);

            gp.Outer.Reverse();

            Assert.False(gp.Contains(new Vector2d(0, 0)));
            Assert.True(gp.Contains(new Vector2d(4, 0)));
            Assert.Equal(16.0, gp.HoleArea, 10);
            Assert.True(Math.Abs(gp.Area - 84.0) < 1e-10,
                $"Expected Area = 84.0 (Outer.Area 100 - HoleArea 16) after gp.Outer.Reverse(), but got {gp.Area}.");
        }

        [Fact]
        public void Contains_EmptyPolygon_ConsistentWithAndWithoutHoles()
        {
            GeneralPolygon2d gpNoHole = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            GeneralPolygon2d gpWithHole = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            gpWithHole.AddHole(MakeSquareCW(3, 3, 7, 7));

            Polygon2d empty = new Polygon2d();
            bool withoutHole = gpNoHole.Contains(empty);
            bool withHole = gpWithHole.Contains(empty);

            Assert.True(withoutHole == withHole,
                $"Expected Contains(emptyPolygon) to be consistent with/without holes, but got {withoutHole} without holes and {withHole} with a hole.");
        }

        [Fact]
        public void Simplify_PreservesHoleContainmentAndDisjointness()
        {
            // Case 1: outer bulge containing hole collapses, leaving hole outside Outer.
            Polygon2d outer1 = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(5, 10.8), new Vector2d(0, 10)
            });
            Polygon2d hole1 = new Polygon2d(new[] {
                new Vector2d(4.5, 10.1), new Vector2d(5.0, 10.6), new Vector2d(5.5, 10.1)
            });
            GeneralPolygon2d gp1 = new GeneralPolygon2d(outer1);
            gp1.AddHole(hole1, true, true);
            gp1.Simplify(0.0001, 1.0);

            // Case 2: concave hole simplifies across Outer's notch.
            Polygon2d outer2 = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10),
                new Vector2d(6, 10), new Vector2d(5, 5.5), new Vector2d(4, 10), new Vector2d(0, 10)
            });
            Polygon2d hole2 = new Polygon2d(new[] {
                new Vector2d(2, 2), new Vector2d(2, 5.7), new Vector2d(5, 5.3), new Vector2d(8, 5.7), new Vector2d(8, 2)
            });
            GeneralPolygon2d gp2 = new GeneralPolygon2d(outer2);
            gp2.AddHole(hole2, true, true);
            gp2.Simplify(0.0001, 0.5);

            // Case 3: two disjoint holes simplify into intersection.
            GeneralPolygon2d gp3 = new GeneralPolygon2d(MakeSquareCCW(0, 0, 12, 12));
            gp3.AddHole(new Polygon2d(new[] {
                new Vector2d(2, 2), new Vector2d(2, 6), new Vector2d(6, 5.2), new Vector2d(10, 6), new Vector2d(10, 2)
            }), true, true);
            gp3.AddHole(new Polygon2d(new[] {
                new Vector2d(5.5, 5.8), new Vector2d(6.0, 7.0), new Vector2d(6.5, 5.8)
            }), true, true);
            gp3.Simplify(0.0001, 1.0);

            Assert.True(gp1.Outer.Contains(gp1.Holes[0]) && gp2.Outer.Contains(gp2.Holes[0]) && !gp3.Holes[0].Intersects(gp3.Holes[1]),
                $"Expected Simplify to preserve hole containment and disjointness, but got bulgeContains={gp1.Outer.Contains(gp1.Holes[0])}, notchContains={gp2.Outer.Contains(gp2.Holes[0])}, holesIntersect={gp3.Holes[0].Intersects(gp3.Holes[1])}.");
        }
    }
}
