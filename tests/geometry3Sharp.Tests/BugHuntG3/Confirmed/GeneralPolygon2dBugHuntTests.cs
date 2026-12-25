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
        public void AddHole_HoleStrictlyInsideExistingHole_Throws()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            Polygon2d outerHole = MakeSquareCW(1, 1, 9, 9);         // area 64
            Polygon2d innerHole = MakeSquareCW(1.5, 1.5, 8.5, 8.5); // area 49, strictly inside outerHole

            gp.AddHole(outerHole, bCheckContainment: true, bCheckOrientation: true);

            Exception ex = Record.Exception(() => gp.AddHole(innerHole, bCheckContainment: true, bCheckOrientation: true));
            Assert.True(ex != null,
                $"Expected AddHole to reject a hole strictly inside an existing hole, but it succeeded (Holes.Count={gp.Holes.Count}, Area={gp.Area}, HoleArea={gp.HoleArea}).");
        }

        [Fact]
        public void AddHole_HoleStrictlyEnclosingExistingHole_Throws()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            Polygon2d innerHole = MakeSquareCW(1.5, 1.5, 8.5, 8.5); // area 49
            Polygon2d outerHole = MakeSquareCW(1, 1, 9, 9);         // area 64, strictly enclosing innerHole

            gp.AddHole(innerHole, bCheckContainment: true, bCheckOrientation: true);

            Exception ex = Record.Exception(() => gp.AddHole(outerHole, bCheckContainment: true, bCheckOrientation: true));
            Assert.True(ex != null,
                $"Expected AddHole to reject a hole strictly enclosing an existing hole, but it succeeded (Holes.Count={gp.Holes.Count}, Area={gp.Area}, HoleArea={gp.HoleArea}).");
        }

        [Fact]
        public void AddHole_EmptyHoleInClockwiseOuter_Throws()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCW(0, 0, 10, 10));
            Polygon2d emptyHole = new Polygon2d();

            Exception ex = Record.Exception(() => gp.AddHole(emptyHole, bCheckContainment: true, bCheckOrientation: true));
            Assert.True(ex != null,
                $"Expected AddHole to reject an empty 0-vertex hole in a CW outer, but it succeeded (Holes.Count={gp.Holes.Count}).");
        }

        [Fact]
        public void AddHole_CollinearZeroAreaHoleInClockwiseOuter_Throws()
        {
            Polygon2d collinearHole = new Polygon2d(new[] {
                new Vector2d(2, 5),
                new Vector2d(5, 5),
                new Vector2d(8, 5)
            });

            // CCW outer rejects this zero-area collinear hole
            GeneralPolygon2d gpCCW = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            Assert.NotNull(Record.Exception(() => gpCCW.AddHole(collinearHole, bCheckContainment: true, bCheckOrientation: true)));

            // CW outer must reject the same zero-area collinear hole symmetrically
            GeneralPolygon2d gpCW = new GeneralPolygon2d(MakeSquareCW(0, 0, 10, 10));
            Exception ex = Record.Exception(() => gpCW.AddHole(collinearHole, bCheckContainment: true, bCheckOrientation: true));
            Assert.True(ex != null,
                $"Expected AddHole to reject a collinear zero-area hole in a CW outer just as it does in a CCW outer, but it succeeded (SignedArea={collinearHole.SignedArea}, Holes.Count={gpCW.Holes.Count}).");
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
        public void DistanceSquared_QueryInsideSolidNearHoleCorner_PointAtMatchesDistanceSquared()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 10, 10));
            gp.AddHole(MakeSquareCW(3, 3, 7, 7));
            Vector2d p = new Vector2d(2, 2); // strictly inside solid; closest boundary point is hole corner (3,3), dist^2 = 2

            double d2 = gp.DistanceSquared(p, out int holeIdx, out int nearSeg, out double nearSegT);
            Segment2d seg = gp.Segment(nearSeg, holeIdx);
            Vector2d nearest = gp.PointAt(nearSeg, nearSegT, holeIdx);
            double actualD2 = nearest.DistanceSquared(p);

            Assert.Equal(0, holeIdx);
            Assert.Equal(2.0, d2, 10);
            Assert.True(Math.Abs(nearSegT) <= seg.Extent + 1e-12 && Math.Abs(actualD2 - d2) < 1e-10,
                $"Expected fNearSegT in [{-seg.Extent}, {seg.Extent}] and PointAt=(3,3) with dist^2=2.0, but got fNearSegT={nearSegT}, PointAt={nearest}, PointAt.DistanceSquared(p)={actualD2}.");
        }

        [Fact]
        public void DistanceSquared_QueryInsideSolidNearHoleCorner_GetNormalMatchesCornerNormal()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 100, 100));
            gp.AddHole(MakeSquareCW(30, 30, 32, 32));
            // Strictly inside solid: dist^2 to outer is 18^2=324, dist^2 to hole corner (30,30) is 12^2+12^2=288
            Vector2d p = new Vector2d(18, 18);

            double d2 = gp.DistanceSquared(p, out int holeIdx, out int nearSeg, out double nearSegT);
            Assert.Equal(0, holeIdx);
            Assert.Equal(288.0, d2, 10);

            Vector2d normal = gp.GetNormal(nearSeg, nearSegT, holeIdx);
            Vector2d expected = new Vector2d(1, 1).Normalized; // inward into CW hole (outward from solid) at corner (30,30)

            Assert.True(normal.Distance(expected) < 1e-6,
                $"Expected corner normal {expected} at hole corner (30,30), but got {normal} (nearSeg={nearSeg}, nearSegT={nearSegT}).");
        }

        [Fact]
        public void Simplify_OuterBulgeContainingHole_PreservesHoleContainment()
        {
            Polygon2d outer = new Polygon2d(new[] {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(5, 10.8),
                new Vector2d(0, 10)
            });
            Polygon2d hole = new Polygon2d(new[] {
                new Vector2d(4.5, 10.1),
                new Vector2d(5.0, 10.6),
                new Vector2d(5.5, 10.1)
            });
            GeneralPolygon2d gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: true, bCheckOrientation: true);
            Assert.True(gp.Outer.Contains(gp.Holes[0]));

            gp.Simplify(clusterTol: 0.0001, lineDeviationTol: 1.0);

            Assert.True(gp.Outer.Contains(gp.Holes[0]),
                $"Expected hole to remain inside Outer after Simplify(), but Outer.Contains(Holes[0]) is false (Outer.VertexCount={gp.Outer.VertexCount}, Area={gp.Area}).");
        }

        [Fact]
        public void Simplify_ConcaveHoleNearOuterNotch_DoesNotCrossOuter()
        {
            Polygon2d outer = new Polygon2d(new[] {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(6, 10),
                new Vector2d(5, 5.5),
                new Vector2d(4, 10),
                new Vector2d(0, 10)
            });
            Polygon2d hole = new Polygon2d(new[] {
                new Vector2d(2, 2),
                new Vector2d(2, 5.7),
                new Vector2d(5, 5.3),
                new Vector2d(8, 5.7),
                new Vector2d(8, 2)
            });
            GeneralPolygon2d gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: true, bCheckOrientation: true);
            Assert.True(gp.Outer.Contains(gp.Holes[0]));

            gp.Simplify(clusterTol: 0.0001, lineDeviationTol: 0.5);

            Assert.True(gp.Outer.Contains(gp.Holes[0]),
                $"Expected hole to remain inside Outer after Simplify(), but Outer.Contains(Holes[0]) is false (Outer.Intersects(Holes[0])={gp.Outer.Intersects(gp.Holes[0])}).");
        }

        [Fact]
        public void Simplify_TwoDisjointHoles_RemainDisjoint()
        {
            GeneralPolygon2d gp = new GeneralPolygon2d(MakeSquareCCW(0, 0, 12, 12));
            Polygon2d hole1 = new Polygon2d(new[] {
                new Vector2d(2, 2),
                new Vector2d(2, 6),
                new Vector2d(6, 5.2),
                new Vector2d(10, 6),
                new Vector2d(10, 2)
            });
            Polygon2d hole2 = new Polygon2d(new[] {
                new Vector2d(5.5, 5.8),
                new Vector2d(6.0, 7.0),
                new Vector2d(6.5, 5.8)
            });
            gp.AddHole(hole1, bCheckContainment: true, bCheckOrientation: true);
            gp.AddHole(hole2, bCheckContainment: true, bCheckOrientation: true);
            Assert.False(gp.Holes[0].Intersects(gp.Holes[1]));

            gp.Simplify(clusterTol: 0.0001, lineDeviationTol: 1.0);

            Assert.False(gp.Holes[0].Intersects(gp.Holes[1]),
                $"Expected disjoint holes to remain disjoint after Simplify(), but Holes[0].Intersects(Holes[1]) is true.");
        }
    }
}
