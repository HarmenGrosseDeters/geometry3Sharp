using System;
using g3;
using Godot;
using Xunit;

namespace geometry3Sharp.Godot.Tests
{
    public class GodotPolygon2dInteropTests
    {
        static Polygon2d Rect(double x0, double y0, double x1, double y1)
            => new Polygon2d(new[]
            {
                new Vector2d(x0, y0),
                new Vector2d(x1, y0),
                new Vector2d(x1, y1),
                new Vector2d(x0, y1)
            });

        static double SignedArea(Vector2[] pts)
        {
            double sum = 0.0;
            for (int i = 0; i < pts.Length; ++i)
            {
                Vector2 a = pts[i];
                Vector2 b = pts[(i + 1) % pts.Length];
                sum += (double)a.X * b.Y - (double)b.X * a.Y;
            }
            return 0.5 * sum;
        }

        static ConstrainedMesh2 MakeRoomWithHole()
        {
            var input = new ConstrainedMesh2Input();
            void AddRing(Polygon2d ring, bool hole)
            {
                var ids = new int[ring.VertexCount];
                for (int i = 0; i < ids.Length; ++i)
                {
                    ids[i] = input.Points.Count;
                    input.Points.Add(ring[i]);
                }
                input.Rings.Add(new Mesh2Ring(ids, hole));
            }

            AddRing(Rect(0, 0, 20, 20), false);
            AddRing(Rect(6, 6, 14, 14), true);
            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            return res.Mesh;
        }

        [Fact]
        public void Polygon2d_RoundTrips_WithFlipYAndUtmOffset()
        {
            var origin = new Vector2d(632117.25, 5712043.5);
            Polygon2d src = Rect(origin.x, origin.y, origin.x + 4.0, origin.y + 3.0);
            Assert.Equal(12.0, src.SignedArea, 12);

            Vector2[] yUp = src.ToGodot(flipY: false, originOffset: origin);
            Assert.Equal(12.0, SignedArea(yUp), 6);
            Polygon2d backUp = yUp.ToPolygon2d(flipY: false, originOffset: origin);
            Assert.Equal(src.Vertices, backUp.Vertices);

            // flipY negates Y without reversing vertex order: numeric shoelace flips, exact inverse restores order + sign.
            Vector2[] yDown = src.ToGodot(flipY: true, originOffset: origin);
            Assert.Equal(-12.0, SignedArea(yDown), 6);
            Assert.Equal(new Vector2(4.0f, -3.0f), yDown[2]);
            Polygon2d backDown = yDown.ToPolygon2d(flipY: true, originOffset: origin);
            Assert.Equal(12.0, backDown.SignedArea, 12);
            Assert.Equal(src.Vertices, backDown.Vertices);
        }

        [Fact]
        public void GeneralPolygon2d_WithHole_PreservesContainmentAndOppositeWinding()
        {
            var outer = Rect(0, 0, 10, 10);
            var hole = Rect(3, 3, 7, 7);
            hole.Reverse(); // CW hole inside CCW outer
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: true, bCheckOrientation: true);
            Assert.Equal(84.0, gp.Area, 12);

            GodotPolygonWithHoles packed = gp.ToGodot(flipY: true);
            Assert.Single(packed.Holes);
            Assert.Equal(-100.0, SignedArea(packed.Outer), 6);
            Assert.Equal(16.0, SignedArea(packed.Holes[0]), 6);

            GeneralPolygon2d back = packed.ToGeneralPolygon2d(flipY: true, checkContainment: true, checkOrientation: true);
            Assert.Equal(84.0, back.Area, 12);
            Assert.Equal(outer.Vertices, back.Outer.Vertices);
            Assert.Equal(hole.Vertices, back.Holes[0].Vertices);
        }

        [Fact]
        public void PolyLine2d_PreservesOrderUnderFlipY()
        {
            var line = new PolyLine2d(new[] { new Vector2d(1, 2), new Vector2d(3, 5), new Vector2d(8, -1) });
            Vector2[] g = line.ToGodot(flipY: true);
            Assert.Equal(new Vector2(1, -2), g[0]);
            Assert.Equal(new Vector2(3, -5), g[1]);
            Assert.Equal(new Vector2(8, 1), g[2]);

            PolyLine2d back = g.ToPolyLine2d(flipY: true);
            Assert.Equal(line.Vertices, back.Vertices);
        }

        [Fact]
        public void Visibility2d_AndNavMeshPath2d_ConvertResultsAndRejectFailures()
        {
            ConstrainedMesh2 room = MakeRoomWithHole();

            var vis = new Visibility2d(room);
            Visibility2dResult visOk = vis.Compute(new Vector2d(3, 10));
            Assert.True(visOk.Ok);
            Vector2[] visPts = visOk.ToGodot(flipY: true);
            Assert.True(visPts.Length >= 4);
            Assert.True(SignedArea(visPts) < 0.0); // CCW in Y-up -> negated shoelace in Y-down

            Visibility2dResult visFail = vis.Compute(new Vector2d(10, 10)); // inside hole
            Assert.False(visFail.Ok);
            Assert.Throws<InvalidOperationException>(() => visFail.ToGodot());

            var nav = new NavMeshPath2d(room);
            NavPathResult navOk = nav.Find(new Vector2d(2, 10), new Vector2d(18, 10));
            Assert.True(navOk.Ok);
            Vector2[] path = navOk.ToGodot(flipY: true);
            Assert.True(path.Length >= 3);
            Assert.Equal(new Vector2(2, -10), path[0]);
            Assert.Equal(new Vector2(18, -10), path[path.Length - 1]);

            NavPathResult navFail = nav.Find(new Vector2d(10, 10), new Vector2d(18, 10));
            Assert.False(navFail.Ok);
            Assert.Throws<InvalidOperationException>(() => navFail.ToGodot());
        }

        [Fact]
        public void InvalidInputs_ThrowCleanly()
        {
            Assert.Throws<ArgumentNullException>(() => ((Polygon2d)null!).ToGodot());
            Assert.Throws<ArgumentNullException>(() => ((GeneralPolygon2d)null!).ToGodot());
            Assert.Throws<ArgumentNullException>(() => ((PolyLine2d)null!).ToGodot());

            var nanPoly = new Polygon2d(new[] { new Vector2d(double.NaN, 0), new Vector2d(1, 0), new Vector2d(0, 1) });
            Assert.Throws<ArgumentException>(() => nanPoly.ToGodot());

            var overflowPoly = new Polygon2d(new[] { new Vector2d(1e40, 0), new Vector2d(0, 0), new Vector2d(0, 1) });
            Assert.Throws<ArgumentException>(() => overflowPoly.ToGodot());

            Assert.Throws<ArgumentException>(() => new[] { new Vector2(float.PositiveInfinity, 0) }.ToPolygon2d());
            Assert.Throws<ArgumentException>(() => new[] { new Vector2(0, 0) }.ToPolyLine2d(originOffset: new Vector2d(double.NaN, 0)));

            var gpNullHole = new GeneralPolygon2d(Rect(0, 0, 10, 10));
            gpNullHole.AddHole(null!, bCheckContainment: false, bCheckOrientation: false);
            Assert.Throws<ArgumentException>(() => gpNullHole.ToGodot());
        }

        [Fact]
        public void MultiHole_EyeOnWall_NoPath_StartOutside_AndOriginOffsets()
        {
            // Multi-hole GeneralPolygon2d with two disjoint CW holes.
            var outer = Rect(0, 0, 20, 10);
            var h1 = Rect(2, 2, 6, 8);
            var h2 = Rect(12, 2, 18, 8);
            h1.Reverse();
            h2.Reverse();
            var multi = new GeneralPolygon2d(outer);
            multi.AddHole(h1, bCheckContainment: true, bCheckOrientation: true);
            multi.AddHole(h2, bCheckContainment: true, bCheckOrientation: true);

            GodotPolygonWithHoles packed = multi.ToGodot(flipY: true);
            Assert.Equal(2, packed.Holes.Length);
            GeneralPolygon2d back = packed.ToGeneralPolygon2d(flipY: true, checkContainment: true, checkOrientation: true);
            Assert.Equal(multi.Area, back.Area, 12);
            Assert.Equal(2, back.Holes.Count);

            // Visibility2d EyeOnWall & originOffset.
            ConstrainedMesh2 room = MakeRoomWithHole();
            var vis = new Visibility2d(room);
            Visibility2dResult onWall = vis.Compute(new Vector2d(0, 10));
            Assert.Equal(Visibility2dStatus.EyeOnWall, onWall.Status);
            Assert.Throws<InvalidOperationException>(() => onWall.ToGodot());

            var offset = new Vector2d(2.0, 4.0);
            Visibility2dResult visOk = vis.Compute(new Vector2d(3, 10));
            Assert.True(visOk.Ok);
            Vector2[] visShifted = visOk.ToGodot(flipY: true, originOffset: offset);
            Assert.Equal(visOk.Polygon.Vertices.Count, visShifted.Length);
            Assert.Equal(visOk.Polygon.Vertices[0].ToGodot(offset, flipY: true), visShifted[0]);

            // NavMeshPath2d StartOutside, originOffset, and NoPath across disconnected outer rings.
            var nav = new NavMeshPath2d(room);
            NavPathResult startOut = nav.Find(new Vector2d(-5, 10), new Vector2d(18, 10));
            Assert.Equal(NavPathStatus.StartOutside, startOut.Status);
            Assert.Throws<InvalidOperationException>(() => startOut.ToGodot());

            NavPathResult navOk = nav.Find(new Vector2d(2, 10), new Vector2d(18, 10));
            Vector2[] navShifted = navOk.ToGodot(flipY: true, originOffset: offset);
            Assert.Equal(new Vector2(0.0f, -6.0f), navShifted[0]);
            Assert.Equal(new Vector2(16.0f, -6.0f), navShifted[navShifted.Length - 1]);

            var twoRoomsInput = new ConstrainedMesh2Input();
            void AddOuter(Polygon2d r)
            {
                var ids = new int[r.VertexCount];
                for (int i = 0; i < ids.Length; ++i)
                {
                    ids[i] = twoRoomsInput.Points.Count;
                    twoRoomsInput.Points.Add(r[i]);
                }
                twoRoomsInput.Rings.Add(new Mesh2Ring(ids, false));
            }
            AddOuter(Rect(0, 0, 5, 5));
            AddOuter(Rect(10, 0, 15, 5));
            var twoRoomsRes = new ConstrainedDelaunayMesh2().Compute(twoRoomsInput);
            Assert.Equal(Triangulation2Status.Success, twoRoomsRes.Status);
            NavPathResult noPath = new NavMeshPath2d(twoRoomsRes.Mesh).Find(new Vector2d(2, 2), new Vector2d(12, 2));
            Assert.Equal(NavPathStatus.NoPath, noPath.Status);
            Assert.Throws<InvalidOperationException>(() => noPath.ToGodot());
        }
    }
}
