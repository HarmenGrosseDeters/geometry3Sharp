using System;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class gSerializationConfirmedTests
    {
        private static Polygon2d MakeSquare(double x0, double y0, double size, bool ccw)
        {
            Polygon2d p = new Polygon2d();
            if (ccw) {
                p.AppendVertex(new Vector2d(x0, y0));
                p.AppendVertex(new Vector2d(x0 + size, y0));
                p.AppendVertex(new Vector2d(x0 + size, y0 + size));
                p.AppendVertex(new Vector2d(x0, y0 + size));
            } else {
                p.AppendVertex(new Vector2d(x0, y0));
                p.AppendVertex(new Vector2d(x0, y0 + size));
                p.AppendVertex(new Vector2d(x0 + size, y0 + size));
                p.AppendVertex(new Vector2d(x0 + size, y0));
            }
            return p;
        }

        // S01: Store(IParametricCurve2d) in io/gSerialization.cs has no else branch and silently writes 0 bytes
        // without throwing for built-in IParametricCurve2d types such as Ellipse2d.
        [Fact]
        public void S01_StoreIParametricCurve2d_UnsupportedBuiltInCurve_MustNotSilentlyWriteNothing()
        {
            IParametricCurve2d ellipse = new Ellipse2d(new Vector2d(1.0, 2.0), 30.0, 4.0, 2.0);
            using (MemoryStream ms = new MemoryStream()) {
                bool storeThrew = false;
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    try {
                        gSerialization.Store(ellipse, w);
                    } catch (Exception) {
                        storeThrew = true;
                    }
                }
                if (!storeThrew) {
                    Assert.True(ms.Length > 0, "Store(IParametricCurve2d) silently wrote 0 bytes for Ellipse2d.");
                    ms.Position = 0;
                    using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                        IParametricCurve2d restored;
                        gSerialization.Restore(out restored, r);
                        Assert.IsType<Ellipse2d>(restored);
                    }
                }
            }
        }

        // S02: Store(PlanarSolid2d) with an Ellipse2d outer and 2 Circle2d holes silently omits Outer;
        // Restore then misinterprets Holes.Count (2) as the Circle2d type tag for Outer and corrupts stream framing.
        [Fact]
        public void S02_StorePlanarSolid2d_UnsupportedOuterWithTwoHoles_MustNotSilentlyCorruptStream()
        {
            PlanarSolid2d solid = new PlanarSolid2d();
            solid.SetOuter(new Ellipse2d(Vector2d.Zero, 0.0, 10.0, 5.0), false);
            solid.AddHole(new Circle2d(new Vector2d(-3.0, 0.0), 1.0));
            solid.AddHole(new Circle2d(new Vector2d(3.0, 0.0), 1.0));

            using (MemoryStream ms = new MemoryStream()) {
                bool storeThrew = false;
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    try {
                        gSerialization.Store(solid, w);
                    } catch (Exception) {
                        storeThrew = true;
                    }
                }
                if (!storeThrew) {
                    ms.Position = 0;
                    PlanarSolid2d restored = new PlanarSolid2d();
                    using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                        gSerialization.Restore(restored, r);
                    }
                    Assert.IsType<Ellipse2d>(restored.Outer);
                    Assert.Equal(2, restored.Holes.Count);
                }
            }
        }

        // S03: Restore(GeneralPolygon2d) calls AddHole(holepoly, false) leaving bCheckOrientation = true,
        // so a valid GeneralPolygon2d created with AddHole(hole, false, false) (as in curve/CurveUtils2.cs:344)
        // is stored without error but throws on Restore.
        [Fact]
        public void S03_GeneralPolygon2d_RoundTrip_SameOrientationHoleAddedWithoutOrientationCheck()
        {
            GeneralPolygon2d src = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 10.0, true));
            Polygon2d holeSameOrientation = MakeSquare(2.0, 2.0, 4.0, true);
            src.AddHole(holeSameOrientation, false, false);

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                GeneralPolygon2d dst = new GeneralPolygon2d();
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(dst, r);
                }
                Assert.Equal(src.Outer.VertexCount, dst.Outer.VertexCount);
                Polygon2d restoredHole = Assert.Single(dst.Holes);
                Assert.Equal(holeSameOrientation.VertexCount, restoredHole.VertexCount);
                for (int i = 0; i < holeSameOrientation.VertexCount; ++i)
                    Assert.Equal(holeSameOrientation[i], restoredHole[i]);
            }
        }

        // S04: A GeneralPolygon2d built with full checks whose hole collapses to zero area (IsClockwise == false)
        // inside a CCW outer succeeds on Store but throws on Restore because bCheckOrientation defaults to true.
        [Fact]
        public void S04_GeneralPolygon2d_RoundTrip_ZeroAreaDegenerateHoleInCcwOuter()
        {
            GeneralPolygon2d src = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 10.0, true));
            Polygon2d hole = MakeSquare(2.0, 2.0, 4.0, false);
            src.AddHole(hole, true, true);
            // Collapse hole to a collinear segment (zero area)
            hole[2] = new Vector2d(2.0, 6.0);
            hole[3] = new Vector2d(2.0, 2.0);

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                GeneralPolygon2d dst = new GeneralPolygon2d();
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(dst, r);
                }
                Polygon2d restoredHole = Assert.Single(dst.Holes);
                Assert.Equal(4, restoredHole.VertexCount);
            }
        }

        // S05: Restore(GeneralPolygon2d) replaces Outer but does not call ClearHoles(),
        // leaving stale holes from a reused destination attached to the new Outer.
        [Fact]
        public void S05_RestoreGeneralPolygon2d_ReusedDestination_ShouldClearPreviousHoles()
        {
            GeneralPolygon2d dest = new GeneralPolygon2d(MakeSquare(0.0, 0.0, 20.0, true));
            dest.AddHole(MakeSquare(2.0, 2.0, 4.0, false));

            GeneralPolygon2d src = new GeneralPolygon2d(MakeSquare(100.0, 100.0, 5.0, true));

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(dest, r);
                }
            }

            Assert.Equal(new Vector2d(100.0, 100.0), dest.Outer[0]);
            Assert.Empty(dest.Holes);
        }

        // S06: Restore(PlanarSolid2d) replaces Outer but does not clear previous Holes on a reused destination.
        [Fact]
        public void S06_RestorePlanarSolid2d_ReusedDestination_ShouldClearPreviousHoles()
        {
            PlanarSolid2d dest = new PlanarSolid2d();
            dest.SetOuter(new Circle2d(Vector2d.Zero, 10.0), false);
            dest.AddHole(new Circle2d(Vector2d.Zero, 2.0));

            PlanarSolid2d src = new PlanarSolid2d();
            src.SetOuter(new Circle2d(new Vector2d(50.0, 50.0), 3.0), false);

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(dest, r);
                }
            }

            Circle2d outer = Assert.IsType<Circle2d>(dest.Outer);
            Assert.Equal(new Vector2d(50.0, 50.0), outer.Center);
            Assert.Empty(dest.Holes);
        }

        // S07: Restore(DCurve3) overwrites Closed while appending vertices onto existing vertices of a reused DCurve3.
        [Fact]
        public void S07_RestoreDCurve3_ReusedDestination_ShouldReplacePreviousVertices()
        {
            DCurve3 dest = new DCurve3();
            dest.Closed = false;
            dest.AppendVertex(new Vector3d(9, 9, 9));
            dest.AppendVertex(new Vector3d(8, 8, 8));
            dest.AppendVertex(new Vector3d(7, 7, 7));

            DCurve3 src = new DCurve3();
            src.Closed = true;
            src.AppendVertex(new Vector3d(1, 2, 3));
            src.AppendVertex(new Vector3d(4, 5, 6));

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(dest, r);
                }
            }

            Assert.True(dest.Closed);
            Assert.Equal(2, dest.VertexCount);
            Assert.Equal(new Vector3d(1, 2, 3), dest[0]);
            Assert.Equal(new Vector3d(4, 5, 6), dest[1]);
        }

        // S08: Restore(ref ParametricCurveSequence2) overwrites IsClosed while appending curves on a reused destination.
        [Fact]
        public void S08_RestoreParametricCurveSequence2_ReusedDestination_ShouldReplacePreviousCurves()
        {
            ParametricCurveSequence2 dest = new ParametricCurveSequence2();
            dest.IsClosed = false;
            dest.Append(new Segment2d(new Vector2d(0, 0), new Vector2d(1, 0)));
            dest.Append(new Segment2d(new Vector2d(1, 0), new Vector2d(1, 1)));

            ParametricCurveSequence2 src = new ParametricCurveSequence2();
            src.IsClosed = true;
            src.Append(new Circle2d(new Vector2d(5, 5), 2.0));

            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(src, w);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    gSerialization.Restore(ref dest, r);
                }
            }

            Assert.True(dest.IsClosed);
            IParametricCurve2d only = Assert.Single(dest.Curves);
            Assert.IsType<Circle2d>(only);
        }

        // S11: Restore(GeneralPolygon2d) reads raw int counts without rejecting negative values (unlike read_count),
        // silently returning normally with 0 vertices or 0 holes; reachable directly via curve/PolygonFont2d.cs:147.
        [Fact]
        public void S11_RestoreGeneralPolygon2d_NegativeCount_ShouldThrow()
        {
            // Case A: negative outer vertex count
            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    w.Write(-1);
                    w.Write(0);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new GeneralPolygon2d(), r));
                }
            }

            // Case B: valid outer, negative hole_count
            using (MemoryStream ms = new MemoryStream()) {
                using (BinaryWriter w = new BinaryWriter(ms, Encoding.UTF8, true)) {
                    gSerialization.Store(MakeSquare(0.0, 0.0, 10.0, true), w);
                    w.Write(-2);
                }
                ms.Position = 0;
                using (BinaryReader r = new BinaryReader(ms, Encoding.UTF8, true)) {
                    Assert.ThrowsAny<Exception>(() => gSerialization.Restore(new GeneralPolygon2d(), r));
                }
            }
        }
    }
}
