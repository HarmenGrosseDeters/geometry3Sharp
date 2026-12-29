using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2964: MeshTetrahedralization.SurfaceTolerance, tets of a simplified copy within a tolerance of the input, the wrap if that is refused
    /// (docs/internal/design/TET_SURFACE_TOLERANCE.md). Every success is checked for a valid mesh, the distance both ways, the volume and the angles.
    /// </summary>
    public class TetSurfaceToleranceTests
    {
        const double Tolerance = 0.01;

        static DMesh3 Box(Vector3d min, Vector3d max, int n = 6, bool inward = false)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d((min + max) / 2, (max - min) / 2), EdgeVertices = n }.Generate().MakeDMesh();
            if (inward) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Ball(double radius, int n) { return new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh(); }
        static DMesh3 Both(DMesh3 a, DMesh3 b) { var m = new DMesh3(a); MeshEditor.Append(m, b); return m; }

        static DMesh3 Shape(string name)
        {
            Vector3d o = Vector3d.Zero, one = Vector3d.One;
            switch (name) {
                case "box": return Box(o, one);
                case "slab": return Box(o, new Vector3d(1, 0.8, 0.4));
                case "thin slab": return Box(o, new Vector3d(1, 0.8, 0.1));
                case "ball": return Ball(1, 10);
                case "hollow": return Both(Box(o, one), Box(new Vector3d(0.3, 0.3, 0.3), new Vector3d(0.7, 0.6, 0.6), 3, true));
                case "two": return Both(Box(o, one), Box(new Vector3d(1.5, 0, 0), new Vector3d(2, 1, 1)));
                case "crossing": return Both(Box(o, one), Box(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.5, 0.75, 0.75)));
                case "crossing small": return Both(Box(o, one, 2), Box(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.5, 0.75, 0.75), 2));
                case "open": { DMesh3 m = Box(o, one); m.RemoveTriangle(3); return m; }
                default: throw new ArgumentException(name);
            }
        }
        static double SolidVolume(string name)
        {
            switch (name) { case "box": return 1; case "slab": return 0.32; case "ball": return -1; case "hollow": return 1 - 0.4 * 0.3 * 0.3; case "two": return 1.5; case "crossing": return 1 + 0.5 * 0.25; default: throw new ArgumentException(name); }
        }

        static MeshTetrahedralization Run(DMesh3 m, Action<MeshTetrahedralization> set = null)
        {
            // (a coarse wrap: it is the fallback only)
            var tm = new MeshTetrahedralization(m) { SurfaceTolerance = Tolerance, RelativeAlpha = 5, RelativeOffset = 100 };
            set?.Invoke(tm); tm.Compute();
            return tm;
        }
        static double Volume(TetMesh3 m)
        {
            return m.Tets.Sum(t => { Vector3d a = m.Vertices[t.a]; return (m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a)) / 6; });
        }
        static double Farthest(DMesh3 from, DMesh3 to)
        {
            var tree = new DMeshAABBTree3(to, true); double far = 0;
            foreach (int t in from.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a; from.GetTriVertices(t, ref a, ref b, ref c);
                for (int i = 0; i <= 8; ++i) for (int j = 0; j <= 8 - i; ++j) {
                    Vector3d p = (a * i + b * j + c * (8 - i - j)) / 8; int n = tree.FindNearestTriangle(p);
                    far = Math.Max(far, Math.Sqrt(MeshQueries.TriangleDistance(to, n, p).DistanceSquared));
                }
            }
            return far;
        }
        // surface: the boundary of the solid, if it is not the input itself
        static void AssertWithin(MeshTetrahedralization tm, double volume = -1, DMesh3 surface = null)
        {
            Assert.True(tm.Status == MeshTetrahedralization.TetStatus.Success && tm.SurfaceToleranceRefusal == null, tm.Status + ": " + tm.Error + " / " + tm.SurfaceToleranceRefusal);
            Assert.Null(tm.Error); Assert.Null(tm.Wrap); Assert.NotNull(tm.Targets); Assert.NotNull(tm.Fidelity);
            Assert.Equal(1, tm.Counts["surface_tolerance"]); Assert.DoesNotContain("surface_tolerance_fallback", tm.Counts.Keys);
            Assert.Null(TetMeshQuality.NotValidReason(tm.Result));
            Assert.True(TetMeshQuality.Measure(tm.Result).MinDihedral.Worst1Percent >= 5);
            DMesh3 b = tm.Result.ToSurfaceMesh(), of = surface ?? tm.Mesh; double limit = tm.SurfaceTolerance * tm.Mesh.GetBounds().DiagonalLength, area = b.TriangleIndices().Sum(t => b.GetTriArea(t));
            Assert.InRange(Farthest(b, of), 0, limit * (1 + 1e-9)); Assert.InRange(Farthest(of, b), 0, 2 * limit);
            if (volume >= 0) Assert.InRange(Volume(tm.Result), volume - limit * area, volume + limit * area);
        }
        static void AssertFellBack(MeshTetrahedralization tm, string reason, Action<MeshTetrahedralization> set = null)
        {
            Assert.NotNull(tm.SurfaceToleranceRefusal); Assert.Contains(reason, tm.SurfaceToleranceRefusal);
            Assert.Equal(1, tm.Counts["surface_tolerance_fallback"]); Assert.DoesNotContain("surface_tolerance", tm.Counts.Keys);
            // the same as without the option
            var plain = Run(tm.Mesh, t => { set?.Invoke(t); t.SurfaceTolerance = 0; });
            Assert.Equal(plain.Status, tm.Status);
            // a failure says in Error also why the way within the tolerance was not taken
            Assert.Equal(plain.Status == MeshTetrahedralization.TetStatus.Success ? plain.Error : plain.Error + ". Within SurfaceTolerance: " + tm.SurfaceToleranceRefusal, tm.Error); Assert.Equal(plain.Result == null, tm.Result == null); Assert.Null(plain.SurfaceToleranceRefusal);
            if (plain.Result != null) AssertSame(plain.Result, tm.Result, 1);
        }
        static void AssertSame(TetMesh3 a, TetMesh3 b, double scale)
        {
            Assert.Equal(a.Tets, b.Tets); Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles); Assert.Equal(a.Vertices.Select(v => v * scale), b.Vertices);
        }

        // ---- results ----

        [Theory, InlineData("box"), InlineData("slab"), InlineData("ball"), InlineData("hollow"), InlineData("two")]
        public void TheTetsStayWithinTheTolerance(string name) { AssertWithin(Run(Shape(name)), SolidVolume(name)); }

        [Fact]
        public void CrossingPartsAreJoinedFirst()
        {
            DMesh3 m = Shape("crossing"); MeshTetrahedralization tm = Run(m);
            AssertWithin(tm, SolidVolume("crossing"), ExactMeshBoolean.Resolve(m));
        }

        [Fact]
        public void HollowSpacesStayEmpty_UnlessFilled()
        {
            DMesh3 m = Shape("hollow"); MeshTetrahedralization kept = Run(m), filled = Run(m, t => t.FillEnclosedCavities = true);
            AssertWithin(kept, SolidVolume("hollow")); AssertWithin(filled, 1, Shape("box"));
            bool inside(MeshTetrahedralization tm)
            {
                Vector3d p = new Vector3d(0.51, 0.44, 0.46); List<Vector3d> v = tm.Result.Vertices;
                return tm.Result.Tets.Any(t => { int s = ExactPredicates.Orient3d(v[t.a], v[t.b], v[t.c], v[t.d]); return s * ExactPredicates.Orient3d(p, v[t.b], v[t.c], v[t.d]) >= 0 && s * ExactPredicates.Orient3d(v[t.a], p, v[t.c], v[t.d]) >= 0
                    && s * ExactPredicates.Orient3d(v[t.a], v[t.b], p, v[t.d]) >= 0 && s * ExactPredicates.Orient3d(v[t.a], v[t.b], v[t.c], p) >= 0; });
            }
            Assert.False(inside(kept)); Assert.True(inside(filled));
        }

        [Fact]
        public void OffByDefault_AndForValuesThatAreNoTolerance()
        {
            Assert.Equal(0, new MeshTetrahedralization(Shape("box")).SurfaceTolerance);
            TetMesh3 plain = Run(Shape("box"), t => t.SurfaceTolerance = 0).Result;
            foreach (double off in new[] { -1, double.NaN, double.PositiveInfinity }) {
                MeshTetrahedralization tm = Run(Shape("box"), t => t.SurfaceTolerance = off);
                AssertSame(plain, tm.Result, 1); Assert.Null(tm.SurfaceToleranceRefusal); Assert.DoesNotContain(tm.Counts.Keys, k => k.StartsWith("surface_tolerance"));
            }
        }

        [Fact]
        public void KeepInputSurfaceComesFirst()
        {
            MeshTetrahedralization tm = Run(Box(Vector3d.Zero, Vector3d.One, 3), t => t.KeepInputSurface = true);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.DoesNotContain("surface_tolerance", tm.Counts.Keys);
            var have = new HashSet<Vector3d>(tm.Result.Vertices); Assert.All(tm.Mesh.VertexIndices(), v => Assert.Contains(tm.Mesh.GetVertex(v), have));
        }

        [Fact]
        public void TheInputIsNotChanged()
        {
            DMesh3 m = Shape("ball"), before = new DMesh3(m); Run(m);
            Assert.Equal(before.VertexIndices().Select(v => before.GetVertex(v)), m.VertexIndices().Select(v => m.GetVertex(v)));
            Assert.Equal(before.TriangleIndices().Select(t => before.GetTriangle(t)), m.TriangleIndices().Select(t => m.GetTriangle(t)));
        }

        // a bent wall: the flat triangles of the copy cut into its outer side and stand out from its inner side, so extra and missing volume cancel in the total
        static DMesh3 BentWall(double thickness)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One, 8);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v); double r = 1 + (p.z - 0.5) * thickness;
                m.SetVertex(v, new Vector3d(r * g3.CoreMathPort.CoreMath.Cos(1.5 * p.x), r * g3.CoreMathPort.CoreMath.Sin(1.5 * p.x), 0.4 * p.y));
            }
            return m;
        }

        [Fact]
        public void VolumeLostOnOneSideAndAddedOnTheOther_DoesNotCancel()
        {
            DMesh3 m = BentWall(0.08); Assert.True(TetMeshFidelity.SignedVolume(m) > 0);
            MeshTetrahedralization any = Run(m, t => t.MaxVolumeError = 0);
            AssertWithin(any); Assert.InRange(Math.Abs(any.Fidelity.VolumeDrift), 0, 0.045);      // the total looks right
            Assert.InRange(any.Fidelity.MissingVolume, 0.01, 0.04); Assert.InRange(any.Fidelity.VolumeError, 0.055, 0.1);
            // the same by samples in the box, without booleans
            DMesh3 tets = any.Result.ToSurfaceMesh(); AxisAlignedBox3d b = m.GetBounds(); b.Contain(tets.GetBounds()); var a = new DMeshAABBTree3(m, true); var c = new DMeshAABBTree3(tets, true); int one = 0, inside = 0;
            double fraction(double x) { return x - Math.Floor(x); }
            for (int i = 0; i < 150000; ++i) {
                var p = new Vector3d(b.Min.x + b.Width * fraction(0.5 + 0.8191725133961645 * i), b.Min.y + b.Height * fraction(0.5 + 0.6710436067037893 * i), b.Min.z + b.Depth * fraction(0.5 + 0.5497004779019703 * i));
                bool inA = Math.Abs(a.FastWindingNumber(p)) > 0.5, inC = Math.Abs(c.FastWindingNumber(p)) > 0.5; if (inA) ++inside; if (inA != inC) ++one;
            }
            Assert.InRange(any.Fidelity.VolumeError - (double)one / inside, -0.004, 0.004);
        }
        [Fact]
        public void AWallThatIsTooThinForTheTolerance_GoesToTheWrap() { AssertFellBack(Run(BentWall(0.08)), "the volume is off by"); }

        [Theory, InlineData("ball"), InlineData("crossing small")]
        public void SameUnderSimilarities(string name)
        {
            DMesh3 m = name == "ball" ? Ball(1, 6) : Shape(name); TetMesh3 first = Run(m).Result; double volume = Volume(first);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m); foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                MeshTetrahedralization tm = Run(moved);
                AssertWithin(tm, -1, name == "crossing small" ? ExactMeshBoolean.Resolve(moved) : null);
                if (s.IsExact) AssertSame(first, tm.Result, s.Scale);
                else Assert.InRange(Volume(tm.Result) / (volume * s.Scale * s.Scale * s.Scale), 0.95, 1.05);
            }
        }

        [Theory, InlineData(-200), InlineData(200)]
        public void SameAtExtremeScales(int exponent)
        {
            DMesh3 m = Ball(1, 6); TetMesh3 first = Run(m).Result; double scale = Math.Pow(2, exponent); var far = new DMesh3(m);
            foreach (int v in far.VertexIndices()) far.SetVertex(v, m.GetVertex(v) * scale);
            MeshTetrahedralization tm = Run(far); Assert.True(tm.SurfaceToleranceRefusal == null, tm.SurfaceToleranceRefusal); AssertSame(first, tm.Result, scale);
        }

        [Fact]
        public void ReuseAndRepeatedRunsGiveTheSame()
        {
            MeshTetrahedralization tm = Run(Shape("ball")); TetMesh3 first = tm.Result;
            tm.Compute(); AssertSame(first, tm.Result, 1);
            DMesh3 good = tm.Mesh; tm.Mesh = Shape("open"); tm.Compute(); AssertFellBack(tm, "open");
            tm.Mesh = good; Assert.True(tm.Compute()); AssertWithin(tm); AssertSame(first, tm.Result, 1);
            tm.Mesh = Shape("open"); tm.Compute(); tm.SurfaceTolerance = 0; tm.Compute(); Assert.Null(tm.SurfaceToleranceRefusal);
        }

        // ---- the fallback ----

        [Theory]
        [InlineData("empty", "no triangles"), InlineData("nan", "not finite"), InlineData("point", "no size"), InlineData("open", "open"), InlineData("too many triangles", "SurfaceToleranceMaxTriangles")]
        [InlineData("too many vertices", "vertices, too many"), InlineData("work limit", "split points"), InlineData("split limit", "more than 1 split points"), InlineData("steps", "too much work"), InlineData("visits", "stay below"), InlineData("far", "more than twice the tolerance"), InlineData("angles", "stay below"), InlineData("distance", "do not follow"), InlineData("thin slab", "volume is off")]
        public void FallsBackWithAReason(string name, string reason)
        {
            DMesh3 m = Shape("ball"); Action<MeshTetrahedralization> set = null;
            switch (name) {
                case "empty": m = new DMesh3(); break;
                case "nan": m.SetVertex(2, new Vector3d(1, double.NaN, 0)); break;
                case "point": foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, Vector3d.One); break;
                case "open": m = Shape("open"); break;
                case "too many triangles": set = t => t.SurfaceToleranceMaxTriangles = m.TriangleCount - 1; break;
                case "too many vertices": set = t => t.SurfaceToleranceMaxVertices = 10; break;
                case "work limit": set = t => t.KeepSurfaceMaxEdgeSplits = 0; m = Shape("crossing"); break;
                case "split limit": set = t => t.SurfaceToleranceMaxSplits = 1; m = Shape("crossing"); break;
                case "steps": set = t => t.SurfaceToleranceMaxWork = 100; m = Shape("crossing"); break;
                case "far": set = t => t.SurfaceToleranceMaxFactor = 0.01; break;
                case "visits": set = t => t.SurfaceToleranceMaxVisits = 1; break;         // (without it this ball is solved)
                case "angles": set = t => { t.KeepSurfacePercentileDegrees = 65; t.ImprovePasses = 2; }; m = Shape("box"); break;
                case "thin slab": m = Shape(name); set = t => t.ImprovePasses = 5; break;         // moving its sides by the tolerance changes its volume by more than MaxVolumeError
                case "distance": set = t => { t.MaxRelativeDistance = 1e-5; t.FidelityRetries = 0; }; break;
            }
            MeshTetrahedralization tm = Run(m, set); AssertFellBack(tm, reason, set);
            // an open surface is seen before it is simplified and handed to the exact mesher
            Assert.Equal(name == "work limit" || name == "split limit" || name == "steps", tm.SurfaceToleranceRefusal.StartsWith("KeepInputSurface"));
        }

        [Theory, InlineData(0.02, true), InlineData(0.1, true), InlineData(0.2, true), InlineData(0.1, false)]
        public void APartThatTheJoiningDrops_IsNotLost(double width, bool limits)
        {
            // a box stored inside out through the side of another: the exact joining drops it, and neither its volume nor the parts and holes show that
            DMesh3 ball = Bumpy(1, 6, 0.01); MeshTransforms.Scale(ball, 0.3); MeshTransforms.Translate(ball, new Vector3d(0.5, 0.5, 1));
            DMesh3 m = Both(Both(Box(Vector3d.Zero, Vector3d.One, 4), ball), Box(new Vector3d(0.9, 0.3, 0.3), new Vector3d(1.5, 0.3 + width, 0.3 + width), 3, true));
            Action<MeshTetrahedralization> set = t => { t.FidelityRetries = 0; if (!limits) { t.MaxVolumeError = 0; t.RequireSameTopology = false; } };
            MeshTetrahedralization tm = Run(m, set); AssertFellBack(tm, "inside out", set);
            Assert.True(tm.Result.ToSurfaceMesh().GetBounds().Max.x >= 1.5);       // (the wrap keeps it, up to its end)
        }

        // two boxes and a bar between them that is stored inside out: its corners lie inside the boxes (over 0.1), or on them (0)
        static DMesh3 Bridge(double over, double width, bool insideOut)
        {
            DMesh3 m = Both(Box(Vector3d.Zero, Vector3d.One, 2), Box(new Vector3d(1.6, 0, 0), new Vector3d(2.6, 1, 1), 2));
            return Both(m, Box(new Vector3d(1 - over, 0.3, 0.3), new Vector3d(1.6 + over, 0.3 + width, 0.3 + width), 1, insideOut));
        }

        [Theory, InlineData(0.1, 0.4, true), InlineData(0.1, 0.05, true), InlineData(0.1, 0.05, false), InlineData(0, 0.05, false)]
        public void AnInsideOutBarBetweenTwoParts_IsNotLost(double over, double width, bool limits)
        {
            // no corner of the bar is far from the boxes, so the distance from the corners of the input to the tets does not show the loss
            Action<MeshTetrahedralization> set = t => { t.FidelityRetries = 0; if (!limits) { t.MaxVolumeError = 0; t.RequireSameTopology = false; } };
            MeshTetrahedralization tm = Run(Bridge(over, width, true), set); AssertFellBack(tm, "inside out", set);
            tm = Run(Bridge(over, width, false), set); Assert.Null(tm.SurfaceToleranceRefusal); Assert.InRange(Volume(tm.Result), 1.97 + 0.6 * width * width, 2.03 + 0.6 * width * width);
        }

        [Theory, InlineData(true, 0.5), InlineData(true, 1), InlineData(false, 0.5), InlineData(false, 1)]
        public void AnInsideOutPartThatTouches_IsNotLost(bool insideOut, double height)
        {
            // it fills the gap, or its lower half; without the check its volume would be missing and no corner far away
            DMesh3 m = Both(Both(Box(Vector3d.Zero, Vector3d.One, 1), Box(new Vector3d(1.6, 0, 0), new Vector3d(2.6, 1, 1), 1)), Box(new Vector3d(1, 0, 0), new Vector3d(1.6, 1, height), 1, insideOut));
            Action<MeshTetrahedralization> set = t => { t.FidelityRetries = 0; t.MaxVolumeError = 0; t.RequireSameTopology = false; };
            MeshTetrahedralization tm = Run(m, set);
            if (insideOut) AssertFellBack(tm, "inside out", set); else { Assert.Null(tm.SurfaceToleranceRefusal); Assert.InRange(Volume(tm.Result), 1.97 + 0.6 * height, 2.03 + 0.6 * height); }
        }

        [Fact]
        public void AnInsideOutPartOnItsOwn_IsKept()
        {
            DMesh3 m = Both(Box(Vector3d.Zero, Vector3d.One, 2), Box(new Vector3d(1.2, 0, 0), new Vector3d(1.6, 1, 1), 2, true));
            MeshTetrahedralization tm = Run(m); Assert.Null(tm.SurfaceToleranceRefusal); Assert.InRange(Volume(tm.Result), 1.38, 1.42);
        }

        [Theory, InlineData(0.3, true), InlineData(3, false)]
        public void AnInsideOutRestThinnerThanTheTolerance_IsAllowed(double times, bool solved)
        {
            // rounding and small folds leave such rests on real models: here a thin plate, half in the top of the box
            double h = times * Tolerance * Math.Sqrt(3);
            MeshTetrahedralization tm = Run(Both(Box(Vector3d.Zero, Vector3d.One, 2), Box(new Vector3d(0.3, 0.3, 1 - h), new Vector3d(0.6, 0.6, 1 + h), 2, true)));
            if (solved) Assert.Null(tm.SurfaceToleranceRefusal); else Assert.Contains("inside out", tm.SurfaceToleranceRefusal);
        }

        [Theory, InlineData(0.9, 1.7), InlineData(0.2, 0.8)]
        public void ALooseSheetBetweenTwoPartsOrInOne_GoesToTheWrap(double from, double to)
        {
            // its corners lie inside the parts, so their distance shows nothing
            var sheet = new DMesh3(); foreach (var p in new[] { new Vector3d(from, 0.8, 0.8), new Vector3d(to, 0.8, 0.8), new Vector3d(to, 0.9, 0.8) }) sheet.AppendVertex(p);
            sheet.AppendTriangle(0, 1, 2); MeshTetrahedralization tm = Run(Both(Bridge(0.1, 0.4, false), sheet));
            Assert.Contains("open", tm.SurfaceToleranceRefusal);
        }

        [Fact]
        public void AThinFinStays()
        {
            // about as thick as the tolerance: simplified within a one-sided distance it would be gone, and with a longer way for the boundary points it would shrink
            var rnd = new Random(10); double w = 0.005 + 0.02 * rnd.NextDouble(), h = 0.1 + 0.3 * rnd.NextDouble();
            DMesh3 m = ExactMeshBoolean.Resolve(Both(Box(Vector3d.Zero, Vector3d.One, 5), Box(new Vector3d(0.2, 0.45, 0.8), new Vector3d(0.8, 0.45 + w, 1 + h), 2)));
            MeshTetrahedralization tm = Run(m); AssertWithin(tm); Assert.InRange(Farthest(m, tm.Result.ToSurfaceMesh()) / (Tolerance * m.GetBounds().DiagonalLength), 0, 1.2);
        }

        [Fact]
        public void TheRimOfALensStays()
        {
            // evening out within a one-sided distance takes more of the rim away: 1.76 instead of 1.44 tolerances
            var rnd = new Random(14); double flat = 0.03 + 0.05 * rnd.NextDouble(); DMesh3 m = Bumpy(14, 9, 0); foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x, p.y, p.z * flat)); }
            MeshTetrahedralization tm = Run(m, t => { t.MaxVolumeError = 0; t.RequireSameTopology = false; }); AssertWithin(tm);
            Assert.InRange(Farthest(m, tm.Result.ToSurfaceMesh()) / (Tolerance * m.GetBounds().DiagonalLength), 0, 1.6);
        }

        [Fact]
        public void TheTriangleLimitIsTheLargestSizeTaken()
        {
            DMesh3 m = Shape("box"); AssertWithin(Run(m, t => t.SurfaceToleranceMaxTriangles = m.TriangleCount));
        }

        [Fact]
        public void CancelsInEveryStage_WithoutTheWrap()
        {
            // the exact booleans: the joining, the search for lost parts, the volumes
            foreach (string step in new[] { "the joining", "loses_inside_out", "MeasureVolumesExactly" }) {
                int asked = 0;
                MeshTetrahedralization tm = Run(Shape("crossing small"), t => t.CancelF = () => {
                    string s = new System.Diagnostics.StackTrace().ToString();
                    return s.Contains("Cancellable") && (step == "the joining" ? !s.Contains("loses_inside_out") && !s.Contains("MeasureVolumesExactly") : s.Contains(step)) && ++asked > 0; });
                Assert.True(tm.Status == MeshTetrahedralization.TetStatus.Cancelled, step + ": " + tm.Status + ", asked " + asked); Assert.Equal(1, asked); Assert.Null(tm.Result);
            }
            // the other stages; how often a boolean asks depends on its time, so those calls do not count
            static bool counts() { return !new System.Diagnostics.StackTrace().ToString().Contains("Cancellable"); }
            int calls = 0; Run(Shape("crossing small"), t => t.CancelF = () => { if (counts()) ++calls; return false; }); Assert.True(calls > 20, calls + " calls");
            foreach (int at in Enumerable.Range(0, 12).Select(i => 1 + i * (calls - 1) / 11)) {
                int n = 0; MeshTetrahedralization tm = Run(Shape("crossing small"), t => t.CancelF = () => counts() && ++n >= at);
                Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); Assert.Null(tm.Result); Assert.Null(tm.Targets); Assert.Null(tm.Wrap); Assert.Null(tm.SurfaceToleranceRefusal);
                Assert.DoesNotContain("surface_tolerance_fallback", tm.Counts.Keys);
            }
        }

        // ---- the improvement with a boundary that may move ----

        // the tets of a shape before any improvement, and the improver with the shape as its envelope
        static TetMeshImprover Improver(DMesh3 shape, double distance, Action<TetMeshImprover> set)
        {
            var tm = new MeshTetrahedralization(shape) { KeepInputSurface = true, Improve = false }; Assert.True(tm.Compute(), tm.Error);
            var imp = new TetMeshImprover(tm.Result) { TargetDegrees = 10, MaxPasses = 40, Insertion = true, Contraction = true, InPlaneInsertion = true, StopAtFirstPercentile = 5, MaxAddedPoints = 2000, MaxVisits = 20000,
                EnvelopeTree = new DMeshAABBTree3(shape, true), EnvelopeBounds = new TriangleDeviationBounds(shape) { PatchBound = true }, EnvelopeDistance = distance, BoundarySlideLimit = distance };
            set(imp); imp.Run();
            return imp;
        }
        // a ball with a rough surface: many slivers between surface points
        static DMesh3 Bumpy(int seed, int n = 6, double rough = 0.02)
        {
            var rnd = new Random(seed); DMesh3 m = Ball(1, n); new MergeCoincidentEdges(m).Apply(); m = new DMesh3(m, true);
            foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, m.GetVertex(v) * (1 + rough * (rnd.NextDouble() - 0.5)));
            return m;
        }

        [Theory, InlineData(1), InlineData(2), InlineData(3)]
        public void RememberingRefusedMovesChangesNothing(int seed)
        {
            DMesh3 m = Bumpy(seed); TetMeshImprover with = Improver(m, 0.002, i => { }), without = Improver(m, 0.002, i => i.SlideMemo = false);
            AssertSame(without.Result(), with.Result(), 1); Assert.True(with.SlidesSkipped > 0); Assert.Equal(0, without.SlidesSkipped);
        }

        [Fact]
        public void AMoveRefusedByAnotherSurfaceIsTriedAgain()
        {
            // two parts with a gap far smaller than the tolerance: a move that the other part refuses can work once that part has moved
            DMesh3 a = Bumpy(2008, 4), b = new DMesh3(a); const double flat = 0.55;
            foreach (int v in b.VertexIndices()) { Vector3d p = b.GetVertex(v); b.SetVertex(v, new Vector3d(-p.x, p.y, -p.z)); }
            foreach (int v in a.VertexIndices()) { Vector3d p = a.GetVertex(v), q = b.GetVertex(v); if (p.x > flat) a.SetVertex(v, new Vector3d(0.6 + (p.x - flat) * 0.01, p.y, p.z)); if (q.x < -flat) b.SetVertex(v, new Vector3d(-0.6 + (q.x + flat) * 0.01, q.y, q.z)); }
            MeshTransforms.Translate(b, new Vector3d(a.GetBounds().Max.x - b.GetBounds().Min.x + 0.0005, 0, 0)); DMesh3 m = Both(a, b);
            Action<TetMeshImprover> set = i => { i.TargetDegrees = 20; i.StopAtFirstPercentile = 0; i.MaxPasses = 8; i.MaxAddedPoints = 60; i.MaxVisits = 1000; };
            TetMeshImprover with = Improver(m, 0.002, set), without = Improver(m, 0.002, i => { set(i); i.SlideMemo = false; });
            Assert.True(with.Counts["boundary_refused_self"] > 0); Assert.True(with.SlidesSkipped > 0); AssertSame(without.Result(), with.Result(), 1);
        }

        [Theory, InlineData(1, 15, 0), InlineData(2, 20, 0), InlineData(3, 20, 0), InlineData(3, 20, 120)]
        public void SavedWorkChangesNothing(int seed, double target, double maxDihedral)
        {
            // ReferenceHillClimb tries and computes everything; passes, rescue passes and trials that are undone, with points added inside and on the boundary
            Action<TetMeshImprover> set = i => {
                i.TargetDegrees = target; i.MaxDihedralDegrees = maxDihedral; i.StopAtFirstPercentile = 0; i.MaxPasses = 25; i.RescuePasses = 4; i.MaxAddedPoints = 60;
                i.RescueCompoundPasses = 1; i.RescueCompoundMaxBadTets = 0; i.MaxVisits = 4000;
            };
            TetMeshImprover fast = Improver(Bumpy(seed, 4), 0.002, set), all = Improver(Bumpy(seed, 4), 0.002, i => { set(i); i.ReferenceHillClimb = true; });
            AssertSame(all.Result(), fast.Result(), 1);
            Assert.Equal(all.Counts.OrderBy(c => c.Key, StringComparer.Ordinal), fast.Counts.OrderBy(c => c.Key, StringComparer.Ordinal));
            Assert.Equal(0, all.VisitsSkipped); Assert.Equal(maxDihedral == 0, fast.VisitsSkipped > 0);
            Assert.True(fast.Counts["insertions"] > 0 && fast.Counts["edge_removals"] > 0);
        }

        [Fact]
        public void ASecondRunRemembersNoVisits()
        {
            // a setting changed between two runs can make an operation succeed that failed before
            TetMeshImprover imp = Improver(Bumpy(3, 4), 0.002, i => { i.TargetDegrees = 20; i.StopAtFirstPercentile = 0; i.MaxPasses = 6; i.MaxAddedPoints = 60; });
            Assert.NotEqual(imp.FullRollbackStateForTest(), imp.FullRollbackStateForTest(true));
            imp.MaxPasses = 0; imp.Run(); Assert.Equal(imp.FullRollbackStateForTest(), imp.FullRollbackStateForTest(true));
        }

        [Fact]
        public void TheQualityIsThatOfAllSixAngles()
        {
            // only the arc tangents that can be the largest are computed; compared bit for bit with all six, above all where angles are equal or nearly so
            var rnd = new Random(7); int compared = 0;
            Vector3d[] regular = { new Vector3d(1, 1, 1), new Vector3d(-1, 1, -1), new Vector3d(1, -1, -1), new Vector3d(-1, -1, 1) };
            Vector3d[] corner = { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
            Func<Vector3d> any = () => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            for (int k = 0; k < 40000; ++k) {
                var p = new Vector3d[4]; int kind = k % 5;
                var q = new Quaterniond(any().Normalized, 360 * rnd.NextDouble());
                double jitter = kind < 2 ? Math.Pow(10, -17 + 6 * rnd.NextDouble()) : 0;
                for (int i = 0; i < 4; ++i) p[i] = kind == 0 ? q * regular[i] + jitter * any() : kind == 1 ? q * corner[i] + jitter * any() : any();
                if (kind == 3) p[3] = (p[0] + p[1] + p[2]) / 3 + 1e-9 * any();                         // flat
                if (kind == 4) { p[1] = p[0] + 1e-7 * any(); p[3] = p[2] + 1e-7 * any(); }             // two short edges
                double s = new[] { 1, Math.Pow(2, 90), Math.Pow(2, -90), Math.Pow(2, -130), Math.Pow(2, 150) }[(k / 5) % 5];
                for (int i = 0; i < 4; ++i) p[i] *= s;
                if (ExactPredicates.Orient3d(p[0], p[1], p[2], p[3]) < 0) { Vector3d x = p[0]; p[0] = p[1]; p[1] = x; }
                double all = SmallestOfSix(p[0], p[1], p[2], p[3]);
                Assert.Equal(BitConverter.DoubleToInt64Bits(all), BitConverter.DoubleToInt64Bits(TetMeshImprover.Quality(p[0], p[1], p[2], p[3])));
                if (all > 0) compared++;
            }
            Assert.True(compared > 30000);
        }

        [Fact]
        public void AnAngleLeftOutIsSmallerBeyondRounding()
        {
            var rnd = new Random(11); int leftOut = 0, kept = 0;
            for (int k = 0; k < 200000; ++k) {
                double angle = Math.PI * (k % 3 == 0 ? rnd.NextDouble() : k % 3 == 1 ? Math.Pow(10, -20 * rnd.NextDouble()) : 1 - Math.Pow(10, -16 * rnd.NextDouble()));
                double other = angle - Math.Pow(10, -10 - 7 * rnd.NextDouble()), r = Math.Pow(2, 300 * rnd.NextDouble() - 150), ro = Math.Pow(2, 300 * rnd.NextDouble() - 150);
                double y = r * Math.Abs(Math.Sin(angle)), x = r * Math.Cos(angle), yo = ro * Math.Abs(Math.Sin(other)), xo = ro * Math.Cos(other);
                Assert.False(TetMeshImprover.clearly_behind(y, x, y, x));
                if (!TetMeshImprover.clearly_behind(yo, xo, y, x)) { kept++; continue; }
                leftOut++; Assert.True(Math.Atan2(y, x) - Math.Atan2(yo, xo) > 5e-13);
            }
            Assert.True(leftOut > 20000 && kept > 20000);
        }

        [Fact]
        public void TheLinkConditionIsThatOfThePaper()
        {
            // Dey et al. 1999: what is in the links of both u and w is in the link of the edge (u, w), for vertices, edges and triangles; here from the sets themselves
            List<Index4i> tets = Improver(Bumpy(2, 4), 0.002, i => { i.TargetDegrees = 20; i.StopAtFirstPercentile = 0; i.MaxPasses = 6; i.MaxAddedPoints = 60; }).AliveTets();
            // and by hand, u = 0 and w = 1 with one tet: a shared vertex 4, a shared edge (4, 5) and a shared triangle (4, 5, 6) outside the edge's link
            var hand = new[] { new[] { new Index4i(0, 1, 2, 3), new Index4i(0, 4, 5, 6), new Index4i(1, 4, 7, 8) }, new[] { new Index4i(0, 1, 2, 3), new Index4i(0, 1, 4, 5), new Index4i(0, 2, 4, 6), new Index4i(1, 2, 4, 7) },
                new[] { new Index4i(0, 1, 2, 3), new Index4i(0, 1, 3, 4), new Index4i(0, 1, 2, 4), new Index4i(0, 2, 3, 4), new Index4i(1, 2, 3, 4) }, new[] { new Index4i(0, 1, 2, 3), new Index4i(0, 2, 3, 4), new Index4i(1, 2, 3, 5) } };
            var expected = new[] { false, false, false, true };
            for (int k = 0; k < hand.Length; ++k) Assert.Equal(expected[k], Links(hand[k].ToList()).ok);
            var (_, yes, no) = Links(tets); Assert.True(yes > 100 && no > 100, yes + " " + no);
        }

        // every edge both ways against the definition; ok: the answer for (0, 1)
        static (bool ok, int yes, int no) Links(List<Index4i> tets)
        {
            int n = 1 + tets.Max(t => Math.Max(Math.Max(t.a, t.b), Math.Max(t.c, t.d)));
            var m = new TetMesh3(); for (int i = 0; i < n; ++i) m.Vertices.Add(new Vector3d(i, i * i, i * i * i)); m.Tets.AddRange(tets);
            var imp = new TetMeshImprover(m); var links = new HashSet<string>[n]; int yes = 0, no = 0; bool first = false;
            Func<IEnumerable<int>, IEnumerable<string>> faces = o => { int[] v = o.OrderBy(x => x).ToArray(); return Enumerable.Range(1, (1 << v.Length) - 1).Select(b => string.Join(",", v.Where((_, i) => (b >> i & 1) != 0))); };
            for (int v = 0; v < n; ++v) links[v] = new HashSet<string>(tets.Where(t => t.Contains(v)).SelectMany(t => faces(t.array.Where(x => x != v))));
            foreach (var (u, w) in tets.SelectMany(t => t.array.SelectMany(x => t.array.Where(y => y != x).Select(y => (x, y)))).Distinct()) {
                var edge = new HashSet<string>(tets.Where(t => t.Contains(u) && t.Contains(w)).SelectMany(t => faces(t.array.Where(x => x != u && x != w))));
                bool ok = links[u].Intersect(links[w]).All(edge.Contains); Assert.Equal(ok, imp.link_ok(u, w));
                if (ok) yes++; else no++;
                if (u == 0 && w == 1) first = ok;
            }
            return (first, yes, no);
        }

        static double SmallestOfSix(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (ExactPredicates.Orient3d(a, b, c, d) <= 0) return -1;
            Vector3d[] n = { (c - b).Cross(d - b), (d - a).Cross(c - a), (b - a).Cross(d - a), (c - a).Cross(b - a) };
            double mn = 180;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) mn = Math.Min(mn, 180 - Math.Atan2(n[i].Cross(n[j]).Length, n[i].Dot(n[j])) * (180 / Math.PI));
            return mn;
        }

        [Fact]
        public void AnUndoneTrialLeavesNoMemory()
        {
            // the undo takes the version counts back: a refusal remembered in the trial could be taken for one of a later, other state
            int undone = 0; string before = null; TetMeshImprover imp = null;
            // many trials fail here (19 of 59), so the last digit of the platform's arc tangent cannot leave none
            Improver(Bumpy(3, 4), 0.002, i => {
                imp = i; i.TargetDegrees = 20; i.StopAtFirstPercentile = 0; i.MaxPasses = 6; i.MaxAddedPoints = 30; i.RescueCompoundPasses = 1; i.RescueCompoundMaxBadTets = 0;
                i.CompoundTrialForTest = start => { if (start) before = imp.FullRollbackStateForTest(true); else { ++undone; Assert.Equal(before, imp.FullRollbackStateForTest(true)); } };
            });
            Assert.True(undone > 0);
        }

        [Theory, InlineData(2), InlineData(3), InlineData(5)]
        public void APointAddedToTheBoundaryDoesNotStartItsWayAnew(int seed)
        {
            // the envelope is wide here, so only the limit of the way counts, from the first place of the edge or face that got the point
            DMesh3 m = Bumpy(seed); TetMeshImprover imp = Improver(m, 0.002, i => { i.EnvelopeDistance = 0.1; i.MaxPasses = 15; });
            Assert.InRange(Farthest(imp.Result().ToSurfaceMesh(), m), 0.0019, 0.002 * (1 + 1e-9));
        }

        [Theory, InlineData(1), InlineData(2), InlineData(3)]
        public void TheBoundaryStaysInTheEnvelope(int seed)
        {
            // (the envelope at half of the limit of the way: at the limit itself only the rounding of the distance refused a move, #3898)
            DMesh3 m = Bumpy(seed); const double d = 0.002; TetMeshImprover imp = Improver(m, d, i => { i.EnvelopeDistance = d / 2; });
            Assert.True(imp.Counts["boundary_moves"] > 0 && imp.Counts["boundary_refused_input"] > 0); TetMesh3 r = imp.Result();
            Assert.Null(TetMeshQuality.NotValidReason(r)); Assert.InRange(Farthest(r.ToSurfaceMesh(), m), 0, d / 2 * (1 + 1e-9));
        }

        [Fact]
        public void PolishingEndsOnlyAtTheTarget()
        {
            DMesh3 m = Bumpy(1, 5); TetMeshImprover all = Improver(m, 0.002, i => { }), stop = Improver(m, 0.002, i => i.StallStopAtTarget = 3);
            Assert.Equal(1, stop.Counts["target_reached"]); Assert.True(stop.Counts["stall_stop"] > 0); Assert.True(stop.Counts["passes"] < all.Counts["passes"]);
            Assert.True(TetMeshQuality.Measure(stop.Result()).MinDihedral.Worst1Percent >= 5);
            // a target that is not reached: no pass is saved
            TetMeshImprover miss = Improver(m, 0.002, i => { i.StallStopAtTarget = 3; i.StopAtFirstPercentile = 65; i.MaxVisits = 3000; }), missAll = Improver(m, 0.002, i => { i.StopAtFirstPercentile = 65; i.MaxVisits = 3000; });
            Assert.DoesNotContain("stall_stop", miss.Counts.Keys); AssertSame(missAll.Result(), miss.Result(), 1);
        }

        [Fact]
        public void ATetThatRoundingFlattens_IsLeftToTheImprovement()
        {
            // far from the origin the doubles are coarse: some split points fall into the plane of their tets
            foreach (int seed in new[] { 1, 3 }) {
                DMesh3 m = Bumpy(seed, 4, 1); foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) + new Vector3d(1, 1, 1) * (1L << 49));
                MeshTetrahedralization strict = new MeshTetrahedralization(m) { KeepInputSurface = true }, free = new MeshTetrahedralization(m) { KeepInputSurface = true, Envelope = m, EnvelopeDistance = 0.1 };
                Assert.False(strict.Compute()); Assert.Equal(MeshTetrahedralization.TetStatus.SurfaceNotKept, strict.Status);
                Assert.True(free.Compute(), free.Error); Assert.True(free.Counts["flat_after_rounding"] > 0); Assert.Null(TetMeshQuality.NotValidReason(free.Result));
                // without the improvement nothing could cure it
                free.Improve = false; Assert.False(free.Compute()); Assert.Contains("flat or inverted after rounding", free.Error);
            }
        }
        // ---- FinishSurfaceTolerance ----

        // (Math.Cos and Math.Sin differ in the last digit between systems, and which tets such a cylinder gets hangs on it: a correctly rounded sine and cosine give every system the same input)
        static DMesh3 Cylinder(int slices = 32)
        {
            DMesh3 m = new CappedCylinderGenerator { Slices = slices }.Generate().MakeDMesh(); float step = 360f * MathUtil.Deg2Radf / slices;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v); if (p.x * p.x + p.z * p.z < 0.25) continue;       // (the middle of a cap)
                float angle = (int)Math.Round((Math.Atan2(p.z, p.x) + 2 * Math.PI) % (2 * Math.PI) / step) % slices * step;
                var q = new Vector3d(g3.CoreMathPort.CoreMath.Cos(angle), p.y, g3.CoreMathPort.CoreMath.Sin(angle)); Assert.InRange(q.Distance(p), 0, 1e-15); m.SetVertex(v, q);
            }
            return m;
        }
        static MeshTetrahedralization Finish(DMesh3 m, bool on = true, Action<MeshTetrahedralization> set = null) =>
            Run(m, t => { t.SurfaceTolerance = 0.002; t.FinishSurfaceTolerance = on; set?.Invoke(t); });

        [Theory, InlineData("cylinder"), InlineData("ball")]
        public void FinishingLeavesNoFlatterTets(string name)
        {
            DMesh3 m = name == "ball" ? Ball(1, 12) : Cylinder(64);
            MeshTetrahedralization first = Finish(m, false), done = Finish(m);
            AssertWithin(first); AssertWithin(done);
            Assert.DoesNotContain("surface_tolerance_finish", first.Counts.Keys); Assert.Equal(1, done.Counts["surface_tolerance_finish"]);
            TetQualityStatistics a = TetMeshQuality.Measure(first.Result), b = TetMeshQuality.Measure(done.Result);
            Assert.True(b.MinDihedral.Worst > a.MinDihedral.Worst, a.MinDihedral.Worst + " " + b.MinDihedral.Worst);
            Assert.True(b.MinDihedralBelow5 <= a.MinDihedralBelow5);
            if (name == "cylinder") { Assert.True(a.MinDihedralBelow5 > 0); Assert.Equal(0, b.MinDihedralBelow5); }
            Assert.Equal(done.Targets.WorstMinDihedral, b.MinDihedral.Worst);
        }

        [Fact]
        public void FinishingIsOffByDefault_AndDoesNothingOnTheWrap()
        {
            Assert.False(new MeshTetrahedralization(Shape("box")).FinishSurfaceTolerance);
            MeshTetrahedralization wrap = Run(BentWall(0.08), t => t.FinishSurfaceTolerance = true);
            AssertFellBack(wrap, "the volume is off by", t => t.FinishSurfaceTolerance = true);
            Assert.DoesNotContain("surface_tolerance_finish", wrap.Counts.Keys);
        }

        [Fact]
        public void TetsThatAreNoBetterAreNotUsed()
        {
            DMesh3 m = Cylinder(); MeshTetrahedralization first = Finish(m, false);
            // the finishing run's mesh replaced by one with a tet turned over
            MeshTetrahedralization done = Finish(m, set: t => t.FinishTamperForTest = r => { var x = r.Tets[0]; r.Tets[0] = new Index4i(x.b, x.a, x.c, x.d); return r; });
            Assert.Equal(0, done.Counts["surface_tolerance_finish"]); AssertWithin(done); AssertSame(first.Result, done.Result, 1);
            Assert.Equal(first.Fidelity.VolumeError, done.Fidelity.VolumeError); Assert.Equal(first.Targets.WorstMinDihedral, done.Targets.WorstMinDihedral);
        }

        [Fact]
        public void FinishingIsTheSameEveryTime_AndAtEveryScale()
        {
            DMesh3 m = Cylinder(); MeshTetrahedralization tm = Finish(m); TetMesh3 first = tm.Result;
            Assert.True(tm.Compute()); AssertSame(first, tm.Result, 1);
            AssertSame(first, Finish(m).Result, 1);
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                var moved = new DMesh3(m); foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                AssertSame(first, Finish(moved).Result, s.Scale);
            }
        }

        // CancelF is also polled by a timer while the booleans run, so the number of calls differs from run to run: the cancel is placed relative to marks in the run
        [Fact]
        public void CancelWhileFinishing()
        {
            DMesh3 m = Cylinder(16);     // (one run per check: 32 slices took 18 s, 16 have 22 checks and take 5 s)
            // as the finishing run starts
            bool starting = false;
            MeshTetrahedralization tm = Finish(m, set: t => { t.FinishStartingForTest = () => starting = true; t.CancelF = () => starting; });
            Assert.True(starting); AssertCancelled(tm);
            // at each check of its tets in turn until a run has no check left to cancel at (on a loaded machine the last ones may be skipped)
            int at = 1;
            for (; at < 100; ++at) {
                bool done = false, fired = false; int calls = 0;
                tm = Finish(m, set: t => {
                    t.FinishTamperForTest = r => { done = true; return r; };
                    t.CancelF = () => { if (!done || System.Threading.Interlocked.Increment(ref calls) < at) return false; fired = true; return true; };
                });
                Assert.True(done);
                if (!fired) break;
                AssertCancelled(tm);
            }
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
            Assert.InRange(at, 3, 99);      // there were checks to cancel at
        }

        static void AssertCancelled(MeshTetrahedralization tm)
        {
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); Assert.Null(tm.Result); Assert.Null(tm.Fidelity); Assert.Null(tm.Targets);
            Assert.True(tm.Counts == null || !tm.Counts.ContainsKey("improve_visits") && !tm.Counts.ContainsKey("surface_tolerance"));
        }

        [Fact]
        public void FinishedTetsOffTheSurfaceAreNotUsed()
        {
            DMesh3 m = Cylinder(); MeshTetrahedralization first = Finish(m, false);
            // good tets, but not those of the input: the route's checks refuse them
            MeshTetrahedralization done = Finish(m, set: t => t.FinishTamperForTest = r => { for (int i = 0; i < r.Vertices.Count; ++i) r.Vertices[i] = r.Vertices[i] + new Vector3d(0.25, 0, 0); return r; });
            Assert.Equal(0, done.Counts["surface_tolerance_finish"]); AssertWithin(done); AssertSame(first.Result, done.Result, 1);
            Assert.Equal(first.Fidelity.VolumeError, done.Fidelity.VolumeError); Assert.Equal(first.Fidelity.SurfaceDistance, done.Fidelity.SurfaceDistance);
        }

        // separate tets: `regular` regular ones, and one of each height (a corner over a right triangle: the lower, the flatter)
        static TetMesh3 Tets(int regular, params double[] heights)
        {
            var m = new TetMesh3();
            void add(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                int k = m.Vertices.Count; var x = new Vector3d(10 * m.Tets.Count, 0, 0);
                m.Vertices.Add(a + x); m.Vertices.Add(b + x); m.Vertices.Add(c + x); m.Vertices.Add(d + x);
                m.Tets.Add(new Index4i(k, k + 1, k + 2, k + 3));
                for (int i = 0; i < 4; ++i) m.BoundaryTriangles.Add(new Index3i(k + Delaunay3.FacetIndices[i, 0], k + Delaunay3.FacetIndices[i, 1], k + Delaunay3.FacetIndices[i, 2]));
            }
            for (int i = 0; i < regular; ++i) add(new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, -1, 1), new Vector3d(-1, 1, -1));
            foreach (double h in heights) add(Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0.3, 0.3, h));
            return m;
        }

        [Fact]
        public void FinishedTetsMustBeNoWorseInEveryWay()
        {
            TetMesh3 route = Tets(300, 0.02);
            Assert.Null(TetMeshQuality.NotValidReason(route)); Assert.Equal(1, TetMeshQuality.Measure(route).MinDihedralBelow5);
            Assert.True(MeshTetrahedralization.FinishingIsBetter(route, Tets(300, 0.02), 5));
            Assert.True(MeshTetrahedralization.FinishingIsBetter(route, Tets(300), 5));
            Assert.False(MeshTetrahedralization.FinishingIsBetter(route, Tets(300, 0.01), 5));             // a smaller smallest angle
            Assert.False(MeshTetrahedralization.FinishingIsBetter(route, Tets(300, 0.02, 0.02), 5));       // one more tet below 5 degrees
            Assert.False(MeshTetrahedralization.FinishingIsBetter(route, Tets(50, 0.02), 5));              // more than 1 % of the tets below 5 degrees
            TetMesh3 torn = Tets(300, 0.02); torn.BoundaryTriangles.RemoveAt(0);
            Assert.False(MeshTetrahedralization.FinishingIsBetter(route, torn, 5));                        // not a valid mesh (the angles are the same)
        }
    }
}
