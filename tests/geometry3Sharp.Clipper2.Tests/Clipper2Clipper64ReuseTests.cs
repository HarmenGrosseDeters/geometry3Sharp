// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Reflection;
using System.Threading.Tasks;
using g3;
using g3.Clipper2;
using Xunit;
using static geometry3Sharp.Clipper2.Tests.Oracle;

namespace geometry3Sharp.Clipper2.Tests
{
    /// <summary>
    /// Thread-safety, stale-state reset, exception abandonment, cap boundary, determinism, and 2^k scale
    /// bit-identity tests for [ThreadStatic] Clipper64 reuse in Clipper2Polygons.
    /// </summary>
    public class Clipper2Clipper64ReuseTests
    {
        static GeneralPolygon2d MakeRect(double x0, double y0, double x1, double y1)
            => new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1)
            }));

        static GeneralPolygon2d MakeRingWithHole(double outerHalf, double holeHalf, double cx = 0, double cy = 0)
        {
            var gp = MakeRect(cx - outerHalf, cy - outerHalf, cx + outerHalf, cy + outerHalf);
            gp.AddHole(new Polygon2d(new[] {
                new Vector2d(cx - holeHalf, cy - holeHalf),
                new Vector2d(cx - holeHalf, cy + holeHalf),
                new Vector2d(cx + holeHalf, cy + holeHalf),
                new Vector2d(cx + holeHalf, cy - holeHalf)
            }), false, false);
            return gp;
        }

        static GeneralPolygon2d MakePolyWithCollinearMidpoints(double x0, double y0, double x1, double y1)
        {
            double xm = 0.5 * (x0 + x1), ym = 0.5 * (y0 + y1);
            return new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(x0, y0), new Vector2d(xm, y0), new Vector2d(x1, y0),
                new Vector2d(x1, ym), new Vector2d(x1, y1),
                new Vector2d(xm, y1), new Vector2d(x0, y1), new Vector2d(x0, ym)
            }));
        }

        static GeneralPolygon2d MakeStar(int n, double rBase, double rAmp, int lobes, double cx, double cy)
        {
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double t = 2.0 * Math.PI * i / n;
                double r = rBase + rAmp * Math.Sin(lobes * t);
                pts[i] = new Vector2d(cx + r * Math.Cos(t), cy + r * Math.Sin(t));
            }
            return new GeneralPolygon2d(new Polygon2d(pts));
        }

        static Polygon2d MakeRegularPolygon(int n, double r)
        {
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double t = 2.0 * Math.PI * i / n;
                pts[i] = new Vector2d(r * Math.Cos(t), r * Math.Sin(t));
            }
            return new Polygon2d(pts);
        }

        static void AssertBitIdentical(Clipper2Result a, Clipper2Result b, string label)
        {
            Assert.True(a.Status == b.Status, $"{label}: Status mismatch ({a.Status} vs {b.Status})");
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Frame.Scale), BitConverter.DoubleToInt64Bits(b.Frame.Scale));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Frame.Origin.x), BitConverter.DoubleToInt64Bits(b.Frame.Origin.x));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Frame.Origin.y), BitConverter.DoubleToInt64Bits(b.Frame.Origin.y));
            Assert.True(a.Polygons.Count == b.Polygons.Count, $"{label}: polygon count mismatch ({a.Polygons.Count} vs {b.Polygons.Count})");
            for (int i = 0; i < a.Polygons.Count; ++i) {
                AssertRingBitsEqual(a.Polygons[i].Outer, b.Polygons[i].Outer, $"{label} poly[{i}].Outer");
                Assert.Equal(a.Polygons[i].Holes.Count, b.Polygons[i].Holes.Count);
                for (int h = 0; h < a.Polygons[i].Holes.Count; ++h)
                    AssertRingBitsEqual(a.Polygons[i].Holes[h], b.Polygons[i].Holes[h], $"{label} poly[{i}].Hole[{h}]");
            }
            Assert.Equal(a.PolyLines.Count, b.PolyLines.Count);
            for (int i = 0; i < a.PolyLines.Count; ++i) {
                Assert.Equal(a.PolyLines[i].VertexCount, b.PolyLines[i].VertexCount);
                for (int v = 0; v < a.PolyLines[i].VertexCount; ++v) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a.PolyLines[i][v].x), BitConverter.DoubleToInt64Bits(b.PolyLines[i][v].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a.PolyLines[i][v].y), BitConverter.DoubleToInt64Bits(b.PolyLines[i][v].y));
                }
            }
        }

        static void AssertRingBitsEqual(Polygon2d a, Polygon2d b, string label)
        {
            Assert.True(a.VertexCount == b.VertexCount, $"{label}: vertex count mismatch ({a.VertexCount} vs {b.VertexCount})");
            for (int i = 0; i < a.VertexCount; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].x), BitConverter.DoubleToInt64Bits(b[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].y), BitConverter.DoubleToInt64Bits(b[i].y));
            }
        }

        [Fact]
        public void StalePolyTreeFlagAndPreserveCollinearResetBetweenCalls()
        {
            // First run a Boolean (Execute uses PolyTree64, which sets _using_polytree = true on Clipper64)
            var a = new[] { MakeRingWithHole(10, 4, 0, 0), MakeRect(-2, -2, 2, 2) };
            var b = new[] { MakeRingWithHole(10, 4, 5, 0) };
            var first = Clipper2Polygons.Boolean(ClipType.Union, a, b, new Clipper2Options { PreserveCollinear = true });
            Assert.True(first.Ok);
            CheckWellFormed(first);

            // Inspect thread-local cached Clipper64 via reflection: _using_polytree false, PreserveCollinear true, ReverseSolution false
            FieldInfo slotField = typeof(Clipper2Polygons).GetField("t_clipper", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(slotField);
            object cached = slotField.GetValue(null);
            Assert.NotNull(cached);
            Type baseType = cached.GetType().BaseType;
            FieldInfo polyTreeField = baseType.GetField("_using_polytree", BindingFlags.NonPublic | BindingFlags.Instance);
            PropertyInfo preserveProp = baseType.GetProperty("PreserveCollinear", BindingFlags.Public | BindingFlags.Instance);
            PropertyInfo reverseProp = baseType.GetProperty("ReverseSolution", BindingFlags.Public | BindingFlags.Instance);
            Assert.NotNull(polyTreeField);
            Assert.NotNull(preserveProp);
            Assert.NotNull(reverseProp);
            Assert.False((bool)polyTreeField.GetValue(cached));
            Assert.True((bool)preserveProp.GetValue(cached));
            Assert.False((bool)reverseProp.GetValue(cached));

            // Toggle PreserveCollinear = false and true repeatedly on collinear-midpoint polygons
            var colA = new[] { MakePolyWithCollinearMidpoints(0, 0, 10, 10) };
            var colB = new[] { MakePolyWithCollinearMidpoints(20, 0, 30, 10) };

            var rNoCol = Clipper2Polygons.Union(colA, colB, new Clipper2Options { PreserveCollinear = false });
            Assert.True(rNoCol.Ok);
            CheckWellFormed(rNoCol);
            Assert.Equal(2, rNoCol.Polygons.Count);
            Assert.All(rNoCol.Polygons, p => Assert.Equal(4, p.Outer.VertexCount));

            var rKeepCol = Clipper2Polygons.Union(colA, colB, new Clipper2Options { PreserveCollinear = true });
            Assert.True(rKeepCol.Ok);
            CheckWellFormed(rKeepCol);
            Assert.Equal(2, rKeepCol.Polygons.Count);
            Assert.All(rKeepCol.Polygons, p => Assert.Equal(8, p.Outer.VertexCount));

            var rNoColAgain = Clipper2Polygons.Union(colA, colB, new Clipper2Options { PreserveCollinear = false });
            AssertBitIdentical(rNoCol, rNoColAgain, "PreserveCollinear=false repeat");

            // Offset on collinear-midpoint input after PreserveCollinear=false Boolean must match a fresh thread bit-for-bit
            var offAfter = Clipper2Polygons.Offset(colA, 0.0, new Clipper2Options { JoinType = JoinType.Miter });
            Assert.True(offAfter.Ok);
            CheckWellFormed(offAfter);

            Clipper2Result offFresh = null;
            var t = new System.Threading.Thread(() => {
                offFresh = Clipper2Polygons.Offset(colA, 0.0, new Clipper2Options { JoinType = JoinType.Miter });
            });
            t.Start();
            t.Join();
            AssertBitIdentical(offFresh, offAfter, "Zero-delta Offset on collinear ring after PreserveCollinear=false Boolean");
        }

        [Fact]
        public void RegionsLoopClearsBetweenPolygons()
        {
            // Polygon 0 has hole [-4,4]^2; Polygon 1 is an island [-2,2]^2 strictly inside that hole.
            // If Regions fails to call clipper.Clear() between polygons, Polygon 0's hole remains in the
            // clip list and subtracts Polygon 1, dropping the island and reducing area from 352 to 336.
            var polys = new[] { MakeRingWithHole(10, 4, 0, 0), MakeRect(-2, -2, 2, 2) };
            var res = Clipper2Polygons.Union(polys);
            Assert.True(res.Ok);
            CheckWellFormed(res);
            Assert.Equal(2, res.Polygons.Count);
            Assert.Equal(352.0, res.Area, 9);
        }

        [Fact]
        public void ExceptionAfterAcquireAbandonsPooledClipper()
        {
            var subj = new[] { MakeStar(48, 20, 4, 7, 0, 0) };
            var clip = new[] { MakeStar(48, 20, 4, 5, 8, 3) };
            var baseline = Clipper2Polygons.Difference(subj, clip);
            Assert.True(baseline.Ok);
            CheckWellFormed(baseline);

            FieldInfo slotField = typeof(Clipper2Polygons).GetField("t_clipper", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(slotField);
            Assert.NotNull(slotField.GetValue(null));

            // 1. Force an exception inside Execute AFTER AcquireClipper (null Path64 inside subject Paths64)
            MethodInfo execMethod = typeof(Clipper2Polygons).GetMethod("Execute", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(execMethod);
            Type pathsType = execMethod.GetParameters()[2].ParameterType;
            object badSubject = Activator.CreateInstance(pathsType);
            pathsType.GetMethod("Add").Invoke(badSubject, new object[] { null });
            object emptyClip = Activator.CreateInstance(pathsType);
            var dummyResult = new Clipper2Result { Frame = baseline.Frame };

            var execEx = Assert.Throws<TargetInvocationException>(() =>
                execMethod.Invoke(null, new object[] { ClipType.Union, new Clipper2Options(), badSubject, emptyClip, null, dummyResult }));
            Assert.IsType<NullReferenceException>(execEx.InnerException);
            // Slot must be null (abandoned, not returned via ReleaseClipper)
            Assert.Null(slotField.GetValue(null));

            // Recovery after Execute exception
            var afterExec = Clipper2Polygons.Difference(subj, clip);
            AssertBitIdentical(baseline, afterExec, "After Execute exception");
            Assert.NotNull(slotField.GetValue(null));

            // 2. Force an exception inside Regions AFTER AcquireClipper (null hole inside GeneralPolygon2d.Holes)
            MethodInfo regionsMethod = typeof(Clipper2Polygons).GetMethod("Regions", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(regionsMethod);
            var badPoly = MakeRect(0, 0, 10, 10);
            FieldInfo holesField = typeof(GeneralPolygon2d).GetField("holes", BindingFlags.NonPublic | BindingFlags.Instance);
            Assert.NotNull(holesField);
            var holesList = (List<Polygon2d>)holesField.GetValue(badPoly);
            holesList.Add(null);

            var regEx = Assert.Throws<TargetInvocationException>(() =>
                regionsMethod.Invoke(null, new object[] { baseline.Frame, new List<GeneralPolygon2d> { badPoly } }));
            Assert.IsType<NullReferenceException>(regEx.InnerException);
            // Slot must be null (abandoned on exception inside Regions)
            Assert.Null(slotField.GetValue(null));

            // 3. Interleave invalid inputs and empty sets, then verify bit-identical recovery
            var nanPoly = new[] { new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(double.NaN, 0), new Vector2d(1, 0), new Vector2d(0, 1)
            })) };
            Assert.Equal(Clipper2Status.InvalidInput, Clipper2Polygons.Union(nanPoly).Status);
            Assert.Equal(Clipper2Status.InvalidParameter, Clipper2Polygons.Offset(subj, double.PositiveInfinity).Status);
            Assert.True(Clipper2Polygons.Union(Array.Empty<GeneralPolygon2d>()).Ok);
            Assert.True(Clipper2Polygons.Difference(new[] { new GeneralPolygon2d() }, clip).Ok);

            var afterAll = Clipper2Polygons.Difference(subj, clip);
            AssertBitIdentical(baseline, afterAll, "After Regions exception and invalid/empty calls");
            Assert.NotNull(slotField.GetValue(null));
        }

        [Fact]
        public void PoolRetentionCapBoundaryRetainsAtCapAndEvictsPastCap()
        {
            FieldInfo slotField = typeof(Clipper2Polygons).GetField("t_clipper", BindingFlags.NonPublic | BindingFlags.Static);
            FieldInfo capField = typeof(Clipper2Polygons).GetField("MaxPooledClipperVertices", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(slotField);
            Assert.NotNull(capField);
            int cap = (int)capField.GetRawConstantValue();
            Assert.Equal(65536, cap);

            var smallA = new[] { MakeStar(32, 10, 2, 5, 0, 0) };
            var smallB = new[] { MakeStar(32, 10, 2, 7, 3, 2) };
            var baseline = Clipper2Polygons.Xor(smallA, smallB);
            Assert.True(baseline.Ok);
            CheckWellFormed(baseline);

            // Exactly at cap (65536 vertices via BooleanPaths): must retain cached Clipper64
            var atCap = new[] { MakeRegularPolygon(cap, 100.0) };
            var atCapRes = Clipper2Polygons.BooleanPaths(ClipType.Union, atCap, null);
            Assert.True(atCapRes.Ok);
            CheckWellFormed(atCapRes);
            Assert.Single(atCapRes.Polygons);
            Assert.InRange(atCapRes.Area, Math.PI * 9999.0, Math.PI * 10001.0);
            Assert.NotNull(slotField.GetValue(null));

            // One vertex past cap (65537 vertices via BooleanPaths): must evict cached Clipper64
            var pastCap = new[] { MakeRegularPolygon(cap + 1, 100.0) };
            var pastCapRes = Clipper2Polygons.BooleanPaths(ClipType.Union, pastCap, null);
            Assert.True(pastCapRes.Ok);
            CheckWellFormed(pastCapRes);
            Assert.Single(pastCapRes.Polygons);
            Assert.InRange(pastCapRes.Area, Math.PI * 9999.0, Math.PI * 10001.0);
            Assert.Null(slotField.GetValue(null));

            // Subsequent small call repopulates slot and matches baseline bit-for-bit
            var after = Clipper2Polygons.Xor(smallA, smallB);
            AssertBitIdentical(baseline, after, "After cap-boundary eviction");
            Assert.NotNull(slotField.GetValue(null));
        }

        [Fact]
        public void ConcurrentThreadsProduceBitIdenticalResults()
        {
            const int caseCount = 40;
            var rng = new Random(284501);
            var subjects = new List<GeneralPolygon2d>[caseCount];
            var clips = new List<GeneralPolygon2d>[caseCount];
            var ops = new ClipType[caseCount];
            var preserve = new bool[caseCount];
            var allOps = new[] { ClipType.Union, ClipType.Intersection, ClipType.Difference, ClipType.Xor };

            for (int i = 0; i < caseCount; ++i) {
                int n = rng.Next(8, 36);
                subjects[i] = new List<GeneralPolygon2d> {
                    MakeStar(n, 20 + rng.NextDouble() * 10, 4, 3 + (i % 5), rng.NextDouble() * 5, rng.NextDouble() * 5),
                    MakeRingWithHole(15, 6, 4, -3)
                };
                clips[i] = new List<GeneralPolygon2d> {
                    MakeStar(n, 18 + rng.NextDouble() * 10, 3, 4 + (i % 4), rng.NextDouble() * 5 + 3, rng.NextDouble() * 5 - 2)
                };
                ops[i] = allOps[i % 4];
                preserve[i] = (i % 3 == 0);
            }

            var line = new[] { new PolyLine2d(new[] {
                new Vector2d(-30, -10), new Vector2d(0, 5), new Vector2d(30, 12)
            }) };

            var refBool = new Clipper2Result[caseCount];
            var refOff = new Clipper2Result[caseCount];
            var refLine = new Clipper2Result[caseCount];
            for (int i = 0; i < caseCount; ++i) {
                refBool[i] = Clipper2Polygons.Boolean(ops[i], subjects[i], clips[i], new Clipper2Options { PreserveCollinear = preserve[i] });
                refOff[i] = Clipper2Polygons.Offset(subjects[i], (i % 2 == 0) ? 1.5 : -0.75, new Clipper2Options { JoinType = JoinType.Round });
                refLine[i] = Clipper2Polygons.ClipPolyLines(ClipType.Intersection, line, clips[i]);
                Assert.True(refBool[i].Ok);
                Assert.True(refOff[i].Ok);
                Assert.True(refLine[i].Ok);
            }

            const int threadCount = 8;
            var exceptions = new Exception[threadCount];
            Parallel.For(0, threadCount, t => {
                try {
                    for (int pass = 0; pass < 2; ++pass) {
                        for (int k = 0; k < caseCount; ++k) {
                            int i = (k * 7 + t * 5 + pass * 11) % caseCount;
                            var rb = Clipper2Polygons.Boolean(ops[i], subjects[i], clips[i], new Clipper2Options { PreserveCollinear = preserve[i] });
                            AssertBitIdentical(refBool[i], rb, $"T{t} Bool[{i}]");
                            var ro = Clipper2Polygons.Offset(subjects[i], (i % 2 == 0) ? 1.5 : -0.75, new Clipper2Options { JoinType = JoinType.Round });
                            AssertBitIdentical(refOff[i], ro, $"T{t} Off[{i}]");
                            var rl = Clipper2Polygons.ClipPolyLines(ClipType.Intersection, line, clips[i]);
                            AssertBitIdentical(refLine[i], rl, $"T{t} Line[{i}]");
                        }
                    }
                } catch (Exception ex) {
                    exceptions[t] = ex;
                }
            });

            for (int t = 0; t < threadCount; ++t)
                Assert.Null(exceptions[t]);
        }

        [Fact]
        public void PowerOfTwoScaleBitIdentityAndDeterminismUnderReuse()
        {
            var aWithHole = MakeStar(64, 15.0, 3.5, 7, 1.25, -2.5);
            aWithHole.AddHole(new Polygon2d(new[] {
                new Vector2d(-2.0, -5.0), new Vector2d(-2.0, 0.0), new Vector2d(3.0, 0.0), new Vector2d(3.0, -5.0)
            }), false, false);
            var a = new[] { aWithHole };
            var b = new[] { MakeStar(64, 14.0, 2.5, 5, 4.5, 1.0) };

            var r1 = Clipper2Polygons.Difference(a, b);
            var r2 = Clipper2Polygons.Difference(a, b);
            Assert.True(r1.Ok);
            CheckWellFormed(r1);
            AssertBitIdentical(r1, r2, "Repeated call determinism");

            foreach (double s in new[] { 0.125, 8.0, 1024.0 }) {
                var sa = ScalePolys(a, s);
                var sb = ScalePolys(b, s);
                var rs = Clipper2Polygons.Difference(sa, sb);
                Assert.True(rs.Ok);
                CheckWellFormed(rs);
                Assert.Equal(r1.Polygons.Count, rs.Polygons.Count);
                for (int i = 0; i < r1.Polygons.Count; ++i) {
                    AssertScaledRingBitsEqual(r1.Polygons[i].Outer, rs.Polygons[i].Outer, s);
                    Assert.Equal(r1.Polygons[i].Holes.Count, rs.Polygons[i].Holes.Count);
                    for (int h = 0; h < r1.Polygons[i].Holes.Count; ++h)
                        AssertScaledRingBitsEqual(r1.Polygons[i].Holes[h], rs.Polygons[i].Holes[h], s);
                }
            }
        }

        static void AssertScaledRingBitsEqual(Polygon2d unscaled, Polygon2d scaled, double s)
        {
            Assert.Equal(unscaled.VertexCount, scaled.VertexCount);
            for (int v = 0; v < unscaled.VertexCount; ++v) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(unscaled[v].x * s),
                             BitConverter.DoubleToInt64Bits(scaled[v].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(unscaled[v].y * s),
                             BitConverter.DoubleToInt64Bits(scaled[v].y));
            }
        }

        static List<GeneralPolygon2d> ScalePolys(GeneralPolygon2d[] polys, double s)
        {
            var res = new List<GeneralPolygon2d>(polys.Length);
            foreach (var p in polys) {
                var outer = new Vector2d[p.Outer.VertexCount];
                for (int i = 0; i < outer.Length; ++i) outer[i] = p.Outer[i] * s;
                var gp = new GeneralPolygon2d(new Polygon2d(outer));
                foreach (var h in p.Holes) {
                    var hv = new Vector2d[h.VertexCount];
                    for (int i = 0; i < hv.Length; ++i) hv[i] = h[i] * s;
                    gp.AddHole(new Polygon2d(hv), false, false);
                }
                res.Add(gp);
            }
            return res;
        }
    }
}
