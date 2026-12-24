using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class GroundSectionTests
    {
        readonly ITestOutputHelper _out;
        public GroundSectionTests(ITestOutputHelper output) => _out = output;

        const double Depth = 480.0, Step = 5.0;

        /// <summary> ground at 50 m over the whole depth table: the seam lies 347 to 417 m below the reference horizon </summary>
        static DgmTileStore Flat() => DgmTileStore.CreateFlatForTest(-600, 150, 50, tiles: 1);

        /// <summary> the flat ground with a pit of 40 m radius rings down to the seam and a heap on top, the original captured before </summary>
        static DgmTileStore Dug()
        {
            var store = DgmTileStore.CreateFlatForTest(-600, 150, 50, tiles: 1);
            store.GeologyHorizonShiftM = 320.0;   // puts the seam 27 m below the ground
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 60.0, 0.0, 70.0, 1.0, out double removed);
            Assert.True(removed > 0);
            store.DumpHeap(750, 500, 60000, 0.6, out double height);
            Assert.True(height > 5);
            return store;
        }

        static (double s, double z) InPlane(Vector3d v, Vector2 a, Vector2 b)
        {
            double ux = b.X - a.X, uy = b.Y - a.Y, len = Math.Sqrt(ux * ux + uy * uy);
            Assert.InRange(((v.x - a.X) * -uy + (v.y - a.Y) * ux) / len, -1e-6, 1e-6);   // every face vertex lies in the plane
            return (((v.x - a.X) * ux + (v.y - a.Y) * uy) / len, v.z);
        }

        /// <summary>
        /// Points of the plane against the store: below the ground every point is in exactly one face of its material class, above the ground in none.
        /// Points within <c>margin</c> of a horizon or the ground are not judged (the faces are straight between two samples).
        /// </summary>
        /// <param name="unmoved">a store whose heights are the ground that was never moved; null = the store's original</param>
        static (int judged, Dictionary<int, int> byClass) Judge(GroundSection section, DgmTileStore store, Vector2 a, Vector2 b, DgmTileStore unmoved = null)
        {
            var tris = new List<(int cls, (double s, double z) p, (double s, double z) q, (double s, double z) r)>();
            foreach (var f in section.Faces)
                foreach (int t in f.Mesh.TriangleIndices()) {
                    Vector3d p = default, q = default, r = default;
                    f.Mesh.GetTriVertices(t, ref p, ref q, ref r);
                    tris.Add((f.Class, InPlane(p, a, b), InPlane(q, a, b), InPlane(r, a, b)));
                }
            double Side((double s, double z) p, (double s, double z) q, double s, double z) => (q.s - p.s) * (z - p.z) - (q.z - p.z) * (s - p.s);
            var original = unmoved ?? store.Original;
            var random = new Random(7);
            double length = Vector2.Distance(a, b);
            int judged = 0;
            var byClass = new Dictionary<int, int>();
            for (int n = 0; n < 6000; ++n) {
                double s = random.NextDouble() * length, t = s / length;
                double x = a.X + (b.X - a.X) * t, y = a.Y + (b.Y - a.Y) * t;
                double ground = store.SampleHeight(x, y), floor = store.LocalHorizonZRef(x, y) - Depth;
                double z = floor - 5 + random.NextDouble() * (ground + 15 - floor);
                // margin: the ground between the neighbouring samples, and the dip of the horizons
                double lo = ground, hi = ground;
                for (double d = -Step; d <= Step; d += 0.5) {
                    double g = store.SampleHeight(x + (b.X - a.X) / length * d, y + (b.Y - a.Y) / length * d);
                    lo = Math.Min(lo, g); hi = Math.Max(hi, g);
                }
                if (z > lo - 0.3 && z < hi + 0.3 || Math.Abs(z - floor) < 0.3) continue;
                if (original != null && Math.Abs(z - original.SampleHeight(x, y)) < 0.3 + (hi - lo)) continue;
                bool nearHorizon = false;
                for (int k = 0; k < store.LayerBandCount; ++k) {
                    var band = store.LayerBand(k, x, y);
                    nearHorizon |= Math.Abs(z - band.zTop) < 0.3 || Math.Abs(z - band.zBot) < 0.3;
                }
                if (nearHorizon) continue;
                var hits = tris.Where(k => {
                    double d0 = Side(k.p, k.q, s, z), d1 = Side(k.q, k.r, s, z), d2 = Side(k.r, k.p, s, z);
                    return d0 > 0 && d1 > 0 && d2 > 0 || d0 < 0 && d1 < 0 && d2 < 0;
                }).Select(k => k.cls).ToList();
                ++judged;
                if (z > hi || z < floor) {
                    Assert.True(hits.Count == 0, $"face above the ground or below the floor at s={s:F2} z={z:F2}");
                    continue;
                }
                int expected = original != null && z > original.SampleHeight(x, y) ? 4 : store.LayerClassAt(x, y, z);
                Assert.True(hits.Count == 1 && hits[0] == expected, $"s={s:F2} z={z:F2}: expected class {expected}, got [{string.Join(",", hits)}]");
                byClass[expected] = byClass.GetValueOrDefault(expected) + 1;
            }
            return (judged, byClass);
        }

        static double Area(GroundSection section)
        {
            double sum = 0;
            foreach (var f in section.Faces)
                foreach (int t in f.Mesh.TriangleIndices())
                    sum += f.Mesh.GetTriArea(t);
            return sum;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FlatGround_ShowsEveryLayerAtItsDepth(bool northSouth)
        {
            var store = Flat();
            Vector2 a = northSouth ? new Vector2(400, 0) : new Vector2(0, 400), b = northSouth ? new Vector2(400, 1000) : new Vector2(1000, 400);
            var section = GroundSection.Compute(store, store.Original, a, b, Step, Depth);
            Assert.True(section.Refused == 0, section.Error);
            var (judged, byClass) = Judge(section, store, a, b);
            Assert.True(judged > 4000);
            foreach (int cls in new[] { 0, 1, 2, 3 }) Assert.True(byClass.GetValueOrDefault(cls) > 20, "class " + cls + " is missing");
            double expected = 0;
            for (int i = 0; i < 2000; ++i) {
                double t = (i + 0.5) / 2000, x = a.X + (b.X - a.X) * t, y = a.Y + (b.Y - a.Y) * t;
                expected += (store.SampleHeight(x, y) - (store.LocalHorizonZRef(x, y) - Depth)) * 0.5;
            }
            Assert.InRange(Area(section) / expected, 0.999, 1.001);
        }

        [Fact]
        public void DugPitAndHeap_AreCut_SeamOpenAndSpoilAboveTheOldGround()
        {
            var store = Dug();
            Vector2 a = new Vector2(0, 500), b = new Vector2(1000, 500);
            var watch = Stopwatch.StartNew();
            var section = GroundSection.Compute(store, store.Original, a, b, Step, Depth);
            _out.WriteLine($"{watch.ElapsedMilliseconds} ms, {section.Faces.Count} faces");
            Assert.True(section.Refused == 0, section.Error);
            var (judged, byClass) = Judge(section, store, a, b);
            Assert.True(judged > 4000);
            foreach (int cls in new[] { 1, 3, 4 }) Assert.True(byClass.GetValueOrDefault(cls) > 5, "class " + cls + " is missing");
            // the raised cells are recorded, so the heap shows also without the original ground
            Assert.Contains(GroundSection.Compute(store, null, a, b, Step, Depth).Faces, f => f.Class == 4);
        }

        /// <summary> rough ground around a horizon: the piece above it pinches out along one diagonal of a cell and not the other, which must not open its solid </summary>
        [Fact]
        public void RoughGroundAcrossAHorizon_NoPieceIsRefused()
        {
            var random = new Random(11);
            var raw = new float[DgmTileStore.TileSize * DgmTileStore.TileSize];
            for (int i = 0; i < raw.Length; ++i) raw[i] = (float)(100.0 + 2.0 * random.NextDouble() - 1.0);
            var store = DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "rough");
            Vector2 a = new Vector2(100, 500), b = new Vector2(400, 500);
            store.GeologyHorizonShiftM = 100.0 + 12.0 - store.LocalHorizonZRef(250, 500);   // the 12 m horizon at the ground, mid line
            var section = GroundSection.Compute(store, null, a, b, 1.0, Depth, 1.0);
            Assert.True(section.Refused == 0, $"{section.Refused} pieces refused: {section.Error}");
            double expected = 0;
            for (int i = 0; i < 3000; ++i) {
                double x = a.X + (i + 0.5) * 0.1;
                expected += (store.SampleHeight(x, 500) - (store.LocalHorizonZRef(x, 500) - Depth)) * 0.1;
            }
            Assert.InRange(Area(section) / expected, 0.999, 1.001);
        }

        /// <summary> benches of 25 m at 59 degrees and one almost vertical wall: the top of the face follows the ground also where the samples are 10 m apart </summary>
        [Fact]
        public void SteepBenches_TheTopOfTheFaceFollowsTheGround()
        {
            const int n = DgmTileStore.TileSize;
            var raw = new float[n * n];
            for (int row = 0; row < n; ++row)
                for (int x = 0; x < n; ++x)
                    raw[row * n + x] = x < 500 ? 200f - 25f * Math.Min(5, x / 80) - (float)Math.Min(25.0, Math.Max(0, x % 80 - 65) * 1.664)
                        : x < 700 ? 50f : 180f;
            var store = DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "benches");
            store.GeologyHorizonShiftM = 250.0 - store.LocalHorizonZRef(500, 500);
            Vector2 a = new Vector2(3.3f, 500), b = new Vector2(996.1f, 500);
            var section = GroundSection.Compute(store, null, a, b, 10.0, Depth);
            Assert.True(section.Refused == 0, section.Error);
            var tris = new List<(double s0, double z0, double s1, double z1)>();   // the edges of the face
            foreach (var f in section.Faces)
                foreach (int t in f.Mesh.TriangleIndices()) {
                    var tv = f.Mesh.GetTriangle(t);
                    foreach (var (i, j) in new[] { (tv.a, tv.b), (tv.b, tv.c), (tv.c, tv.a) }) {
                        var (s0, z0) = InPlane(f.Mesh.GetVertex(i), a, b);
                        var (s1, z1) = InPlane(f.Mesh.GetVertex(j), a, b);
                        if (s0 < s1) tris.Add((s0, z0, s1, z1));
                    }
                }
            double worst = 0;
            for (double s = 0.2; s < b.X - a.X - 0.2; s += 0.37) {
                double top = tris.Where(e => e.s0 <= s && s <= e.s1).Max(e => e.z0 + (e.z1 - e.z0) * (s - e.s0) / (e.s1 - e.s0));
                worst = Math.Max(worst, Math.Abs(top - store.SampleHeight(a.X + s, 500)));
            }
            Assert.True(worst < 0.4, $"the face is {worst:F2} m off the ground");
        }

        static readonly Vector2 PitA = new Vector2(300, 500), PitB = new Vector2(700, 500);
        static readonly Vector2[] PitArea = { new Vector2(450, 450), new Vector2(550, 450), new Vector2(550, 550), new Vector2(450, 550) };

        /// <summary> flat ground at 50 m over the seam, a pit dug into it; the original captured before </summary>
        static DgmTileStore Pit()
        {
            var store = DgmTileStore.CreateFlatForTest(-600, 150, 50, tiles: 1);
            store.GeologyHorizonShiftM = 320.0;
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 60.0, 0.0, 70.0, 1.0, out double removed);
            Assert.True(removed > 0);
            return store;
        }

        static bool HasFill(DgmTileStore store)
            => GroundSection.Compute(store, store.Original, PitA, PitB, Step, Depth).Faces.Any(f => f.Class == 4);

        // the five ways the store raises the ground
        static void Fill(DgmTileStore store, string how)
        {
            switch (how) {
                case "platform": store.ApplyPlatform(PitArea, 45.0, 0, out _, out _); break;
                case "heap": store.DumpHeap(500, 500, 8000, 0.6, out _); break;
                case "terrace": store.DumpTerrace(500, 500, 45.0, 60_000, 0.7, out _); break;
                case "corridor":
                    var road = new List<Vector2> { new Vector2(440, 500), new Vector2(560, 500) };
                    store.GradeCorridorsJointly(new[] { ((IReadOnlyList<Vector2>)road, (IReadOnlyList<double>)new[] { 40.0, 40.0 }) },
                        15.0, 1.0, 0.7, out _, out _);
                    break;
                default:
                    var tin = new DMesh3();
                    foreach (var p in PitArea) tin.AppendVertex(new Vector3d(p.X, p.Y, 45.0));
                    tin.AppendTriangle(0, 1, 2); tin.AppendTriangle(0, 2, 3);
                    store.ApplyCertifiedTin(tin, out _, out _, isCut: false);
                    break;
            }
        }

        [Theory]
        [InlineData("platform")]
        [InlineData("heap")]
        [InlineData("terrace")]
        [InlineData("corridor")]
        [InlineData("tin")]
        public void APitFilledAgain_ShowsFillFromItsFloorUp(string how)
        {
            var store = Pit();
            var dug = store.Clone();
            Assert.False(HasFill(store));
            Fill(store, how);
            Assert.True(store.SampleHeight(500, 500) > dug.SampleHeight(500, 500) + 5);
            var copy = store.Clone();   // the app cuts a copy of the terrain
            var section = GroundSection.Compute(copy, store.Original, PitA, PitB, Step, Depth);
            Assert.True(section.Refused == 0, section.Error);
            var (judged, byClass) = Judge(section, store, PitA, PitB, dug);
            Assert.True(judged > 4000);
            Assert.True(byClass.GetValueOrDefault(4) > 5, "no point in the fill was judged");
        }

        [Fact]
        public void FillUndone_AndACutUndone_LeaveNoFill()
        {
            var store = Pit();
            double floor = store.SampleHeight(500, 500);
            store.BeginEdit("fill");
            store.ApplyPlatform(PitArea, 45.0, 0, out _, out double filled);
            var fill = store.EndEdit();
            Assert.True(filled > 0 && HasFill(store));
            store.Undo(fill);
            Assert.Equal(floor, store.SampleHeight(500, 500), 3);
            Assert.False(HasFill(store));
            Assert.Equal(store.SampleHeight(500, 500), store.SampleUnmovedHeight(500, 500, store.Original), 3);

            // cut deeper, fill, undo both: the ground is back and was never moved below it
            store.BeginEdit("cut");
            store.ApplyPlatform(PitArea, -20.0, 0, out double cut, out _);
            var deeper = store.EndEdit();
            store.BeginEdit("fill");
            store.ApplyPlatform(PitArea, 45.0, 0, out _, out _);
            var again = store.EndEdit();
            Assert.True(cut > 0 && HasFill(store));
            store.Undo(again);
            store.Undo(deeper);
            Assert.False(HasFill(store));
        }

        [Fact]
        public void FillInACopy_DoesNotChangeTheRecordOfTheTerrain()
        {
            var store = Pit();
            store.ApplyPlatform(PitArea, 45.0, 0, out _, out _);   // the tile has a record now
            double unmoved = store.SampleUnmovedHeight(500, 500, store.Original);
            var copy = store.Clone();
            copy.ApplyPlatform(PitArea, -20.0, 0, out _, out _);
            copy.ApplyPlatform(PitArea, 45.0, 0, out _, out _);
            Assert.True(copy.SampleUnmovedHeight(500, 500, copy.Original) < unmoved - 5);
            Assert.Equal(unmoved, store.SampleUnmovedHeight(500, 500, store.Original), 3);
        }

        [Fact]
        public void SectionOfNothing_IsEmpty()
        {
            Assert.Empty(GroundSection.Compute(null, null, new Vector2(0, 0), new Vector2(1, 0)).Faces);
            var store = Flat();
            Assert.Empty(GroundSection.Compute(store, null, new Vector2(5, 5), new Vector2(5, 5)).Faces);
        }
    }
}
