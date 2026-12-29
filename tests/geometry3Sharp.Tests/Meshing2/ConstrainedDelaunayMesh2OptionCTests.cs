using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Option C (#2220) tests for <see cref="ConstrainedDelaunayMesh2"/>:
    /// verifies fixed-K(N) divide-and-conquer point triangulation from 16,384 points up,
    /// unchanged behaviour below 16,384 and inside <see cref="QualityMesh2"/>, exact geometry/subsegment/domain/height
    /// equivalence against single-tree Bowyer–Watson, determinism across thread counts and <c>OrderAdversary</c>,
    /// <see cref="Similarity.All2D"/> at 2^k scales, instance reuse, Oracle M2 verification, and master-pinned coordinate hashes.
    /// </summary>
    public class ConstrainedDelaunayMesh2OptionCTests
    {
        const ulong FnvOffset = 14695981039346656037UL;
        const ulong FnvPrime = 1099511628211UL;

        static ConstrainedMesh2Input MakeDyadicCoastline(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0xD1B54A32D192ED03UL ^ (ulong)n;
            int perSide = n / 4;
            int rem = n - 4 * perSide;
            int[] counts = { perSide + (rem > 0 ? 1 : 0), perSide + (rem > 1 ? 1 : 0), perSide + (rem > 2 ? 1 : 0), perSide };
            int[] ring = new int[n];
            int idx = 0;
            for (int side = 0; side < 4; ++side) {
                int c = counts[side];
                for (int k = 0; k < c; ++k) {
                    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
                    double t = (double)k / c * 1008.0;
                    double j = ((s >> 11) & 0xFFFFFUL) * (1.0 / (1UL << 20)) * 4.0;
                    double px, py;
                    switch (side) {
                        case 0: px = 500000.0 + 8.0 + t; py = 5700000.0 + j; break;
                        case 1: px = 501024.0 - j; py = 5700000.0 + 8.0 + t; break;
                        case 2: px = 501024.0 - 8.0 - t; py = 5701024.0 - j; break;
                        default: px = 500000.0 + j; py = 5701024.0 - 8.0 - t; break;
                    }
                    input.Points.Add(new Vector2d(px, py));
                    ring[idx] = idx;
                    ++idx;
                }
            }
            input.Rings.Add(new Mesh2Ring(ring));
            return input;
        }

        static ConstrainedMesh2Input MakeDyadicParcels(int side)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)side;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int j = 0; j <= side; ++j)
                for (int i = 0; i <= side; ++i)
                    input.Points.Add(new Vector2d(300000 + 20 * i, 5600000 + 20 * j));
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int a = j * (side + 1) + i;
                    input.Rings.Add(new Mesh2Ring(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, 1 + ((j * side + i) % 17)));
                    input.Points.Add(new Vector2d(300000 + 20 * i + 20 * Next(), 5600000 + 20 * j + 20 * Next()));
                }
            return input;
        }

        static ConstrainedMesh2Input MakeTerrain(int side, bool withHeights)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)(side * side);
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    input.Points.Add(new Vector2d(300000.0 + i * 2.0 + (Next() - 0.5) * 0.4, 5600000.0 + j * 2.0 + (Next() - 0.5) * 0.4));
                }
            if (withHeights) {
                var h = new List<double>(input.Points.Count);
                for (int i = 0; i < input.Points.Count; ++i) h.Add(100.0 + (i % 97) * 0.25);
                input.Heights = h;
            }
            for (int row = 16; row < side - 16; row += 16)
                for (int i = 8; i + 8 < side - 8; i += 8)
                    input.Segments.Add(new Mesh2Segment(row * side + i, row * side + i + 8, 1));
            for (int col = 16; col < side - 16; col += 16)
                for (int j = 8; j + 8 < side - 8; j += 8)
                    input.Segments.Add(new Mesh2Segment(j * side + col, (j + 8) * side + col + 2, 2));
            return input;
        }

        static ConstrainedMesh2Input MakeColumn(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x517CC1B727220A95UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(1, 0));
            input.Points.Add(new Vector2d(1, n));
            input.Points.Add(new Vector2d(0, n));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            double tol = n * ConstrainedDelaunayMesh2.AutoToleranceFactor;
            for (int i = 0; i < n; ++i)
                input.Points.Add(new Vector2d(0.5 + 0.3 * tol * Next(), 1 + 0.9 * i));
            return input;
        }

        static ConstrainedMesh2Input MakeNearMergeCase16384()
        {
            const int n = 16384;
            const int side = 128;
            var input = new ConstrainedMesh2Input();
            ulong s = 0xA5A5A5A55A5A5A5AUL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            double maxCoord = 128.0;
            double nearDelta = maxCoord * ConstrainedDelaunayMesh2.AutoToleranceFactor * 0.25;
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int idx = j * side + i;
                    double x = i + (Next() - 0.5) * 0.25;
                    double y = j + (Next() - 0.5) * 0.25;
                    if (i > 0 && j > 0 && i < side - 1 && j < side - 1 && (idx % 257 == 0)) {
                        // Place close to the previous neighbour so MergeNearPoints triggers while keeping input coords unmerged (D17).
                        x = input.Points[idx - 1].x + nearDelta;
                        y = input.Points[idx - 1].y;
                    }
                    input.Points.Add(new Vector2d(x, y));
                }
            // Push the 4 frame corners strictly outside so no interior point lies on or near a boundary frame segment.
            input.Points[0] = new Vector2d(-1.0, -1.0);
            input.Points[side - 1] = new Vector2d(side, -1.0);
            input.Points[side * side - 1] = new Vector2d(side, side);
            input.Points[(side - 1) * side] = new Vector2d(-1.0, side);
            // Add exact duplicates of one merged point and one ordinary point without touching the frame corner (side * side - 1).
            input.Points[n - 3] = input.Points[257];
            input.Points[n - 2] = input.Points[10];
            input.Segments.Add(new Mesh2Segment(0, side - 1, 1));
            input.Segments.Add(new Mesh2Segment(side - 1, side * side - 1, 1));
            input.Segments.Add(new Mesh2Segment(side * side - 1, (side - 1) * side, 1));
            input.Segments.Add(new Mesh2Segment((side - 1) * side, 0, 1));
            input.Segments.Add(new Mesh2Segment(257, n - 4, 2));
            return input;
        }

        static ConstrainedMesh2Input MakeHolesAndRegionsCase(int side)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x3C6EF372FE94F82AUL ^ (ulong)side;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                    input.Points.Add(new Vector2d(i + (Next() - 0.5) * 0.25, j + (Next() - 0.5) * 0.25));
            int At(int x, int y) => y * side + x;
            input.Rings.Add(new Mesh2Ring(new[] { At(0, 0), At(side - 1, 0), At(side - 1, side - 1), At(0, side - 1) }, false, 1, locked: true));
            input.Rings.Add(new Mesh2Ring(new[] { At(20, 20), At(100, 20), At(100, 100), At(20, 100) }, true, 2));
            input.Rings.Add(new Mesh2Ring(new[] { At(40, 40), At(80, 40), At(80, 80), At(40, 80) }, false, 3));
            input.HoleSeeds.Add(new Vector2d(25.5, 25.5));
            input.Regions.Add(Mesh2Region.ByRing(new[] { At(45, 45), At(75, 45), At(75, 75), At(45, 75) }, 11));
            input.Regions.Add(Mesh2Region.BySeed(new Vector2d(10.5, 10.5), 22));
            input.Segments.Add(new Mesh2Segment(At(5, 5), At(115, 115), 4, locked: true));
            return input;
        }

        static ConstrainedMesh2Input MakeCocircularGridInRing(int side)
        {
            var input = new ConstrainedMesh2Input();
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                    input.Points.Add(new Vector2d(i, j));
            int At(int x, int y) => y * side + x;
            input.Rings.Add(new Mesh2Ring(new[] { At(0, 0), At(side - 1, 0), At(side - 1, side - 1), At(0, side - 1) }, false, 1));
            int a = side >= 128 ? 10 : 1;
            int b = side >= 128 ? 110 : side - 2;
            input.Segments.Add(new Mesh2Segment(At(a, a), At(b, b), 2));
            return input;
        }

        static string PtKey(Vector2d p)
        {
            long bx = BitConverter.DoubleToInt64Bits(p.x == 0 ? 0.0 : p.x);
            long by = BitConverter.DoubleToInt64Bits(p.y == 0 ? 0.0 : p.y);
            return bx + "," + by;
        }

        static string UndirectedEdgeKey(Vector2d a, Vector2d b)
        {
            string ka = PtKey(a), kb = PtKey(b);
            return string.CompareOrdinal(ka, kb) <= 0 ? ka + "|" + kb : kb + "|" + ka;
        }

        static string CanonicalTriangleCoordKey(Vector2d pa, Vector2d pb, Vector2d pc)
        {
            string a = PtKey(pa), b = PtKey(pb), c = PtKey(pc);
            if (string.CompareOrdinal(b, a) < 0 && string.CompareOrdinal(b, c) < 0) return b + "|" + c + "|" + a;
            if (string.CompareOrdinal(c, a) < 0 && string.CompareOrdinal(c, b) < 0) return c + "|" + a + "|" + b;
            return a + "|" + b + "|" + c;
        }

        static double SignedArea(ConstrainedMesh2 m)
        {
            double sum = 0.0;
            for (int i = 0; i < m.Triangles.Count; ++i) {
                var t = m.Triangles[i];
                var a = m.Vertices[t.a]; var b = m.Vertices[t.b]; var c = m.Vertices[t.c];
                sum += 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            }
            return sum;
        }

        static string SubsegmentSignature(ConstrainedMesh2 m, int subIdx, ConstrainedDelaunayMesh2.Source[] savedSources)
        {
            var s = m.Subsegments[subIdx];
            string locked = s.Locked ? "1" : "0";
            string markers = s.Markers == null
                ? s.Marker.ToString()
                : string.Join(",", s.Markers.OrderBy(v => v));
            var srcs = m.SubsegmentSources != null && subIdx < m.SubsegmentSources.Length
                ? string.Join(",", m.SubsegmentSources[subIdx].OrderBy(v => v))
                : "";
            string savedSig = "";
            if (savedSources != null && m.SubsegmentSourceIds != null && subIdx < m.SubsegmentSourceIds.Length) {
                var ids = m.SubsegmentSourceIds[subIdx];
                var resolved = new string[ids.Length];
                for (int i = 0; i < ids.Length; ++i) {
                    var src = savedSources[ids[i]];
                    resolved[i] = UndirectedEdgeKey(new Vector2d(src.AX, src.AY), new Vector2d(src.BX, src.BY))
                        + "|" + src.Input + "|" + src.Marker + "|" + (src.Locked ? 1 : 0) + "|" + (src.Hull ? 1 : 0);
                }
                Array.Sort(resolved, StringComparer.Ordinal);
                savedSig = string.Join(";", resolved);
            }
            return locked + ":" + s.Marker + ":[" + markers + "]:[" + srcs + "]:[" + savedSig + "]";
        }

        static void AssertValidConstrainedInvariants(ConstrainedMesh2 m)
        {
            int nT = m.Triangles.Count;
            Assert.Equal(nT, m.Neighbours.Count);
            Assert.Equal(nT, m.TriangleLabels.Count);

            var constrainedUndir = new HashSet<string>();
            foreach (var s in m.Subsegments) {
                Assert.InRange(s.A, 0, m.Vertices.Count - 1);
                Assert.InRange(s.B, 0, m.Vertices.Count - 1);
                Assert.NotEqual(s.A, s.B);
                constrainedUndir.Add(UndirectedEdgeKey(m.Vertices[s.A], m.Vertices[s.B]));
            }

            var meshEdgeSet = new HashSet<long>();
            for (int t = 0; t < nT; ++t) {
                var tri = m.Triangles[t];
                var nb = m.Neighbours[t];
                Assert.InRange(tri.a, 0, m.Vertices.Count - 1);
                Assert.InRange(tri.b, 0, m.Vertices.Count - 1);
                Assert.InRange(tri.c, 0, m.Vertices.Count - 1);
                Assert.True(ExactPredicates.Orient2d(m.Vertices[tri.a], m.Vertices[tri.b], m.Vertices[tri.c]) > 0, $"Triangle {t} not CCW");

                int[] vs = { tri.a, tri.b, tri.c };
                int[] nbs = { nb.a, nb.b, nb.c };
                for (int e = 0; e < 3; ++e) {
                    int u = vs[e], v = vs[(e + 1) % 3], w = vs[(e + 2) % 3];
                    meshEdgeSet.Add(((long)Math.Min(u, v) << 32) | (uint)Math.Max(u, v));
                    int nt = nbs[(e + 2) % 3];
                    if (nt < 0) continue;
                    Assert.InRange(nt, 0, nT - 1);
                    var nTri = m.Triangles[nt];
                    var nNb = m.Neighbours[nt];
                    int matchEdge = -1;
                    int[] nVs = { nTri.a, nTri.b, nTri.c };
                    int[] nNbs = { nNb.a, nNb.b, nNb.c };
                    for (int ne = 0; ne < 3; ++ne) {
                        if (nVs[ne] == v && nVs[(ne + 1) % 3] == u) { matchEdge = ne; break; }
                    }
                    Assert.True(matchEdge >= 0, $"Twin edge missing between {t} and {nt}");
                    Assert.Equal(t, nNbs[(matchEdge + 2) % 3]);
                    int opp = nVs[(matchEdge + 2) % 3];
                    if (nt > t && !constrainedUndir.Contains(UndirectedEdgeKey(m.Vertices[u], m.Vertices[v]))) {
                        Assert.True(ExactPredicates.InCircle(m.Vertices[u], m.Vertices[v], m.Vertices[w], m.Vertices[opp]) <= 0,
                            $"Unconstrained edge ({u},{v}) fails InCircle against {opp}");
                    }
                }
            }

            foreach (var s in m.Subsegments) {
                long key = ((long)Math.Min(s.A, s.B) << 32) | (uint)Math.Max(s.A, s.B);
                Assert.Contains(key, meshEdgeSet);
            }
        }

        static void AssertGeometryAndInvariantsMatch(ConstrainedTriangulation2Result serial, ConstrainedTriangulation2Result dc,
            ConstrainedMesh2Input input, bool expectSameTriangleSet = true)
        {
            Assert.Equal(serial.Status, dc.Status);
            Assert.Equal(serial.FailureKind, dc.FailureKind);
            Assert.Equal(serial.FailureDetail, dc.FailureDetail);
            Assert.Equal(serial.Diagnostics ?? Array.Empty<string>(), dc.Diagnostics ?? Array.Empty<string>());
            Assert.Equal(serial.ProblemCoordinate.HasValue, dc.ProblemCoordinate.HasValue);
            if (serial.ProblemCoordinate.HasValue) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(serial.ProblemCoordinate.Value.x), BitConverter.DoubleToInt64Bits(dc.ProblemCoordinate.Value.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(serial.ProblemCoordinate.Value.y), BitConverter.DoubleToInt64Bits(dc.ProblemCoordinate.Value.y));
            }
            if (serial.Mesh == null) { Assert.Null(dc.Mesh); return; }

            var sm = serial.Mesh;
            var dm = dc.Mesh;
            Assert.NotNull(dm);
            AssertValidConstrainedInvariants(dm);

            int inCount = input.Points.Count;
            Assert.Equal(sm.InputCount, dm.InputCount);
            Assert.Equal(inCount, dm.InputCount);
            Assert.Equal(sm.InputToVertex, dm.InputToVertex);
            Assert.Equal(sm.Vertices.Count, dm.Vertices.Count);
            Assert.Equal(sm.Triangles.Count, dm.Triangles.Count);
            Assert.Equal(sm.Subsegments.Count, dm.Subsegments.Count);

            for (int i = 0; i < inCount; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(sm.Vertices[i].x), BitConverter.DoubleToInt64Bits(dm.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(sm.Vertices[i].y), BitConverter.DoubleToInt64Bits(dm.Vertices[i].y));
            }

            var crossS = new List<string>();
            var crossD = new List<string>();
            for (int i = inCount; i < sm.Vertices.Count; ++i) crossS.Add(PtKey(sm.Vertices[i]));
            for (int i = inCount; i < dm.Vertices.Count; ++i) crossD.Add(PtKey(dm.Vertices[i]));
            crossS.Sort(StringComparer.Ordinal);
            crossD.Sort(StringComparer.Ordinal);
            Assert.Equal(crossS, crossD);

            double areaS = SignedArea(sm);
            double areaD = SignedArea(dm);
            Assert.InRange(Math.Abs(areaS - areaD), 0.0, Math.Max(1e-9, Math.Abs(areaS) * 1e-12));

            if (expectSameTriangleSet) {
                var tMapS = new Dictionary<string, int>(sm.Triangles.Count);
                var tMapD = new Dictionary<string, int>(dm.Triangles.Count);
                for (int i = 0; i < sm.Triangles.Count; ++i) {
                    var t = sm.Triangles[i];
                    tMapS.Add(CanonicalTriangleCoordKey(sm.Vertices[t.a], sm.Vertices[t.b], sm.Vertices[t.c]), sm.TriangleLabels[i]);
                }
                for (int i = 0; i < dm.Triangles.Count; ++i) {
                    var t = dm.Triangles[i];
                    tMapD.Add(CanonicalTriangleCoordKey(dm.Vertices[t.a], dm.Vertices[t.b], dm.Vertices[t.c]), dm.TriangleLabels[i]);
                }
                Assert.Equal(tMapS.Count, tMapD.Count);
                foreach (var kv in tMapS) {
                    Assert.True(tMapD.TryGetValue(kv.Key, out int label), $"Missing triangle {kv.Key}");
                    Assert.Equal(kv.Value, label);
                }
            }

            var savedS = sm.SavedSources;
            var savedD = dm.SavedSources;
            var sMapS = new Dictionary<string, string>(sm.Subsegments.Count);
            var sMapD = new Dictionary<string, string>(dm.Subsegments.Count);
            for (int i = 0; i < sm.Subsegments.Count; ++i)
                sMapS.Add(UndirectedEdgeKey(sm.Vertices[sm.Subsegments[i].A], sm.Vertices[sm.Subsegments[i].B]), SubsegmentSignature(sm, i, savedS));
            for (int i = 0; i < dm.Subsegments.Count; ++i)
                sMapD.Add(UndirectedEdgeKey(dm.Vertices[dm.Subsegments[i].A], dm.Vertices[dm.Subsegments[i].B]), SubsegmentSignature(dm, i, savedD));
            Assert.Equal(sMapS.Count, sMapD.Count);
            foreach (var kv in sMapS) {
                Assert.True(sMapD.TryGetValue(kv.Key, out string sig), $"Missing subsegment {kv.Key}");
                Assert.Equal(kv.Value, sig);
            }

            if (sm.Heights != null || dm.Heights != null) {
                Assert.NotNull(sm.Heights);
                Assert.NotNull(dm.Heights);
                Assert.Equal(sm.Heights.Count, dm.Heights.Count);
                var hMapS = new Dictionary<string, double>();
                for (int i = 0; i < sm.Vertices.Count; ++i) {
                    if (i >= inCount || sm.InputToVertex[i] == i)
                        hMapS[PtKey(sm.Vertices[i])] = sm.Heights[i];
                }
                for (int i = 0; i < dm.Vertices.Count; ++i) {
                    if (i >= inCount || dm.InputToVertex[i] == i)
                        Assert.Equal(BitConverter.DoubleToInt64Bits(hMapS[PtKey(dm.Vertices[i])]), BitConverter.DoubleToInt64Bits(dm.Heights[i]));
                }
            }

            for (int i = 0; i < Math.Min(8, dm.Triangles.Count); ++i) {
                int idx = (int)((long)i * dm.Triangles.Count / 8);
                var t = dm.Triangles[idx];
                var q = (dm.Vertices[t.a] + dm.Vertices[t.b] + dm.Vertices[t.c]) / 3.0;
                Assert.True(dm.TryLocate(q, out int found));
                Assert.InRange(found, 0, dm.Triangles.Count - 1);
                int hint = -1;
                Assert.True(dm.TryLocateCentroidMinArea(dm.Vertices[t.a], dm.Vertices[t.b], dm.Vertices[t.c], null, ref hint, out _, out int loc));
                Assert.InRange(loc, 0, dm.Triangles.Count - 1);
            }
        }

        static (ulong triHash, ulong subHash, ulong itvHash) CoordinateLevelHashes(ConstrainedMesh2 m)
        {
            var tLines = new List<string>(m.Triangles.Count);
            for (int i = 0; i < m.Triangles.Count; ++i) {
                var t = m.Triangles[i];
                tLines.Add(CanonicalTriangleCoordKey(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c]) + "#" + m.TriangleLabels[i]);
            }
            tLines.Sort(StringComparer.Ordinal);
            ulong th = FnvOffset;
            foreach (var line in tLines) {
                for (int i = 0; i < line.Length; ++i) { th ^= line[i]; th *= FnvPrime; }
                th ^= 0xff; th *= FnvPrime;
            }

            var saved = m.SavedSources;
            var sLines = new List<string>(m.Subsegments.Count);
            for (int i = 0; i < m.Subsegments.Count; ++i)
                sLines.Add(UndirectedEdgeKey(m.Vertices[m.Subsegments[i].A], m.Vertices[m.Subsegments[i].B]) + "#" + SubsegmentSignature(m, i, saved));
            sLines.Sort(StringComparer.Ordinal);
            ulong sh = FnvOffset;
            foreach (var line in sLines) {
                for (int i = 0; i < line.Length; ++i) { sh ^= line[i]; sh *= FnvPrime; }
                sh ^= 0xff; sh *= FnvPrime;
            }

            ulong ih = FnvOffset;
            for (int i = 0; i < m.InputToVertex.Count; ++i) { ih ^= (ulong)(uint)m.InputToVertex[i]; ih *= FnvPrime; }
            return (th, sh, ih);
        }

        [Fact]
        public void Threshold_AndQualityMesh2Isolation_MatchContract()
        {
            var below = MakeDyadicCoastline(16383);
            var belowDefault = new ConstrainedDelaunayMesh2 { MaxThreads = 2 }.Compute(below);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var belowSerial = new ConstrainedDelaunayMesh2 { DivideAndConquer = false, MaxThreads = 2 }.Compute(below);
            Assert.Equal(MemoryCompactionHash.Of(belowSerial), MemoryCompactionHash.Of(belowDefault));

            var at = MakeDyadicCoastline(16384);
            ulong? firstHash = null;
            foreach (int threads in new[] { 1, 0, 2, 4, 8 }) {
                var res = new ConstrainedDelaunayMesh2 { MaxThreads = threads }.Compute(at);
                Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                ulong h = MemoryCompactionHash.Of(res);
                if (firstHash == null) firstHash = h;
                else Assert.Equal(firstHash.Value, h);
            }

            // QualityMesh2 stays on the serial kernel (unchanged by CDT Option C).
            var qInput = MakeDyadicParcels(91); // 16,745 points >= 16,384
            var qm1 = new QualityMesh2 { MinAngle = 20, SteinerLimit = 2000 }.Compute(qInput);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var qm2 = new QualityMesh2 { MinAngle = 20, SteinerLimit = 2000 }.Compute(qInput);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(Triangulation2Status.PointLimit, qm1.Status);
            Assert.Equal(MemoryCompactionHash.Of(qm1), MemoryCompactionHash.Of(qm2));
        }

        [Theory]
        [InlineData("coastline", true)]
        [InlineData("parcels", true)]
        [InlineData("terrain_heights", true)]
        [InlineData("column", true)]
        [InlineData("near_merge", true)]
        [InlineData("holes_regions", true)]
        [InlineData("cocircular_grid", true)] // canonicalized across all N (#2557)
        public void GeometryAndInvariants_MatchSerialOracle_At16384(string kind, bool expectSameTriangleSet)
        {
            ConstrainedMesh2Input input = kind switch {
                "coastline" => MakeDyadicCoastline(16384),
                "parcels" => MakeDyadicParcels(91),
                "terrain_heights" => MakeTerrain(128, withHeights: true),
                "column" => MakeColumn(16384),
                "near_merge" => MakeNearMergeCase16384(),
                "holes_regions" => MakeHolesAndRegionsCase(128),
                "cocircular_grid" => MakeCocircularGridInRing(128),
                _ => throw new ArgumentException(kind)
            };

            var serial = new ConstrainedDelaunayMesh2 { DivideAndConquer = false, MaxThreads = 1 }.Compute(input);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);

            var dc1 = new ConstrainedDelaunayMesh2 { MaxThreads = 1 }.Compute(input);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);

            var dc4 = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(input);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);

            Assert.Equal(MemoryCompactionHash.Of(dc1), MemoryCompactionHash.Of(dc4));
            AssertGeometryAndInvariantsMatch(serial, dc4, input, expectSameTriangleSet);

            if (kind == "near_merge") {
                Assert.NotEmpty(dc4.Diagnostics);
                Assert.Contains("automatic tolerance", dc4.Diagnostics[0]);
                // Decision D17: a merged point maps to an earlier representative while keeping its own original input coordinates.
                bool foundOriginalKept = false;
                for (int i = 0; i < input.Points.Count; ++i) {
                    int rep = dc4.Mesh.InputToVertex[i];
                    if (rep != i && (dc4.Mesh.Vertices[i].x != dc4.Mesh.Vertices[rep].x || dc4.Mesh.Vertices[i].y != dc4.Mesh.Vertices[rep].y)) {
                        foundOriginalKept = true;
                        break;
                    }
                }
                Assert.True(foundOriginalKept);
            }
        }

        [Fact]
        public void DegenerateEmpty_AndResolveCrossingsOff_MatchSerial_At16384()
        {
            var collinear = new ConstrainedMesh2Input();
            for (int i = 0; i < 16384; ++i) collinear.Points.Add(new Vector2d(i % 256, 2.0 * (i % 256) - 3.0));
            collinear.Segments.Add(new Mesh2Segment(0, 100, 1));
            var colSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false }.Compute(collinear);
            var colDc = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(collinear);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Empty, colDc.Status);
            Assert.Equal(MemoryCompactionHash.Of(colSer), MemoryCompactionHash.Of(colDc));

            var allDup = new ConstrainedMesh2Input();
            for (int i = 0; i < 16384; ++i) allDup.Points.Add(new Vector2d((i & 1) == 0 ? 0.0 : -0.0, 5.0));
            var dupSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false }.Compute(allDup);
            var dupDc = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(allDup);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(Triangulation2Status.Empty, dupDc.Status);
            Assert.Equal(MemoryCompactionHash.Of(dupSer), MemoryCompactionHash.Of(dupDc));

            // Non-collinear narrow strip with non-zero hull area collapsed onto y = 0 by MergeNearPoints (mergedAny && !area).
            var strip = new ConstrainedMesh2Input();
            double dy = 8192.0 * ConstrainedDelaunayMesh2.AutoToleranceFactor * 0.25;
            for (int k = 0; k < 8192; ++k) {
                strip.Points.Add(new Vector2d(k, 0.0));
                strip.Points.Add(new Vector2d(k, dy));
            }
            var stripSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false }.Compute(strip);
            var stripDc = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(strip);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Empty, stripDc.Status);
            Assert.NotEmpty(stripDc.Diagnostics);
            Assert.Contains("automatic tolerance", stripDc.Diagnostics[0]);
            Assert.Contains("no triangle is left", stripDc.Diagnostics[1]);
            Assert.Equal(MemoryCompactionHash.Of(stripSer), MemoryCompactionHash.Of(stripDc));

            var crossingOff = MakeTerrain(128, withHeights: false);
            var offSer = new ConstrainedDelaunayMesh2 { ResolveCrossings = false, DivideAndConquer = false }.Compute(crossingOff);
            var offDc = new ConstrainedDelaunayMesh2 { ResolveCrossings = false, MaxThreads = 4 }.Compute(crossingOff);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Failed, offDc.Status);
            Assert.Equal(Triangulation2FailureKind.CrossingConstraints, offDc.FailureKind);
            Assert.Equal(MemoryCompactionHash.Of(offSer), MemoryCompactionHash.Of(offDc));
        }

        [Fact]
        public void ForcedSmallThreshold_OracleM2_AndDuplicatesCrossingsEarcut_Pass()
        {
            var m = new ConstrainedMesh2Input();
            ulong s = 0x7777111122223333UL;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int j = 0; j < 8; ++j)
                for (int i = 0; i < 8; ++i)
                    m.Points.Add(new Vector2d(i * 4.0 + (Next() - 0.5) * 0.5, j * 4.0 + (Next() - 0.5) * 0.5));
            m.Points.Add(new Vector2d(14.0, 14.0));
            m.Points.Add(new Vector2d(14.0 + 1e-13, 10.0));
            m.Points.Add(new Vector2d(14.0 - 1e-13, 18.0));
            m.Heights = Enumerable.Range(0, m.Points.Count).Select(i => 50.0 + i * 0.5).ToList();
            m.Rings.Add(new Mesh2Ring(new[] { 0, 7, 63, 56 }, false, 1, locked: true));
            m.Rings.Add(new Mesh2Ring(new[] { 41, 42, 50, 49 }, true, 8));
            m.Segments.Add(new Mesh2Segment(3, 59, 2));
            m.Segments.Add(new Mesh2Segment(24, 31, 3));
            m.Segments.Add(new Mesh2Segment(2, 61, 4));
            m.HoleSeeds.Add(new Vector2d(6.0, 22.0));
            m.Regions.Add(Mesh2Region.BySeed(new Vector2d(2.0, 2.0), 7));

            var oracleSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false }.Compute(m);
            var forced1 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 1 }.Compute(m);
            var forced4 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(m);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(MemoryCompactionHash.Of(forced1), MemoryCompactionHash.Of(forced4));
            AssertGeometryAndInvariantsMatch(oracleSer, forced4, m, expectSameTriangleSet: true);

            // Check against exact Oracle (M2).
            static Mesh2Input ToMesh2Input(ConstrainedMesh2Input src)
            {
                var mi = new Mesh2Input {
                    X = src.Points.Select(p => p.x).ToArray(),
                    Y = src.Points.Select(p => p.y).ToArray(),
                    ResolveCrossings = true,
                    MinAngleDeg = 0
                };
                foreach (var r in src.Rings) mi.Rings.Add(new RingInput(r.Vertices, r.Hole, r.Marker, r.Locked));
                foreach (var sg in src.Segments) mi.Segments.Add(new SegmentInput(sg.A, sg.B, sg.Marker, sg.Locked));
                foreach (var h in src.HoleSeeds) mi.HoleSeeds.Add(new[] { h.x, h.y });
                foreach (var g in src.Regions) {
                    mi.Regions.Add(g.Ring != null
                        ? new RegionInput { Ring = g.Ring, Label = g.Label, MaxArea = g.MaxArea }
                        : new RegionInput { Seed = new[] { g.Seed.x, g.Seed.y }, Label = g.Label, MaxArea = g.MaxArea });
                }
                return mi;
            }
            var rep = Oracle.Check(ToMesh2Input(m), ConstrainedDelaunayMesh2Candidate.Output(forced4), new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(rep.Ok, rep.ToString());

            // Forced D&C on an exact cocircular 8x8 grid in a ring (verified with Oracle M2 and 1T == 4T determinism).
            var cocircular = MakeCocircularGridInRing(8);
            var coSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false }.Compute(cocircular);
            var coDc1 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 1 }.Compute(cocircular);
            var coDc4 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(cocircular);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(MemoryCompactionHash.Of(coDc1), MemoryCompactionHash.Of(coDc4));
            AssertGeometryAndInvariantsMatch(coSer, coDc4, cocircular, expectSameTriangleSet: false);
            var coRep = Oracle.Check(ToMesh2Input(cocircular), ConstrainedDelaunayMesh2Candidate.Output(coDc4), new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(coRep.Ok, coRep.ToString());

            // SnapTolerance + WedgeTolerance + OutputDecimalPlaces exercise (full invariants, serial match, and determinism).
            var snapSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false, SnapTolerance = 0.25, WedgeTolerance = 0.75 }.Compute(m);
            var snapDc1 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, SnapTolerance = 0.25, WedgeTolerance = 0.75, MaxThreads = 1 }.Compute(m);
            var snapDc4 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, SnapTolerance = 0.25, WedgeTolerance = 0.75, MaxThreads = 4 }.Compute(m);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, snapDc4.Status);
            Assert.Equal(MemoryCompactionHash.Of(snapDc1), MemoryCompactionHash.Of(snapDc4));
            AssertGeometryAndInvariantsMatch(snapSer, snapDc4, m, expectSameTriangleSet: false);

            var decSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false, OutputDecimalPlaces = 2 }.Compute(m);
            var decDc1 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, OutputDecimalPlaces = 2, MaxThreads = 1 }.Compute(m);
            var decDc4 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, OutputDecimalPlaces = 2, MaxThreads = 4 }.Compute(m);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, decDc4.Status);
            Assert.Equal(MemoryCompactionHash.Of(decDc1), MemoryCompactionHash.Of(decDc4));
            AssertGeometryAndInvariantsMatch(decSer, decDc4, m, expectSameTriangleSet: false);
            foreach (var v in decDc4.Mesh.Vertices) {
                Assert.Equal(Math.Round(v.x, 2), v.x);
                Assert.Equal(Math.Round(v.y, 2), v.y);
            }

            // Duplicates + crossings + deep k > 64 earcut cavity (real production threshold = 64):
            // compacting duplicates gives TriangleSlots < V.Length / 3, then early crossing segments create slots >= initial TriangleSlots
            // along y = 0, and the final long horizontal segment triggers k > 64 earcut indexing mark[cavSlots[i]].
            var earInput = ConstrainedDelaunayMesh2BundleTests.DeepReflexCavityWithHangingSpurs(50);
            int basePts = earInput.Points.Count;
            for (int d = 0; d < 16; ++d) earInput.Points.Add(earInput.Points[d % basePts]);
            int c0 = earInput.Points.Count;
            earInput.Points.Add(new Vector2d(2.0, -0.2));
            int c1 = earInput.Points.Count;
            earInput.Points.Add(new Vector2d(3.0, 0.3));
            int c2 = earInput.Points.Count;
            earInput.Points.Add(new Vector2d(2.0, 0.3));
            int c3 = earInput.Points.Count;
            earInput.Points.Add(new Vector2d(3.0, -0.2));
            earInput.Segments.Insert(0, new Mesh2Segment(c0, c1, 9));
            earInput.Segments.Insert(1, new Mesh2Segment(c2, c3, 10));

            var earDc = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(earInput);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, earDc.Status);
            AssertValidConstrainedInvariants(earDc.Mesh);
            var earSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = false }.Compute(earInput);
            AssertGeometryAndInvariantsMatch(earSer, earDc, earInput, expectSameTriangleSet: true);
            var earRep = Oracle.Check(ToMesh2Input(earInput), ConstrainedDelaunayMesh2Candidate.Output(earDc), new OracleExpect { Milestone = Milestone.M2 });
            Assert.True(earRep.Ok, earRep.ToString());
        }

        [Theory]
        [InlineData("snap")]
        [InlineData("decimal")]
        public void SnapAndDecimalGrid_At16384_MatchSerialAndPreserveInvariants(string mode)
        {
            var coast = MakeDyadicCoastline(16384);
            ConstrainedDelaunayMesh2 Create(bool dc, int threads)
            {
                var c = new ConstrainedDelaunayMesh2 { DivideAndConquer = dc, MaxThreads = threads };
                if (mode == "snap") c.SnapTolerance = 0.25;
                else c.OutputDecimalPlaces = 2;
                return c;
            }

            var ser = Create(false, 1).Compute(coast);
            var dc1 = Create(true, 1).Compute(coast);
            var dc4 = Create(true, 4).Compute(coast);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, dc4.Status);
            Assert.Equal(MemoryCompactionHash.Of(dc1), MemoryCompactionHash.Of(dc4));
            AssertGeometryAndInvariantsMatch(ser, dc4, coast, expectSameTriangleSet: true);
            if (mode == "decimal") {
                foreach (var v in dc4.Mesh.Vertices) {
                    Assert.Equal(Math.Round(v.x, 2), v.x);
                    Assert.Equal(Math.Round(v.y, 2), v.y);
                }
            }
        }

        [Fact]
        public void Cancellation_AndConcurrentRunnerExceptions_UnwrapCleanly_AndResetState()
        {
            // Direct concurrent ParallelRunner check covering both For and For<TLocal> (kills M3/M6 without deadlock on 1 core).
            using (var runner = new DelaunayKernel2.ParallelRunner(0)) {
                Assert.Throws<OperationCanceledException>(() => runner.For(16, i => {
                    Thread.SpinWait(200000);
                    throw new OperationCanceledException();
                }));
                Assert.Throws<InvalidOperationException>(() => runner.For(16, i => {
                    Thread.SpinWait(200000);
                    throw new InvalidOperationException("leaf-boom");
                }));
                Assert.Throws<OperationCanceledException>(() => runner.For(16, () => 0, (i, _) => {
                    Thread.SpinWait(200000);
                    throw new OperationCanceledException();
                }));
                Assert.Throws<InvalidOperationException>(() => runner.For(16, () => 0, (i, _) => {
                    Thread.SpinWait(200000);
                    throw new InvalidOperationException("leaf-local-boom");
                }));
                var mixedEx = Assert.ThrowsAny<Exception>(() => runner.For(16, () => 0, (i, _) => {
                    Thread.SpinWait(200000);
                    if ((i & 1) == 0) throw new ArgumentException("mixed-arg");
                    throw new InvalidOperationException("mixed-ioe");
                }));
                if (mixedEx is AggregateException agg) {
                    var flat = agg.Flatten().InnerExceptions;
                    Assert.Contains(flat, e => e is ArgumentException);
                } else {
                    Assert.True(mixedEx is ArgumentException || mixedEx is InvalidOperationException,
                        $"Unexpected unwrapped mixed exception type: {mixedEx.GetType()}");
                }
            }

            var coast = MakeDyadicCoastline(16384);
            var freshHash = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 0 }.Compute(coast));

            // Pre-cancelled across MaxThreads = 0, 1, 4 resets [ThreadStatic] state and allows reuse.
            using (var preCts = new CancellationTokenSource()) {
                preCts.Cancel();
                foreach (int threads in new[] { 0, 1, 4 }) {
                    var inst = new ConstrainedDelaunayMesh2 { MaxThreads = threads };
                    Assert.Throws<OperationCanceledException>(() => inst.Compute(coast, preCts.Token));
                    Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                    Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                    Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                    var recovered = inst.Compute(coast);
                    Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                    Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                    Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                    Assert.Equal(freshHash, MemoryCompactionHash.Of(recovered));
                }
            }

            // Mid-run cancellation under default MaxThreads = 0 never leaks AggregateException and resets cleanly for reuse.
            var largeCoast = MakeDyadicCoastline(65536);
            var small = MakeTerrain(12, withHeights: false);
            var freshSmall = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 0 }.Compute(small));
            var midInst = new ConstrainedDelaunayMesh2 { MaxThreads = 0 };
            // (cancelled after the partition of the points: the parallel leaves see it)
            using (var midCts = new CancellationTokenSource()) {
                int calls = 0;
                midInst.LeavesStartForTests = () => { ++calls; midCts.Cancel(); };
                Assert.ThrowsAny<OperationCanceledException>(() => midInst.Compute(largeCoast, midCts.Token));
                Assert.Equal(1, calls);
                midInst.LeavesStartForTests = null;
            }

            var smallAfter = midInst.Compute(small);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(freshSmall, MemoryCompactionHash.Of(smallAfter));

            var largeAfter = midInst.Compute(coast);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(freshHash, MemoryCompactionHash.Of(largeAfter));
        }

        [Theory]
        [InlineData("coastline")]
        [InlineData("parcels")]
        [InlineData("terrain")]
        [InlineData("near_merge")]
        public void Determinism_AcrossThreadCounts_IsBitIdentical_At16384(string kind)
        {
            ConstrainedMesh2Input inp = kind switch {
                "coastline" => MakeDyadicCoastline(16384),
                "parcels" => MakeDyadicParcels(91),
                "terrain" => MakeTerrain(128, withHeights: false),
                "near_merge" => MakeNearMergeCase16384(),
                _ => throw new ArgumentException(kind)
            };

            var r1 = new ConstrainedDelaunayMesh2 { MaxThreads = 1 }.Compute(inp);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            ulong h1 = MemoryCompactionHash.Of(r1);
            foreach (int threads in new[] { 0, 2, 4, 8 }) {
                var rp = new ConstrainedDelaunayMesh2 { MaxThreads = threads }.Compute(inp);
                Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                Assert.Equal(h1, MemoryCompactionHash.Of(rp));
            }
        }

        [Fact]
        public void Determinism_OrderAdversary_Concurrent_AndReuse_MatchSerial()
        {
            // OrderAdversary on forced D&C terrain.
            var advInput = MakeTerrain(32, withHeights: true);
            var advSer = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 1 }.Compute(advInput);
            ulong hAdv = MemoryCompactionHash.Of(advSer);
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { -1, 0, 1, 7 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var adv = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(advInput);
                    Assert.Equal(hAdv, MemoryCompactionHash.Of(adv));
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }

            // Concurrent independent and shared instances at >= 16,384.
            var coast = MakeDyadicCoastline(16384);
            var expectedCoast = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 1 }.Compute(coast));
            var indepResults = new ulong[4];
            Parallel.For(0, indepResults.Length, i => indepResults[i] = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 2 }.Compute(coast)));
            for (int i = 0; i < indepResults.Length; ++i) Assert.Equal(expectedCoast, indepResults[i]);

            var sharedInst = new ConstrainedDelaunayMesh2 { MaxThreads = 2 };
            var sharedResults = new ulong[4];
            Parallel.For(0, sharedResults.Length, i => sharedResults[i] = MemoryCompactionHash.Of(sharedInst.Compute(coast)));
            for (int i = 0; i < sharedResults.Length; ++i) Assert.Equal(expectedCoast, sharedResults[i]);

            // Reuse and [ThreadStatic] diagnostic reset (16,384 -> fallback -> < 16,384 -> 16,384).
            var terrain = MakeTerrain(128, withHeights: false);
            var reused = new ConstrainedDelaunayMesh2 { MaxThreads = 2 };
            var freshLarge = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 2 }.Compute(terrain));
            var small = MakeTerrain(12, withHeights: false);
            var freshSmall = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 2 }.Compute(small));

            int prevLimit = DelaunayMesh2.SeamWorkLimitOverrideForTests;
            try {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = 1;
                _ = reused.Compute(terrain);
                Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.True(ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread > 0);
            } finally {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = prevLimit;
            }

            var rSmall = reused.Compute(small);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(freshSmall, MemoryCompactionHash.Of(rSmall));

            var rLarge = reused.Compute(terrain);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(freshLarge, MemoryCompactionHash.Of(rLarge));
        }

        [Fact]
        public void SimilarityAll2D_AndPowerOfTwo2k_PreserveGeometryAndDeterminism()
        {
            var baseIn = new ConstrainedMesh2Input();
            for (int j = 0; j <= 8; ++j)
                for (int i = 0; i <= 8; ++i)
                    baseIn.Points.Add(new Vector2d(i * 4.0, j * 4.0));
            baseIn.Points.Add(new Vector2d(16.0, 16.0));
            baseIn.Rings.Add(new Mesh2Ring(new[] { 0, 8, 80, 72 }, false, 1));
            baseIn.Segments.Add(new Mesh2Segment(2, 78, 2));
            baseIn.Segments.Add(new Mesh2Segment(36, 44, 3));
            baseIn.HoleSeeds.Add(new Vector2d(26.0, 26.0));
            baseIn.Regions.Add(Mesh2Region.BySeed(new Vector2d(6.0, 6.0), 5));

            var baseDc = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(baseIn);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(Triangulation2Status.Success, baseDc.Status);
            AssertValidConstrainedInvariants(baseDc.Mesh);

            static double MeshAreaByLabel(ConstrainedMesh2 mesh, int? labelFilter)
            {
                double area2 = 0.0;
                for (int t = 0; t < mesh.Triangles.Count; ++t) {
                    if (labelFilter.HasValue && mesh.TriangleLabels[t] != labelFilter.Value) continue;
                    var tri = mesh.Triangles[t];
                    var a = mesh.Vertices[tri.a];
                    var b = mesh.Vertices[tri.b];
                    var c = mesh.Vertices[tri.c];
                    area2 += (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                }
                return 0.5 * area2;
            }
            double baseTotalArea = MeshAreaByLabel(baseDc.Mesh, null);
            double baseReg5Area = MeshAreaByLabel(baseDc.Mesh, 5);
            Assert.True(baseTotalArea > 0 && baseReg5Area > 0);

            foreach (var sim in Similarity.All2D()) {
                var tx = new ConstrainedMesh2Input();
                for (int i = 0; i < baseIn.Points.Count; ++i) {
                    var q = sim.Apply2d(baseIn.Points[i]);
                    tx.Points.Add(q);
                }
                foreach (var r in baseIn.Rings) tx.Rings.Add(r);
                foreach (var s in baseIn.Segments) tx.Segments.Add(new Mesh2Segment(s.A, s.B, s.Marker, s.Locked));
                foreach (var h in baseIn.HoleSeeds) tx.HoleSeeds.Add(sim.Apply2d(h));
                foreach (var g in baseIn.Regions) tx.Regions.Add(Mesh2Region.BySeed(sim.Apply2d(g.Seed), g.Label));

                var r1 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 1 }.Compute(tx);
                var r4 = new ConstrainedDelaunayMesh2 { DivideAndConquer = true, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(tx);
                Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                Assert.Equal(Triangulation2Status.Success, r4.Status);
                Assert.Equal(MemoryCompactionHash.Of(r1), MemoryCompactionHash.Of(r4));
                AssertValidConstrainedInvariants(r4.Mesh);

                double areaScale = sim.Scale * sim.Scale;
                double expTotal = baseTotalArea * areaScale;
                double expReg5 = baseReg5Area * areaScale;
                Assert.True(Math.Abs(MeshAreaByLabel(r4.Mesh, null) - expTotal) <= 1e-6 * expTotal,
                    $"Total area mismatch under {sim.Name}");
                Assert.True(Math.Abs(MeshAreaByLabel(r4.Mesh, 5) - expReg5) <= 1e-6 * expReg5,
                    $"Region-5 area mismatch under {sim.Name}");

                if (sim.IsExact) {
                    Assert.Equal(baseDc.Mesh.Vertices.Count, r4.Mesh.Vertices.Count);
                    Assert.Equal(baseDc.Mesh.Triangles.Count, r4.Mesh.Triangles.Count);
                    Assert.Equal(baseDc.Mesh.Subsegments.Count, r4.Mesh.Subsegments.Count);
                    Assert.Equal(baseDc.Mesh.InputToVertex, r4.Mesh.InputToVertex);
                    for (int i = 0; i < baseDc.Mesh.Vertices.Count; ++i) {
                        var exp = sim.Apply2d(baseDc.Mesh.Vertices[i]);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(exp.x), BitConverter.DoubleToInt64Bits(r4.Mesh.Vertices[i].x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(exp.y), BitConverter.DoubleToInt64Bits(r4.Mesh.Vertices[i].y));
                    }
                    Assert.Equal(baseDc.Mesh.Triangles, r4.Mesh.Triangles);
                    Assert.Equal(baseDc.Mesh.TriangleLabels, r4.Mesh.TriangleLabels);
                    for (int i = 0; i < baseDc.Mesh.Subsegments.Count; ++i) {
                        Assert.Equal(baseDc.Mesh.Subsegments[i].A, r4.Mesh.Subsegments[i].A);
                        Assert.Equal(baseDc.Mesh.Subsegments[i].B, r4.Mesh.Subsegments[i].B);
                        Assert.Equal(baseDc.Mesh.Subsegments[i].Marker, r4.Mesh.Subsegments[i].Marker);
                        Assert.Equal(baseDc.Mesh.Subsegments[i].Locked, r4.Mesh.Subsegments[i].Locked);
                    }
                }
            }
        }

        [Theory]
        [InlineData("coastline", 2789159380442441338UL, 3913379839789881837UL, 13849189828036846373UL)]
        [InlineData("parcels", 916474450628745025UL, 17508717413707294801UL, 5076605580837997071UL)]
        [InlineData("terrain", 8945112347506126758UL, 18371154085529730920UL, 13849189828036846373UL)]
        [InlineData("near_merge", 10006781412897998257UL, 11244908742098956531UL, 5628674830018403849UL)]
        public void MasterPinned_CoordinateLevelHashes_MatchSerialAndOptionC(string kind, ulong expectedTriHash, ulong expectedSubHash, ulong expectedInputHash)
        {
            ConstrainedMesh2Input input = kind switch {
                "coastline" => MakeDyadicCoastline(16384),
                "parcels" => MakeDyadicParcels(91),
                "terrain" => MakeTerrain(128, withHeights: false),
                "near_merge" => MakeNearMergeCase16384(),
                _ => throw new ArgumentException(kind)
            };

            var ser = new ConstrainedDelaunayMesh2 { DivideAndConquer = false, MaxThreads = 1 }.Compute(input);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var dc = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(input);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, ser.Status);
            Assert.Equal(Triangulation2Status.Success, dc.Status);

            var sH = CoordinateLevelHashes(ser.Mesh);
            var dH = CoordinateLevelHashes(dc.Mesh);
            Assert.Equal(sH, dH);
            Assert.Equal((expectedTriHash, expectedSubHash, expectedInputHash), sH);
        }

        [Fact]
        public void MasterPinned_BelowThreshold_AndQualityMesh2_ExactSlotOrderHashes_MatchBitIdentically()
        {
            var below = MakeDyadicCoastline(16383);
            var r1 = new ConstrainedDelaunayMesh2 { MaxThreads = 1 }.Compute(below);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var r4 = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(below);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            ulong hBelow = MemoryCompactionHash.Of(r1);
            Assert.Equal(hBelow, MemoryCompactionHash.Of(r4));

            var qInput = MakeDyadicParcels(91); // 16,745 points >= 16,384; QualityMesh2 stays on serial kernel
            var qm = new QualityMesh2 { MinAngle = 20, SteinerLimit = 2000 }.Compute(qInput);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(Triangulation2Status.PointLimit, qm.Status);
            ulong hQm = MemoryCompactionHash.Of(qm);

            Assert.Equal(9209053650872733238UL, hBelow);
            // Updated for the SteinerLimitReached diagnostic appended when SteinerLimit = 2000 stops refinement, and for the status
            // PointLimit there (both hashed by MemoryCompactionHash.Of; the mesh is the same)
            Assert.Equal(4537743656073456652UL, hQm);
        }

        [Theory]
        [InlineData("coastline", 17896239954350150485UL, 1608746829187562416UL)]
        [InlineData("parcels", 17375620902683756844UL, 6333177291436885125UL)]
        [InlineData("terrain", 5856324575506277469UL, 7773346370977368730UL)]
        [InlineData("near_merge", 2349173684036328328UL, 4308495134756145838UL)]
        [InlineData("column", 12854701179129453145UL, 15344582689945911330UL)]
        public void OptionC_ExactSlotOrderHashes_NormalAndForcedFallback_MatchAcrossThreads(
            string kind, ulong expectedNormalHash, ulong expectedFallbackHash)
        {
            ConstrainedMesh2Input input = kind switch {
                "coastline" => MakeDyadicCoastline(16384),
                "parcels" => MakeDyadicParcels(91),
                "terrain" => MakeTerrain(128, withHeights: false),
                "near_merge" => MakeNearMergeCase16384(),
                "column" => MakeColumn(16384),
                _ => throw new ArgumentException(kind)
            };

            var ser = new ConstrainedDelaunayMesh2 { DivideAndConquer = false, MaxThreads = 1 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, ser.Status);
            var serCoord = CoordinateLevelHashes(ser.Mesh);

            // 1. Normal Option C (0 fallbacks), 1T and 4T bit-identical.
            var n1 = new ConstrainedDelaunayMesh2 { MaxThreads = 1 }.Compute(input);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, n1.Status);
            AssertValidConstrainedInvariants(n1.Mesh);
            Assert.Equal(serCoord, CoordinateLevelHashes(n1.Mesh));

            var n4 = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(input);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            ulong hNorm1 = MemoryCompactionHash.Of(n1);
            Assert.Equal(hNorm1, MemoryCompactionHash.Of(n4));

            // 2. Forced seam fallback (SeamWorkLimitOverrideForTests = 8), 1T and 4T bit-identical
            //    and matching master's coordinate-level geometry/subsegments/InputToVertex.
            int prev = DelaunayMesh2.SeamWorkLimitOverrideForTests;
            ulong hFb1;
            try {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = 8;

                var f1 = new ConstrainedDelaunayMesh2 { MaxThreads = 1 }.Compute(input);
                Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                int fb1 = ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;
                Assert.True(fb1 > 0, $"Expected SeamWorkLimitOverrideForTests=8 to trigger fallback on {kind}, got {fb1}.");
                Assert.Equal(Triangulation2Status.Success, f1.Status);
                AssertValidConstrainedInvariants(f1.Mesh);
                Assert.Equal(serCoord, CoordinateLevelHashes(f1.Mesh));

                var f4 = new ConstrainedDelaunayMesh2 { MaxThreads = 4 }.Compute(input);
                Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.Equal(fb1, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                hFb1 = MemoryCompactionHash.Of(f1);
                Assert.Equal(hFb1, MemoryCompactionHash.Of(f4));
            } finally {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = prev;
            }

            Assert.Equal((expectedNormalHash, expectedFallbackHash), (hNorm1, hFb1));
        }
    }
}
