using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and edge-case tests for the allocation and lookup optimizations in
    /// <see cref="ConstrainedDelaunayMesh2"/> and <see cref="DelaunayKernel2"/> (intrusive MergeNearPoints lists,
    /// SingleSource Piece fast path, RingParity singleton/solo-ring/multiplicity paths, CoverSubsegment fast paths and
    /// perpendicular filter, and zero-allocation Star enumeration).
    /// </summary>
    public class ConstrainedDelaunayMesh2OptimizationTests
    {
        static OracleReport Judge(Mesh2Input input, out Mesh2Output output)
        {
            output = new ConstrainedDelaunayMesh2Candidate().Run(input);
            return Oracle.Check(input, output, new OracleExpect { Milestone = Milestone.M2 });
        }

        // Guide claim: meshing-2d-and-tet#delaunay
        [Fact]
        public void MergeNearPoints_PreservesAscendingIndexOrder_IncludingIndexZero_AndDuplicateOfMerged()
        {
            // Square [0, 1]^2 so magnitude = 1, automatic tolerance = 2^-41, MergeNearPoints cell = 2 * tol.
            // Index 0 = (0, 0) tests ht == 0L (head = 0, tail = 0) and tail-appending onto cell 0.
            // Place P0 = (0.5, 0.5), P1 = (0.5 + 1.5*tol, 0.5) (> tol from P0, same cell),
            // P2 = (0.5 + 0.75*tol, 0.5) (within tol of BOTH P0 and P1), and P3 = P2 (exact duplicate of merged P2).
            // Ascending index order must merge P2 (and therefore P3) into P0, not P1; similarly near-origin points merge into index 0.
            double tol = ConstrainedDelaunayMesh2.AutoToleranceFactor;
            var input = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0),                    // 0
                    new Vector2d(1, 0),                    // 1
                    new Vector2d(1, 1),                    // 2
                    new Vector2d(0, 1),                    // 3
                    new Vector2d(0.5, 0.5),                // 4 (P0)
                    new Vector2d(0.5 + 1.5 * tol, 0.5),    // 5 (P1: same cell as P0, > tol away)
                    new Vector2d(0.5 + 0.75 * tol, 0.5),   // 6 (P2: within tol of P0 and P1 -> must merge into 4)
                    new Vector2d(0.5 + 0.75 * tol, 0.5),   // 7 (P3: exact duplicate of P2 -> must map to 4)
                    new Vector2d(1.5 * tol, 0),            // 8 (same cell as index 0, > tol away -> appended to cell 0)
                    new Vector2d(0.75 * tol, 0)            // 9 (within tol of index 0 and index 8 -> must merge into 0)
                }
            };
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            var m = res.Mesh;
            Assert.NotNull(m);
            Assert.True(m.TriangleCount > 0);
            Assert.Equal(0, m.InputToVertex[0]);
            Assert.Equal(8, m.InputToVertex[8]);
            Assert.Equal(0, m.InputToVertex[9]);   // merged into index 0 (ht == 0L head), not index 8
            Assert.Equal(4, m.InputToVertex[4]);
            Assert.Equal(5, m.InputToVertex[5]);
            Assert.Equal(4, m.InputToVertex[6]);   // merged into earlier P0 (index 4), not P1 (index 5)
            Assert.Equal(4, m.InputToVertex[7]);   // exact duplicate of merged point maps to P0 too (#863)
        }

        [Fact]
        public void RingParity_CoversNoRings_Parcels_Multiplicity_SoloRing_NestedAndRegionRings()
        {
            // 1. No rings at all (segments-only domain: fast path in RingParity)
            {
                var noRings = new Mesh2Input {
                    X = new double[] { 0, 10, 10, 0, 2, 8 },
                    Y = new double[] { 0, 0, 10, 10, 5, 5 }
                };
                noRings.Segments.Add(new SegmentInput(4, 5, 0));
                var r = Judge(noRings, out var o);
                Assert.True(r.Ok, r.ToString());
                Assert.True(o.Triangles.Length > 0);
            }

            // 2. Parcel grid with shared borders (2-source toggle cancellation + soloRing fast path + multi-marker Covering)
            {
                const int side = 5;
                var xs = new List<double>();
                var ys = new List<double>();
                for (int j = 0; j <= side; ++j)
                    for (int i = 0; i <= side; ++i) { xs.Add(i * 10.0); ys.Add(j * 10.0); }
                var parcels = new Mesh2Input { X = xs.ToArray(), Y = ys.ToArray() };
                for (int j = 0; j < side; ++j)
                    for (int i = 0; i < side; ++i) {
                        int a = j * (side + 1) + i;
                        parcels.Rings.Add(new RingInput(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, 100 + j * side + i));
                    }
                var r = Judge(parcels, out var o);
                Assert.True(r.Ok, r.ToString());
                Assert.Equal(2 * side * side, o.Triangles.Length);
                var direct = new ConstrainedDelaunayMesh2().Compute(ConstrainedDelaunayMesh2Candidate.Convert(parcels)).Mesh;
                // Every interior shared border must carry both adjacent parcels' markers (Marker == 0, 2 markers)
                int sharedBorders = direct.Subsegments.Count(s => s.Markers.Length == 2 && s.Marker == 0);
                Assert.Equal(2 * side * (side - 1), sharedBorders);
            }

            // 3. Same-ring multiplicity-2 cancellation (sc == 2 && r0 == r1 via a backtracking slit edge)
            {
                // Square [0,10]^2 with an inward slit (5,0) -> (5,5) -> (5,0) traversed twice by ring 0:
                // parity cancels across the slit so both sides remain inside the domain.
                var slit = new ConstrainedMesh2Input {
                    Points = {
                        new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 5),
                        new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10)
                    }
                };
                slit.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 1, 3, 4, 5 }, false, 1));
                var res = new ConstrainedDelaunayMesh2().Compute(slit);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                var m = res.Mesh;
                Assert.True(m.TryLocate(new Vector2d(2, 2), out _));
                Assert.True(m.TryLocate(new Vector2d(8, 2), out _));
                double area = m.Triangles.Sum(t => 0.5 * ((m.Vertices[t.b].x - m.Vertices[t.a].x) * (m.Vertices[t.c].y - m.Vertices[t.a].y)
                    - (m.Vertices[t.b].y - m.Vertices[t.a].y) * (m.Vertices[t.c].x - m.Vertices[t.a].x)));
                Assert.Equal(100.0, area, 12);
            }

            // 4. sc >= 3 coincident ring edges (with both odd and even multiplicities in scratch/oddBuf) + nested hole/island + soloRing + region ring
            {
                var input = new ConstrainedMesh2Input {
                    Points = {
                        new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),   // 0..4
                        new Vector2d(0, 5), new Vector2d(5, 5), new Vector2d(10, 5),                                               // 5..7
                        new Vector2d(1, 6), new Vector2d(9, 6), new Vector2d(9, 9), new Vector2d(1, 9),                            // 8..11 (hole)
                        new Vector2d(3, 7), new Vector2d(7, 7), new Vector2d(7, 8), new Vector2d(3, 8),                            // 12..15 (island)
                        new Vector2d(7, 0), new Vector2d(13, 0), new Vector2d(13, 10), new Vector2d(7, 10)                         // 16..19 (overlapping solo+multi ring)
                    }
                };
                // Ring 0 (outer [0,10]^2) traverses (0,0)-(5,0) once; Ring 1 (outer [0,10]x[0,5]) traverses (0,0)-(5,0) once;
                // Ring 2 (hole [0,5]x[0,5]) traverses (0,0)-(5,0) once; Region 0 (ring [0,10]x[0,5], label 42) traverses (0,0)-(5,0) once -> sc == 4 on (0,0)-(5,0)!
                // Also add a second slit-doubled traversal on (5,0)-(10,0) in Ring 1 (via 1->2->1->2) -> sc >= 4 with even/odd cancellation!
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4 }, false, 1));
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 1, 2, 7, 5 }, false, 2));
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 6, 5 }, true, 3));
                input.Rings.Add(new Mesh2Ring(new[] { 8, 9, 10, 11 }, true, 4));
                input.Rings.Add(new Mesh2Ring(new[] { 12, 13, 14, 15 }, false, 5));
                input.Rings.Add(new Mesh2Ring(new[] { 16, 17, 18, 19 }, false, 6));
                input.Regions.Add(Mesh2Region.ByRing(new[] { 0, 1, 2, 7, 5 }, 42));

                var res = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                var m = res.Mesh;
                Assert.True(m.TriangleCount > 0);
                Assert.False(m.TryLocate(new Vector2d(2.5, 2.5), out _));   // removed by Ring 2 (hole [0,5]x[0,5])
                Assert.True(m.TryLocate(new Vector2d(6, 2.5), out int regTri));
                Assert.Equal(42, m.TriangleLabels[regTri]);                 // inside Region 0
                Assert.False(m.TryLocate(new Vector2d(2, 7.5), out _));     // lake (Ring 3)
                Assert.True(m.TryLocate(new Vector2d(5, 7.5), out _));      // island (Ring 4)
                Assert.True(m.TryLocate(new Vector2d(12, 5), out int rightTri));
                Assert.Equal(0, m.TriangleLabels[rightTri]);                // outside Region 0, inside Ring 5 solo part
                for (int i = 0; i < m.TriangleCount; ++i) {
                    var t = m.Triangles[i];
                    Assert.True(ExactPredicates.Orient2d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c]) > 0);
                }
            }
        }

        [Fact]
        public void CoverSubsegment_PropagatesMarkersAndLocksWithinTube_AndSkipsOutsideTube()
        {
            double tol = ConstrainedDelaunayMesh2.AutoToleranceFactor;   // magnitude = 10 -> actualTol = 10 * 2^-41
            double tube = 2 * 10 * tol;                                   // 2 * actualTol

            // Case A: Uniform single marker (5) everywhere, one unlocked segment and one locked segment 0.75 * tube (= 1.5 * actualTol > actualTol) away.
            // MergeNearPoints keeps both segments distinct; even though markers are uniform, needLock must trigger CoverSubsegment and propagate Locked = true.
            {
                var input = new ConstrainedMesh2Input {
                    Points = {
                        new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                        new Vector2d(2, 5), new Vector2d(8, 5),
                        new Vector2d(2, 5 + 0.75 * tube), new Vector2d(8, 5 + 0.75 * tube)
                    }
                };
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 5));
                input.Segments.Add(new Mesh2Segment(4, 5, marker: 5, locked: false));
                input.Segments.Add(new Mesh2Segment(6, 7, marker: 5, locked: true));
                var res = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                var m = res.Mesh;
                // Endpoints 4 and 6 stayed distinct (not merged by MergeNearPoints)
                Assert.NotEqual(m.InputToVertex[4], m.InputToVertex[6]);
                var unlockedSeg = m.Subsegments.Where(s => m.Vertices[s.A].y == 5.0 && m.Vertices[s.B].y == 5.0).ToArray();
                Assert.NotEmpty(unlockedSeg);
                Assert.All(unlockedSeg, s => {
                    Assert.True(s.Locked);
                    Assert.Equal(5, s.Marker);
                    Assert.Equal(new[] { 5 }, s.Markers);
                });
            }

            // Case B: Three distinct non-merging segments spaced by 0.75 * tube (= 1.5 * actualTol > actualTol):
            // y = 5 (marker 30), y = 5 + 0.75 * tube (marker 7), y = 5 - 0.75 * tube (marker 15), plus y = 5 + 3.0 * tube (marker 99, locked).
            // All four segments remain distinct (not merged by MergeNearPoints), so CoverSubsegment itself must propagate [7, 15, 30]
            // onto y = 5, while y = 5 + 0.75 * tube sees only [7, 30] (1.5 * tube away from y = 5 - 0.75 * tube) and y = 5 + 3 * tube sees only [99].
            {
                double yTop = 5 + 0.75 * tube;
                double yBot = 5 - 0.75 * tube;
                double yFar = 5 + 3.0 * tube;
                var input = new ConstrainedMesh2Input {
                    Points = {
                        new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                        new Vector2d(2, 5), new Vector2d(8, 5),
                        new Vector2d(2, yTop), new Vector2d(8, yTop),
                        new Vector2d(2, yBot), new Vector2d(8, yBot),
                        new Vector2d(2, yFar), new Vector2d(8, yFar)
                    }
                };
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
                input.Segments.Add(new Mesh2Segment(4, 5, marker: 30, locked: false));
                input.Segments.Add(new Mesh2Segment(6, 7, marker: 7, locked: false));
                input.Segments.Add(new Mesh2Segment(8, 9, marker: 15, locked: false));
                input.Segments.Add(new Mesh2Segment(10, 11, marker: 99, locked: true));
                var res = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                var m = res.Mesh;
                Assert.NotEqual(m.InputToVertex[4], m.InputToVertex[6]);
                Assert.NotEqual(m.InputToVertex[4], m.InputToVertex[8]);
                var mid = m.Subsegments.Where(s => m.Vertices[s.A].y == 5.0 && m.Vertices[s.B].y == 5.0).ToArray();
                Assert.NotEmpty(mid);
                Assert.All(mid, s => {
                    Assert.Equal(new[] { 7, 15, 30 }, s.Markers);
                    Assert.Equal(0, s.Marker);
                    Assert.False(s.Locked);
                });
                var top = m.Subsegments.Where(s => m.Vertices[s.A].y == yTop && m.Vertices[s.B].y == yTop).ToArray();
                Assert.NotEmpty(top);
                Assert.All(top, s => {
                    Assert.Equal(new[] { 7, 30 }, s.Markers);
                    Assert.Equal(0, s.Marker);
                    Assert.False(s.Locked);
                });
                var far = m.Subsegments.Where(s => m.Vertices[s.A].y == yFar && m.Vertices[s.B].y == yFar).ToArray();
                Assert.NotEmpty(far);
                Assert.All(far, s => {
                    Assert.Equal(new[] { 99 }, s.Markers);
                    Assert.Equal(99, s.Marker);
                    Assert.True(s.Locked);
                });
            }
        }

        [Fact]
        public void CoverSubsegment_SourceAt99PercentTubeFarAlongLongSegment_PropagatesAndRejectsOutsideTube()
        {
            // Use non-power-of-two domain [0, 250]^2 (magnitude = 250 < 2^8 => scale = 2^-7 = 1/128, scaled extent 1.953):
            // 1. Long diagonal source S_long = (1, 1) -> (249, 249): scaled length = 248/128 * sqrt(2) ~= 2.74 > 2.02,
            //    scaled l2 ~= 7.51 > 4. At 0.99 * tube offset (near t in [0.90, 0.96]), cu^2 = 0.9801 * l2 * tube^2 ~= 7.36 * tube^2
            //    > perpFactor (4 * tube^2), so dropping '* l2' (limit = perpFactor) rejects T_longIn.
            // 2. Short horizontal source S_short = (20, 200) -> (30, 200): scaled l2 = (10/128)^2 ~= 0.0061 << 1,
            //    so replacing '* l2' with '* l2^3' (perpFactor * l2^3) rejects T_shortIn at 0.99 * tube.
            // 3. Opposite-side controls at 1.05 * tube must not inherit markers or locks.
            double tol = 250.0 * ConstrainedDelaunayMesh2.AutoToleranceFactor;
            double tube = 2.0 * tol;
            double invSqrt2 = Math.Sqrt(0.5);
            double nx = -invSqrt2, ny = invSqrt2;
            double lp0x = 224.2, lp0y = 224.2;  // t = 0.90 along (1, 1) -> (249, 249)
            double lp1x = 239.08, lp1y = 239.08; // t = 0.96 along (1, 1) -> (249, 249)
            var longInA = new Vector2d(lp0x + 0.99 * tube * nx, lp0y + 0.99 * tube * ny);
            var longInB = new Vector2d(lp1x + 0.99 * tube * nx, lp1y + 0.99 * tube * ny);
            var longOutA = new Vector2d(lp0x - 1.05 * tube * nx, lp0y - 1.05 * tube * ny);
            var longOutB = new Vector2d(lp1x - 1.05 * tube * nx, lp1y - 1.05 * tube * ny);

            var shortInA = new Vector2d(22.0, 200.0 + 0.99 * tube);
            var shortInB = new Vector2d(28.0, 200.0 + 0.99 * tube);
            var shortOutA = new Vector2d(22.0, 200.0 - 1.05 * tube);
            var shortOutB = new Vector2d(28.0, 200.0 - 1.05 * tube);

            var input = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(250, 0), new Vector2d(250, 250), new Vector2d(0, 250), // 0..3
                    new Vector2d(1, 1), new Vector2d(249, 249),                                             // 4..5 (S_long)
                    longInA, longInB,                                                                       // 6..7 (0.99 * tube)
                    longOutA, longOutB,                                                                     // 8..9 (1.05 * tube)
                    new Vector2d(20, 200), new Vector2d(30, 200),                                           // 10..11 (S_short)
                    shortInA, shortInB,                                                                     // 12..13 (0.99 * tube)
                    shortOutA, shortOutB                                                                    // 14..15 (1.05 * tube)
                }
            };
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            input.Segments.Add(new Mesh2Segment(4, 5, marker: 42, locked: true));
            input.Segments.Add(new Mesh2Segment(6, 7, marker: 7, locked: false));
            input.Segments.Add(new Mesh2Segment(8, 9, marker: 9, locked: false));
            input.Segments.Add(new Mesh2Segment(10, 11, marker: 52, locked: true));
            input.Segments.Add(new Mesh2Segment(12, 13, marker: 17, locked: false));
            input.Segments.Add(new Mesh2Segment(14, 15, marker: 19, locked: false));

            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            var m = res.Mesh;
            Assert.NotNull(m);
            Assert.True(m.TriangleCount > 0);
            int vInA = m.InputToVertex[6], vInB = m.InputToVertex[7];
            int vOutA = m.InputToVertex[8], vOutB = m.InputToVertex[9];
            int vS0 = m.InputToVertex[4], vS1 = m.InputToVertex[5];
            int vSh0 = m.InputToVertex[10], vSh1 = m.InputToVertex[11];
            int vShInA = m.InputToVertex[12], vShInB = m.InputToVertex[13];
            int vShOutA = m.InputToVertex[14], vShOutB = m.InputToVertex[15];
            Assert.NotEqual(vInA, vS0);
            Assert.NotEqual(vInB, vS1);
            Assert.NotEqual(vInA, vOutA);
            Assert.NotEqual(vInB, vOutB);
            Assert.NotEqual(vShInA, vSh0);
            Assert.NotEqual(vShInB, vSh1);
            Assert.NotEqual(vShInA, vShOutA);
            Assert.NotEqual(vShInB, vShOutB);
            // Verify mesh validity (finite vertices and strictly CCW triangles)
            for (int i = 0; i < m.Vertices.Count; ++i) {
                Assert.False(double.IsNaN(m.Vertices[i].x) || double.IsInfinity(m.Vertices[i].x));
                Assert.False(double.IsNaN(m.Vertices[i].y) || double.IsInfinity(m.Vertices[i].y));
            }
            for (int i = 0; i < m.TriangleCount; ++i) {
                var t = m.Triangles[i];
                Assert.True(ExactPredicates.Orient2d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c]) > 0);
            }
            // Both S_long and S_short stayed single unsplit subsegments (confirming propagation via CoverSubsegment, not InsertPiece)
            Assert.Single(m.Subsegments.Where(s => (s.A == vS0 && s.B == vS1) || (s.A == vS1 && s.B == vS0)));
            Assert.Single(m.Subsegments.Where(s => (s.A == vSh0 && s.B == vSh1) || (s.A == vSh1 && s.B == vSh0)));

            var segIn = m.Subsegments.Where(s => (s.A == vInA && s.B == vInB) || (s.A == vInB && s.B == vInA)).ToArray();
            Assert.Single(segIn);
            Assert.True(segIn[0].Locked, "Subsegment at 0.99 * tube far along long diagonal source must inherit Lock.");
            Assert.Equal(new[] { 7, 42 }, segIn[0].Markers);
            Assert.Equal(0, segIn[0].Marker);

            var segOut = m.Subsegments.Where(s => (s.A == vOutA && s.B == vOutB) || (s.A == vOutB && s.B == vOutA)).ToArray();
            Assert.Single(segOut);
            Assert.False(segOut[0].Locked, "Subsegment at 1.05 * tube from long source must not inherit Lock.");
            Assert.Equal(new[] { 9 }, segOut[0].Markers);
            Assert.Equal(9, segOut[0].Marker);

            var segShIn = m.Subsegments.Where(s => (s.A == vShInA && s.B == vShInB) || (s.A == vShInB && s.B == vShInA)).ToArray();
            Assert.Single(segShIn);
            Assert.True(segShIn[0].Locked, "Subsegment at 0.99 * tube along short source (scaled l2 << 1) must inherit Lock.");
            Assert.Equal(new[] { 17, 52 }, segShIn[0].Markers);
            Assert.Equal(0, segShIn[0].Marker);

            var segShOut = m.Subsegments.Where(s => (s.A == vShOutA && s.B == vShOutB) || (s.A == vShOutB && s.B == vShOutA)).ToArray();
            Assert.Single(segShOut);
            Assert.False(segShOut[0].Locked, "Subsegment at 1.05 * tube from short source must not inherit Lock.");
            Assert.Equal(new[] { 19 }, segShOut[0].Markers);
            Assert.Equal(19, segShOut[0].Marker);
        }

        [Fact]
        public void SingleSourceAndMultiSourceCrossings_PreserveHeightsAndProvenance()
        {
            // Collinear overlapping horizontal segments (multi-source) crossed by a vertical single-source segment,
            // plus a third diagonal passing within 0.25*tol of the crossing (exercises NearVertex).
            double tol = 10 * ConstrainedDelaunayMesh2.AutoToleranceFactor;
            var input = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                    new Vector2d(1, 5), new Vector2d(9, 5),
                    new Vector2d(2, 5), new Vector2d(8, 5),
                    new Vector2d(5, 1), new Vector2d(5, 9),
                    new Vector2d(2, 2 + 0.25 * tol), new Vector2d(8, 8 + 0.25 * tol)
                },
                Heights = new List<double> { 0, 0, 0, 0, 10, 10, 10, 10, 20, 20, 30, 30 }
            };
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            input.Segments.Add(new Mesh2Segment(4, 5, marker: 10));
            input.Segments.Add(new Mesh2Segment(6, 7, marker: 11));
            input.Segments.Add(new Mesh2Segment(8, 9, marker: 12));
            input.Segments.Add(new Mesh2Segment(10, 11, marker: 13));

            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            var m = res.Mesh;
            Assert.NotNull(m.Heights);
            Assert.Equal(m.Vertices.Count, m.Heights.Count);
            Assert.Equal(m.Subsegments.Count, m.SubsegmentSources.Length);
            Assert.Equal(m.Subsegments.Count, m.SubsegmentSourceIds.Length);
            Assert.NotNull(m.SavedSources);
            // NearVertex must merge the third diagonal's near-crossing into the single crossing vertex at (5, 5)
            Assert.Equal(13, m.Vertices.Count);
            var nearCrossings = new List<int>();
            for (int i = 12; i < m.Vertices.Count; ++i) {
                if (Math.Abs(m.Vertices[i].x - 5) <= 2 * tol && Math.Abs(m.Vertices[i].y - 5) <= 2 * tol) nearCrossings.Add(i);
            }
            Assert.Single(nearCrossings);
            Assert.Equal(10.0, m.Heights[nearCrossings[0]]);
            for (int i = 0; i < m.TriangleCount; ++i) {
                var t = m.Triangles[i];
                Assert.True(ExactPredicates.Orient2d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c]) > 0);
            }
        }

        [Fact]
        public void DelaunayKernel2_Star_StructEnumerator_MatchesBoxedIEnumerable()
        {
            double[] x = { 0, 4, 4, 0, 2, 1, 3 };
            double[] y = { 0, 0, 4, 4, 2, 1, 3 };
            int[] inp = { 0, 1, 2, 3, 4, 5, 6 };
            var k = new DelaunayKernel2(x, y, inp);
            Assert.True(k.Build(default(System.Threading.CancellationToken)));
            k.BeginConstraints();
            for (int v = 0; v < k.N; ++v) {
                var viaForeach = new List<int>();
                foreach (int e in k.Star(v)) viaForeach.Add(e);
                var viaLinq = k.Star(v).ToList();
                Assert.NotEmpty(viaForeach);
                Assert.Equal(viaLinq, viaForeach);
            }
            // Infinite vertex has leaving[Infinite] == -1: empty star
            var emptyForeach = new List<int>();
            foreach (int e in k.Star(k.Infinite)) emptyForeach.Add(e);
            Assert.Empty(emptyForeach);
            Assert.Empty(k.Star(k.Infinite).ToList());
        }

        static Mesh2Input RichInput()
        {
            var xs = new List<double>();
            var ys = new List<double>();
            const int side = 3;
            for (int j = 0; j <= side; ++j)
                for (int i = 0; i <= side; ++i) { xs.Add(i * 4.0); ys.Add(j * 4.0); }
            var input = new Mesh2Input { X = xs.ToArray(), Y = ys.ToArray() };
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int a = j * (side + 1) + i;
                    input.Rings.Add(new RingInput(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, 10 + j * side + i));
                }
            int Add(double x, double y) { input.X = input.X.Concat(new[] { x }).ToArray(); input.Y = input.Y.Concat(new[] { y }).ToArray(); return input.Count - 1; }
            // Hole inside parcel (1, 1)
            int h0 = Add(5, 5), h1 = Add(7, 5), h2 = Add(7, 7), h3 = Add(5, 7);
            input.Rings.Add(new RingInput(new[] { h0, h1, h2, h3 }, true, 99));
            // Crossing segments with distinct markers across parcels
            input.Segments.Add(new SegmentInput(Add(1, 1), Add(11, 11), 201));
            input.Segments.Add(new SegmentInput(Add(1, 11), Add(11, 1), 202));
            // Region ring
            int r0 = Add(0.5, 0.5), r1 = Add(3.5, 0.5), r2 = Add(3.5, 3.5), r3 = Add(0.5, 3.5);
            input.Regions.Add(new RegionInput { Ring = new[] { r0, r1, r2, r3 }, Label = 77 });
            return input;
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void RichInput_SimilarityAll2D_PassesOracleAndExactScaleBitIdentical(string name)
        {
            var s = Similarity.All2D().First(x => x.Name == name);
            var input = RichInput();
            var e = s.Rotation * Vector3d.AxisX;
            double norm = Math.Sqrt(e.x * e.x + e.y * e.y), cos = e.x / norm, sin = e.y / norm;
            var moved = RichInput();
            for (int i = 0; i < input.Count; ++i) {
                moved.X[i] = s.Scale * (cos * input.X[i] - sin * input.Y[i]) + s.Translation.x;
                moved.Y[i] = s.Scale * (sin * input.X[i] + cos * input.Y[i]) + s.Translation.y;
            }
            Assert.True(Judge(input, out var a).Ok);
            var report = Judge(moved, out var b);
            Assert.True(report.Ok, name + ": " + report);
            if (s.IsExact) {
                Assert.Equal(a.Triangles.Length, b.Triangles.Length);
                Assert.Equal(a.Subsegments.Count, b.Subsegments.Count);
                Assert.Equal(a.TriangleLabels, b.TriangleLabels);
                for (int i = 0; i < a.VX.Length; ++i) {
                    Assert.Equal(a.VX[i] * s.Scale, b.VX[i]);
                    Assert.Equal(a.VY[i] * s.Scale, b.VY[i]);
                }
            }
        }

        [Fact]
        public void RichInput_ReuseAcrossDistinctInputsAndParallel_BitIdentical()
        {
            var mesher = new ConstrainedDelaunayMesh2();
            // Compute a different input A first on the same instance, then compute input B and compare with a fresh instance.
            var other = new ConstrainedMesh2Input {
                Points = { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2) }
            };
            other.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 3));
            Assert.Equal(Triangulation2Status.Success, mesher.Compute(other).Status);

            var input = ConstrainedDelaunayMesh2Candidate.Convert(RichInput());
            var reused = mesher.Compute(input);
            var fresh = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, reused.Status);
            Assert.Equal(Triangulation2Status.Success, fresh.Status);
            Assert.Equal(fresh.Mesh.Vertices, reused.Mesh.Vertices);
            Assert.Equal(fresh.Mesh.Triangles, reused.Mesh.Triangles);
            Assert.Equal(fresh.Mesh.Neighbours, reused.Mesh.Neighbours);
            Assert.Equal(fresh.Mesh.TriangleLabels, reused.Mesh.TriangleLabels);
            Assert.Equal(
                fresh.Mesh.Subsegments.Select(s => (s.A, s.B, s.Marker, s.Locked, string.Join(",", s.Markers))),
                reused.Mesh.Subsegments.Select(s => (s.A, s.B, s.Marker, s.Locked, string.Join(",", s.Markers))));

            var parallel = new ConstrainedMesh2[6];
            Parallel.For(0, parallel.Length, i => parallel[i] = mesher.Compute(input).Mesh);
            for (int i = 0; i < parallel.Length; ++i) {
                Assert.Equal(fresh.Mesh.Vertices, parallel[i].Vertices);
                Assert.Equal(fresh.Mesh.Triangles, parallel[i].Triangles);
                Assert.Equal(fresh.Mesh.TriangleLabels, parallel[i].TriangleLabels);
                Assert.Equal(
                    fresh.Mesh.Subsegments.Select(s => (s.A, s.B, s.Marker, s.Locked, string.Join(",", s.Markers))),
                    parallel[i].Subsegments.Select(s => (s.A, s.B, s.Marker, s.Locked, string.Join(",", s.Markers))));
            }
        }

        static ConstrainedMesh2Input MakePerfCoastline(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n, r = 10000 * (1 + 0.01 * (Next() - 0.5));
                input.Points.Add(new Vector2d(Math.Round(500000 + r * Math.Cos(a), 2), Math.Round(5700000 + r * Math.Sin(a), 2)));
                ring[i] = i;
            }
            input.Rings.Add(new Mesh2Ring(ring));
            return input;
        }

        static ConstrainedMesh2Input MakePerfParcels(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            int side = Math.Max(1, (int)Math.Sqrt(n / 2.0));
            for (int j = 0; j <= side; ++j)
                for (int i = 0; i <= side; ++i) input.Points.Add(new Vector2d(300000 + 20 * i, 5600000 + 20 * j));
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int a = j * (side + 1) + i;
                    input.Rings.Add(new Mesh2Ring(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, j * side + i));
                    input.Points.Add(new Vector2d(300000 + 20 * i + 20 * Next(), 5600000 + 20 * j + 20 * Next()));
                }
            return input;
        }

        static ConstrainedMesh2Input MakePerfCrossings(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int i = 0; i < n / 2; ++i) {
                input.Points.Add(new Vector2d(Next(), Next()));
                input.Points.Add(new Vector2d(Next(), Next()));
                input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1, i % 7));
            }
            return input;
        }

        static ConstrainedMesh2Input MakeRichMultiFeatureInput()
        {
            var input = ConstrainedDelaunayMesh2Candidate.Convert(RichInput());
            // Add a 3-way overlapping segment chain (exercises 1 -> 2 -> 3+ source promotion),
            // a locked segment, a hole seed, a region seed, and per-vertex heights.
            int p0 = input.Points.Count;
            input.Points.Add(new Vector2d(0.0, 4.0));
            input.Points.Add(new Vector2d(12.0, 4.0));
            input.Points.Add(new Vector2d(4.0, 4.0));
            input.Points.Add(new Vector2d(8.0, 4.0));
            input.Segments.Add(new Mesh2Segment(p0, p0 + 1, marker: 301, locked: true));
            input.Segments.Add(new Mesh2Segment(p0 + 2, p0 + 3, marker: 302));
            input.Segments.Add(new Mesh2Segment(p0, p0 + 3, marker: 303));
            input.HoleSeeds.Add(new Vector2d(6.0, 6.0));
            input.Regions.Add(new Mesh2Region { Seed = new Vector2d(10.0, 10.0), Label = 88 });
            input.Heights = new List<double>(input.Points.Count);
            for (int i = 0; i < input.Points.Count; ++i)
                input.Heights.Add(0.5 * input.Points[i].x + 0.25 * input.Points[i].y);
            return input;
        }

        static ConstrainedMesh2Input MakeDyadicCoastline(int n)
        {
            // Pure dyadic/integer star-shaped boundary around a 1024x1024 box (no trig or Math.Round, cross-platform bit-identical).
            int perSide = n / 4;
            int total = perSide * 4;
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)total;
            double Jitter() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return ((int)(s & 63) - 32) * 0.125; }
            var ring = new int[total];
            int idx = 0;
            for (int side = 0; side < 4; ++side) {
                for (int i = 0; i < perSide; ++i) {
                    double t = i * (1024.0 / perSide);
                    double j = Jitter();
                    double px, py;
                    switch (side) {
                        case 0: px = 500000.0 + t; py = 5700000.0 + j; break;
                        case 1: px = 501024.0 + j; py = 5700000.0 + t; break;
                        case 2: px = 501024.0 - t; py = 5701024.0 + j; break;
                        default: px = 500000.0 + j; py = 5701024.0 - t; break;
                    }
                    input.Points.Add(new Vector2d(px, py));
                    ring[idx] = idx;
                    ++idx;
                }
            }
            input.Rings.Add(new Mesh2Ring(ring));
            return input;
        }

        [Fact]
        public void MemoryCompaction_BitIdenticalHashes_MatchMaster()
        {
            // All 7 inputs and options use purely dyadic/integer coordinates and parameters (no Math.Sin/Cos/Round)
            // so the pinned 64-bit hashes are identical across Linux, Windows, macOS, net10.0 and net48.
            var coast = MakeDyadicCoastline(1024);
            var coastRes = new ConstrainedDelaunayMesh2().Compute(coast);
            ulong hCoast = MemoryCompactionHash.Of(coastRes, new[] {
                coast.Points[0], coast.Points[512], new Vector2d(500512, 5700512), new Vector2d(0, 0)
            });

            var parcels = MakePerfParcels(1013);
            var parcelsRes = new ConstrainedDelaunayMesh2().Compute(parcels);
            ulong hParcels = MemoryCompactionHash.Of(parcelsRes, new[] {
                parcels.Points[0], parcels.Points[50], new Vector2d(300010, 5600010), new Vector2d(300020, 5600010), new Vector2d(0, 0)
            });

            var crossings = MakePerfCrossings(200);
            var crossingsRes = new ConstrainedDelaunayMesh2().Compute(crossings);
            ulong hCrossings = MemoryCompactionHash.Of(crossingsRes, new[] {
                crossings.Points[0], new Vector2d(0.5, 0.5), new Vector2d(-1, -1)
            });

            var rich = MakeRichMultiFeatureInput();
            var richRes = new ConstrainedDelaunayMesh2().Compute(rich);
            ulong hRich = MemoryCompactionHash.Of(richRes, new[] {
                new Vector2d(0, 0), new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 6), new Vector2d(2, 2), new Vector2d(10, 10), new Vector2d(20, 20)
            });

            var snapRes = new ConstrainedDelaunayMesh2 { SnapTolerance = 0.0625 }.Compute(rich);
            ulong hSnap = MemoryCompactionHash.Of(snapRes, new[] {
                new Vector2d(0, 0), new Vector2d(2, 2), new Vector2d(6, 6), new Vector2d(10, 10)
            });

            var pass1 = new QualityMesh2 { MaxArea = 2.0 }.Compute(rich);
            var pass2 = new QualityMesh2 { MaxArea = 0.5 }.Refine(pass1.Mesh);
            ulong hRefine = MemoryCompactionHash.Of(pass2, new[] {
                new Vector2d(0, 0), new Vector2d(4, 4), new Vector2d(2, 2), new Vector2d(10, 10)
            });

            // 7th case (MemoryCompactionCase): a hull domain whose hull edges have no input segment (Hull sources), -0.0 coordinates, and a
            // WithInputMapping that drops a vertex strictly inside the hole (detached SavedSources), through Refine as well.
            var seventh = MemoryCompactionCase.Run();
            Assert.Equal(11, seventh.Refined.SavedSources.Length);
            Assert.Equal(4, seventh.Refined.SavedSources.Count(s => s.Hull));
            Assert.Equal(0, seventh.Base.SavedSources.Count(s => s.Hull));
            Assert.Contains(seventh.Compact.SavedSources, s => s.VB < 0 && s.Locked && s.BX == 8.0 && s.BY == 8.0);
            Assert.Contains(seventh.RefinedCompact.SavedSources, s => s.VB < 0 && s.Locked && s.BX == 8.0 && s.BY == 8.0);
            Assert.All(seventh.Base.Vertices, v => { Assert.NotEqual(long.MinValue, BitConverter.DoubleToInt64Bits(v.x)); Assert.NotEqual(long.MinValue, BitConverter.DoubleToInt64Bits(v.y)); });

            // All 7 hashes pinned bit-for-bit across geometry, topology, subsegments, markers, heights, provenance metadata,
            // SavedSources, and TryLocate queries (hRich, hSnap, hRefine, seventh.Hash re-pinned for #2557 canonical cocircular tie diagonals:
            // hRich was 0xBE7AE4DFC11BBD6AUL, hSnap was 0x8B4C1CB54B7ADA9AUL, hRefine was 0x0281FA073BFD8070UL, seventh.Hash was 0xE8CA8F002E558523UL).
            Assert.Equal(0x1EE046288D14710EUL, hCoast);
            Assert.Equal(0xE1B2594D8781843EUL, hParcels);
            Assert.Equal(0x6CA33D29EE192A16UL, hCrossings);
            Assert.Equal(0xB1CAFA7D0B500775UL, hRich);
            Assert.Equal(0x3AFE53F975CA249EUL, hSnap);
            Assert.Equal(0x4FCD9A8BD3070F2BUL, hRefine);
            Assert.Equal(0xB8C5C65645E39F0EUL, seventh.Hash);
        }

        [Fact]
        public void Validate_AllErrorPaths_MatchExactExceptionTypeAndMessage()
        {
            var mesher = new ConstrainedDelaunayMesh2();

            // input.Points is null
            var nullPts = new ConstrainedMesh2Input { Points = null };
            Assert.Equal("input.Points is null", Assert.Throws<ArgumentException>(() => mesher.Compute(nullPts)).Message);

            // points[i] invalid x / y (NaN, Infinity, > 1e70)
            var badPtX = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(double.NaN, 1) } };
            Assert.Equal("points[1] has an invalid x coordinate (NaN): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badPtX)).Message);

            var badPtXHuge = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(2e70, 1) } };
            Assert.Equal("points[1] has an invalid x coordinate (2E+70): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badPtXHuge)).Message);

            var badPtY = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, -2e70) } };
            Assert.Equal("points[1] has an invalid y coordinate (-2E+70): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badPtY)).Message);

            var badPtYNaN = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, double.NaN) } };
            Assert.Equal("points[1] has an invalid y coordinate (NaN): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badPtYNaN)).Message);

            // segments[i] null / A / B out of range (including ptCount == 0 and int.MinValue)
            var nullSeg = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Segments = { null } };
            Assert.Equal("segments[0] is null", Assert.Throws<ArgumentException>(() => mesher.Compute(nullSeg)).Message);

            var badSegA = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Segments = { new Mesh2Segment(-1, 1) } };
            Assert.Equal("segments[0].A refers to point -1, which does not exist (2 points)",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badSegA)).Message);

            var badSegAMin = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Segments = { new Mesh2Segment(int.MinValue, 1) } };
            Assert.Equal("segments[0].A refers to point -2147483648, which does not exist (2 points)",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badSegAMin)).Message);

            var badSegB = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Segments = { new Mesh2Segment(0, 2) } };
            Assert.Equal("segments[0].B refers to point 2, which does not exist (2 points)",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badSegB)).Message);

            var badSegEmpty = new ConstrainedMesh2Input { Segments = { new Mesh2Segment(0, 0) } };
            Assert.Equal("segments[0].A refers to point 0, which does not exist (0 points)",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badSegEmpty)).Message);

            // rings[i] null / null Vertices / out of range vertex
            var nullRing = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, Rings = { null } };
            Assert.Equal("rings[0] is null", Assert.Throws<ArgumentException>(() => mesher.Compute(nullRing)).Message);

            var noVertsRing = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, Rings = { new Mesh2Ring(null) } };
            Assert.Equal("rings[0] has no vertices", Assert.Throws<ArgumentException>(() => mesher.Compute(noVertsRing)).Message);

            var badRingV = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Rings = { new Mesh2Ring(new[] { 0, 5 }) } };
            Assert.Equal("rings[0] refers to point 5, which does not exist (2 points)",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badRingV)).Message);

            // holeSeeds[i] invalid x AND invalid y
            var badHoleX = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, HoleSeeds = { new Vector2d(double.PositiveInfinity, 0) } };
            Assert.Equal("holeSeeds[0] has an invalid x coordinate (Infinity): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badHoleX)).Message);

            var badHoleY = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, HoleSeeds = { new Vector2d(0, double.NaN) } };
            Assert.Equal("holeSeeds[0] has an invalid y coordinate (NaN): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badHoleY)).Message);

            // regions[i] null / out of range Ring / invalid Seed x AND y
            var nullReg = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, Regions = { null } };
            Assert.Equal("regions[0] is null", Assert.Throws<ArgumentException>(() => mesher.Compute(nullReg)).Message);

            var badRegRing = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, Regions = { new Mesh2Region { Ring = new[] { -2 } } } };
            Assert.Equal("regions[0] refers to point -2, which does not exist (1 points)",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badRegRing)).Message);

            var badRegSeedX = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, Regions = { new Mesh2Region { Seed = new Vector2d(2e70, 0) } } };
            Assert.Equal("regions[0].Seed has an invalid x coordinate (2E+70): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badRegSeedX)).Message);

            var badRegSeedY = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0) }, Regions = { new Mesh2Region { Seed = new Vector2d(0, double.NegativeInfinity) } } };
            Assert.Equal("regions[0].Seed has an invalid y coordinate (-Infinity): it must be finite and at most 1e70 in absolute value.",
                Assert.Throws<ArgumentException>(() => mesher.Compute(badRegSeedY)).Message);

            // heights count mismatch / non-finite
            var badHCount = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Heights = new List<double> { 1.0 } };
            Assert.Equal("heights: one per point is needed", Assert.Throws<ArgumentException>(() => mesher.Compute(badHCount)).Message);

            var badHVal = new ConstrainedMesh2Input { Points = { new Vector2d(0, 0), new Vector2d(1, 0) }, Heights = new List<double> { 1.0, double.NaN } };
            Assert.Equal("heights[1] is not finite", Assert.Throws<ArgumentException>(() => mesher.Compute(badHVal)).Message);
        }

        [Fact]
        public void ConstraintSourceTable_HandlesZeroOneTwoThreePlus_CopyIsolation_AndSliceApi()
        {
            // default(ConstraintSourceSlice) must be genuinely empty (not { 0, 0 }).
            var emptyDefault = default(DelaunayKernel2.ConstraintSourceSlice);
            Assert.Equal(0, emptyDefault.Count);
            Assert.False(emptyDefault.Contains(0));
            Assert.False(emptyDefault.Contains(-1));
            Assert.Empty(emptyDefault.ToList());
            Assert.False(emptyDefault.Any(_ => true));
            Assert.Throws<ArgumentOutOfRangeException>(() => { int _ = emptyDefault[0]; });

            // UnconstrainSlice on an unconstrained kernel edge must return an empty slice.
            {
                double[] kx = { 0, 4, 4, 0 }, ky = { 0, 0, 4, 4 };
                int[] kinp = { 0, 1, 2, 3 };
                var k = new DelaunayKernel2(kx, ky, kinp);
                Assert.True(k.Build(default));
                k.BeginConstraints();
                int e0 = k.FindEdge(0, 1);
                Assert.True(e0 >= 0);
                var uncons = k.UnconstrainSlice(e0);
                Assert.Equal(0, uncons.Count);
                Assert.False(uncons.Contains(0));
                Assert.Empty(uncons.ToList());
            }

            var table = new DelaunayKernel2.ConstraintSourceTable();
            int id0 = table.AddList(new List<int>());
            int id1 = table.AddSingle(7);
            int id2 = table.AddList(new List<int> { 10, 20 });
            int id3 = table.AddList(new List<int> { 1, 2, 3 });

            Assert.Equal(4, table.Count);
            Assert.Equal(0, table[id0].Count);
            Assert.False(table[id0].Contains(-1));
            Assert.False(table[id0].Contains(0));

            // Defensive range and negative-source checks
            Assert.Throws<ArgumentOutOfRangeException>(() => { var _ = table[-1]; });
            Assert.Throws<ArgumentOutOfRangeException>(() => { var _ = table[4]; });
            Assert.Throws<ArgumentOutOfRangeException>(() => table.AddSingle(-1));
            Assert.Throws<ArgumentOutOfRangeException>(() => table.AddList(new List<int> { 0, -2 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => table.AddSourceIfMissing(id1, -1));
            Assert.Throws<ArgumentOutOfRangeException>(() => table.AddSourceIfMissing(4, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => table.Copy(4));

            // 0 -> 1 -> 2 -> 3 -> 4 promotion with duplicate suppression and order preservation
            table.AddSourceIfMissing(id0, 5);
            Assert.Equal(new[] { 5 }, table[id0].ToList());
            table.AddSourceIfMissing(id0, 5);
            Assert.Equal(new[] { 5 }, table[id0].ToList());
            table.AddSourceIfMissing(id0, 9);
            Assert.Equal(new[] { 5, 9 }, table[id0].ToList());
            table.AddSourceIfMissing(id0, 5);
            table.AddSourceIfMissing(id0, 9);
            Assert.Equal(new[] { 5, 9 }, table[id0].ToList());
            table.AddSourceIfMissing(id0, 12);
            Assert.Equal(new[] { 5, 9, 12 }, table[id0].ToList());
            table.AddSourceIfMissing(id0, 9);
            table.AddSourceIfMissing(id0, 15);
            Assert.Equal(new[] { 5, 9, 12, 15 }, table[id0].ToList());
            Assert.False(table[id0].Contains(-1));
            Assert.True(table[id0].Contains(12));
            Assert.True(table[id0].Any(v => v == 15));
            Assert.False(table[id0].Any(v => v == 99));

            // Struct foreach enumeration matches indexing
            var seen = new List<int>();
            foreach (int s in table[id0]) seen.Add(s);
            Assert.Equal(new[] { 5, 9, 12, 15 }, seen);

            // Copy isolation across 1, 2, and 3+ sources
            int c1 = table.Copy(id1);
            int c2 = table.Copy(id2);
            int c3 = table.Copy(id3);
            table.AddSourceIfMissing(c1, 8);
            table.AddSourceIfMissing(c2, 30);
            table.AddSourceIfMissing(c3, 4);

            Assert.Equal(new[] { 7 }, table[id1].ToList());
            Assert.Equal(new[] { 7, 8 }, table[c1].ToList());
            Assert.Equal(new[] { 10, 20 }, table[id2].ToList());
            Assert.Equal(new[] { 10, 20, 30 }, table[c2].ToList());
            Assert.Equal(new[] { 1, 2, 3 }, table[id3].ToList());
            Assert.Equal(new[] { 1, 2, 3, 4 }, table[c3].ToList());

            // Detached ToList does not alias internal overflow list
            var detached = table[id3].ToList();
            detached.Add(999);
            Assert.Equal(new[] { 1, 2, 3 }, table[id3].ToList());
        }

        [Fact]
        public void ConstrainedMesh2_LazyLeavingAndMetadata_ThreadSafeAndPreservesDetachedCoords()
        {
            var rich = MakeRichMultiFeatureInput();
            var res = new ConstrainedDelaunayMesh2().Compute(rich);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            var mesh = res.Mesh;

            // Concurrent TryLocate (hitting vertices, edges, interiors, holes, exterior) + concurrent lazy metadata reads
            var queries = new[] {
                new Vector2d(0, 0), new Vector2d(4, 4), new Vector2d(8, 4), new Vector2d(6, 4),
                new Vector2d(2, 2), new Vector2d(6, 6), new Vector2d(10, 10), new Vector2d(20, 20)
            };
            var results = new (bool found, int tid)[8][];
            var srcCounts = new int[8];
            var savedCounts = new int[8];
            Parallel.For(0, 8, w => {
                var row = new (bool, int)[queries.Length];
                for (int i = 0; i < queries.Length; ++i) {
                    bool ok = mesh.TryLocate(queries[i], out int tid);
                    row[i] = (ok, tid);
                }
                results[w] = row;
                srcCounts[w] = mesh.SubsegmentSources.Length;
                savedCounts[w] = mesh.SavedSources.Length;
            });
            for (int w = 1; w < 8; ++w) {
                Assert.Equal(results[0], results[w]);
                Assert.Equal(srcCounts[0], srcCounts[w]);
                Assert.Equal(savedCounts[0], savedCounts[w]);
            }

            // Explicit detached-SavedSources test:
            // Outer square [0,10]^2 (0..3), hole [3,7]^2 (4..7), and a segment from (1,5) (id 8, in domain)
            // to (5,5) (id 9, strictly inside the hole so it belongs to no domain triangle).
            var holeSegInput = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                    new Vector2d(3, 3), new Vector2d(7, 3), new Vector2d(7, 7), new Vector2d(3, 7),
                    new Vector2d(1, 5), new Vector2d(5, 5)
                }
            };
            holeSegInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            holeSegInput.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, true, 2));
            holeSegInput.Segments.Add(new Mesh2Segment(8, 9, marker: 42, locked: true));
            var baseMesh = new ConstrainedDelaunayMesh2().Compute(holeSegInput).Mesh;
            Assert.NotNull(baseMesh);

            // Step 1: Compact with reducedInputCount = 9 so vertex 9 ((5,5), unused in any domain triangle) is dropped!
            // The active SavedSource for segment 8->9 loses VB (becomes -1) and must preserve (5, 5) via detachedSavedCoords.
            var map9 = new int[9];
            for (int i = 0; i < 9; ++i) map9[i] = baseMesh.InputToVertex[i];
            var compacted1 = baseMesh.WithInputMapping(9, map9, keepMetadata: true);
            Assert.Equal(baseMesh.Vertices.Count - 1, compacted1.Vertices.Count);
            Assert.NotNull(compacted1.detachedSavedCoords);
            var segSrc1 = compacted1.SavedSources.Single(s => s.Marker == 42);
            Assert.Equal(-1, segSrc1.VB);
            Assert.Equal(1.0, segSrc1.AX);
            Assert.Equal(5.0, segSrc1.AY);
            Assert.Equal(5.0, segSrc1.BX);
            Assert.Equal(5.0, segSrc1.BY);
            Assert.True(segSrc1.Locked);

            // Step 2: Drop vertex 10 first (detaching marker 42's VB), then drop unused vertex 9
            // (exercising the already-detached (s.Flags & 4) != 0 copy branch in WithInputMapping).
            var holeSegInput3 = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                    new Vector2d(3, 3), new Vector2d(7, 3), new Vector2d(7, 7), new Vector2d(3, 7),
                    new Vector2d(1, 5), new Vector2d(5, 6), new Vector2d(5, 5)
                }
            };
            holeSegInput3.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            holeSegInput3.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, true, 2));
            holeSegInput3.Segments.Add(new Mesh2Segment(8, 10, marker: 42, locked: true));
            var m3 = new ConstrainedDelaunayMesh2().Compute(holeSegInput3).Mesh;
            var map10 = new int[10];
            for (int i = 0; i < 10; ++i) map10[i] = m3.InputToVertex[i];
            var det1 = m3.WithInputMapping(10, map10, keepMetadata: true); // drops id 10 -> detaches marker 42
            Assert.NotNull(det1.detachedSavedCoords);
            var map9b = new int[9];
            for (int i = 0; i < 9; ++i) map9b[i] = det1.InputToVertex[i];
            var det2 = det1.WithInputMapping(9, map9b, keepMetadata: true); // drops id 9 -> exercises (s.Flags & 4) != 0 copy!
            Assert.NotNull(det2.detachedSavedCoords);
            var segSrc2 = det2.SavedSources.Single(s => s.Marker == 42);
            Assert.Equal(-1, segSrc2.VB);
            Assert.Equal(5.0, segSrc2.BX);
            Assert.Equal(5.0, segSrc2.BY);

            // Step 3: Feed compacted1 (with detached VB == -1) into QualityMesh2.Refine -> exercises Builder.Build detached branch!
            var refined = new QualityMesh2 { MaxArea = 4.0 }.Refine(compacted1);
            Assert.Equal(Triangulation2Status.Success, refined.Status);
            Assert.NotNull(refined.Mesh.detachedSavedCoords);
            var segSrc3 = refined.Mesh.SavedSources.Single(s => s.Marker == 42);
            Assert.Equal(-1, segSrc3.VB);
            Assert.Equal(1.0, segSrc3.AX);
            Assert.Equal(5.0, segSrc3.AY);
            Assert.Equal(5.0, segSrc3.BX);
            Assert.Equal(5.0, segSrc3.BY);

            // Step 4: Verify EnsureLeaving bounds by 3 * fullSlots (not fullV.Length) on a mesh with slack in fullV
            // (small 4-point ring has V capacity >= 2*N = 8 slots while real+ghost slots = 2*N - 2 = 6, leaving trailing 0s in fullV!).
            var sq = new ConstrainedMesh2Input {
                Points = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) }
            };
            sq.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            var sqMesh = new ConstrainedDelaunayMesh2().Compute(sq).Mesh;
            for (int i = 0; i < sqMesh.Vertices.Count; ++i) {
                Assert.True(sqMesh.TryLocate(sqMesh.Vertices[i], out int tid), $"TryLocate failed on vertex {i}");
                Assert.InRange(tid, 0, sqMesh.TriangleCount - 1);
            }
        }

        [Fact]
        public void QualityMesh2_ComputeAndRefineTwiceOnOneInstance_SecondMeshDoesNotAliasTheFirst()
        {
            // The kernel's V/H/X/Y are handed to the mesh without a copy: a second Compute or Refine on the same instance must build
            // fresh buffers, so that the first mesh (its triangles, TryLocate, saved sources) is unchanged afterwards.
            var q = new[] { new Vector2d(0, 0), new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(2, 2), new Vector2d(10, 10), new Vector2d(20, 20) };
            var mesher = new QualityMesh2 { MaxArea = 2.0 };
            var first = mesher.Compute(MakeRichMultiFeatureInput());
            ulong h1 = MemoryCompactionHash.Of(first, q);
            var firstRefined = new QualityMesh2 { MaxArea = 0.5 }.Refine(first.Mesh);
            ulong hr1 = MemoryCompactionHash.Of(firstRefined, q);

            // a different input in between, then the same inputs again
            var other = mesher.Compute(MakePerfParcels(300));
            Assert.Equal(Triangulation2Status.Success, other.Status);
            var second = mesher.Compute(MakeRichMultiFeatureInput());
            Assert.Equal(h1, MemoryCompactionHash.Of(second, q));
            Assert.Equal(h1, MemoryCompactionHash.Of(first, q)); // the first mesh is unchanged by the second computation
            var refiner = new QualityMesh2 { MaxArea = 0.5 };
            var secondRefined = refiner.Refine(second.Mesh);
            var thirdRefined = refiner.Refine(second.Mesh);
            Assert.Equal(hr1, MemoryCompactionHash.Of(secondRefined, q));
            Assert.Equal(hr1, MemoryCompactionHash.Of(thirdRefined, q));
            Assert.Equal(hr1, MemoryCompactionHash.Of(firstRefined, q));
            Assert.Equal(h1, MemoryCompactionHash.Of(first, q));

            Assert.NotSame(first.Mesh.Vertices, second.Mesh.Vertices);
            Assert.NotSame(secondRefined.Mesh.Triangles, thirdRefined.Mesh.Triangles);
        }

        [Fact]
        public void TryLocate_EveryVertex_ReadsOnlyUsedKernelSlots_NotTheSlackOfTheHandedOffV()
        {
            // The kernel's V is handed to the mesh without a copy, so it is longer than 3 * slots (growth slack, not -1 or the
            // infinite vertex). EnsureLeaving must stop at 3 * fullSlots: looping to fullV.Length reads the slack and throws
            // IndexOutOfRangeException (rich input; the slack holds ids outside [0, vertexCount)) or points a vertex at a bogus edge.
            foreach (var input in new[] { MakeRichMultiFeatureInput(), MakePerfParcels(200), MakeDyadicCoastline(64) }) {
                var mesh = new ConstrainedDelaunayMesh2().Compute(input).Mesh;
                Assert.NotNull(mesh);
                var used = new bool[mesh.Vertices.Count];
                for (int t = 0; t < mesh.TriangleCount; ++t) { var tr = mesh.Triangles[t]; used[tr.a] = used[tr.b] = used[tr.c] = true; }
                for (int v = 0; v < mesh.Vertices.Count; ++v) {
                    if (!used[v]) continue; // (a vertex of no triangle: a hole point, a dropped point)
                    Assert.True(mesh.TryLocate(mesh.Vertices[v], out int tid), $"vertex {v} not located");
                    var tri = mesh.Triangles[tid];
                    Assert.True(tri.a == v || tri.b == v || tri.c == v, $"vertex {v} located in triangle {tid} = ({tri.a}, {tri.b}, {tri.c})");
                }
            }
        }

#if NET8_0_OR_GREATER
        [Fact]
        public void MemoryCompaction_ValidateZeroAlloc_AndComputeAllocationsBelowCeiling()
        {
            var coast = MakePerfCoastline(10000);
            var parcels = MakePerfParcels(9941);

            // Validate() must allocate 0 bytes on valid inputs (on master before PR 1, parcels 10k allocated ~2.3 MiB of strings).
            var builder = new ConstrainedDelaunayMesh2.Builder(parcels, true, default);
            long validateBytes = Allocations.Least(3, () => builder.Validate());
            Assert.Equal(0L, validateBytes);

            // Compute() allocation ceilings (on master before PR 1: coastline 10k = 11.6 MiB, parcels 9941 = 17.6 MiB).
            var mesher = new ConstrainedDelaunayMesh2();
            mesher.Compute(coast);
            mesher.Compute(parcels);

            long minCoast = long.MaxValue;
            long minParcels = long.MaxValue;
            for (int i = 0; i < 3; ++i) {
                long b0 = GC.GetAllocatedBytesForCurrentThread();
                var rc = mesher.Compute(coast);
                long d0 = GC.GetAllocatedBytesForCurrentThread() - b0;
                Assert.Equal(Triangulation2Status.Success, rc.Status);
                if (d0 < minCoast) minCoast = d0;

                long b1 = GC.GetAllocatedBytesForCurrentThread();
                var rp = mesher.Compute(parcels);
                long d1 = GC.GetAllocatedBytesForCurrentThread() - b1;
                Assert.Equal(Triangulation2Status.Success, rp.Status);
                if (d1 < minParcels) minParcels = d1;
            }
            Assert.True(minCoast < 5_400_000L, $"coastline 10k allocated {minCoast} B");
            Assert.True(minParcels < 10_290_000L, $"parcels 10k allocated {minParcels} B");
        }
#endif
    }
}
