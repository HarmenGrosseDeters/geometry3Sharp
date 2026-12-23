// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Cases found by the exact review of the straight skeleton (PR 3442). </summary>
    public class StraightSkeletonReviewTests
    {
        static GeneralPolygon2d Poly(params double[] xy)
        {
            var v = new Vector2d[xy.Length / 2];
            for (int i = 0; i < v.Length; ++i) v[i] = new Vector2d(xy[2 * i], xy[2 * i + 1]);
            return new GeneralPolygon2d(new Polygon2d(v));
        }

        /// <summary>
        /// Two spikes that meet tip to tip at an angle leave a reflex corner at the meeting point, at the time of the
        /// meeting. Its split against the two spike edges that also pass through that point is the event just resolved;
        /// taking it again never ends (the default step limit takes minutes).
        /// </summary>
        [Theory]
        [InlineData(6, 12, 5, 8, 2, 4)]
        [InlineData(9, 14, 11, 12, 3, 7)]
        [InlineData(8, 12, 4, 7, 1, 10)]
        [InlineData(10, 7, 4, 5, 1, 2)]
        public void TwoTiltedSpikesMeetingTipToTip_Terminate(double w, double h, double a, double b, double tx, double ty)
        {
            GeneralPolygon2d p = Poly(-w, 0, w, 0, w, a, tx, ty, w, b, w, h, -w, h, -w, b, -tx, ty, -w, a);
            PolygonRoofResult r = PolygonRoofGenerator.GenerateFullRoof(p, 1.0, new StraightSkeleton2dOptions { MaxWorkSteps = 500 });
            Assert.True(r.Ok, r.FailureReason);
            JudgeVerdict(p, r);
        }

        /// <summary>
        /// Diagonal blocks: at one time a ridge ends in a corner that another part of the same event has just made.
        /// The result must not depend on the corner the ring starts with.
        /// </summary>
        [Fact]
        public void DiagonalBlocks_EveryStartCornerSucceeds()
        {
            double[] q = { 0, 0, 1, 1, 0, 2, 1, 3, 0, 4, -1, 5, -2, 4, -3, 5, -4, 4, -5, 3, -4, 2, -3, 1, -2, 0, -1, -1 };
            for (int start = 0; start < 14; ++start) {
                var xy = new double[28];
                for (int i = 0; i < 28; ++i) xy[i] = q[(i + 2 * start) % 28];
                JudgeVerdict(Poly(xy), PolygonRoofGenerator.GenerateFullRoof(Poly(xy)));
            }
        }

        /// <summary> A regular star moved off the origin: rounded corners, two of its spikes still meet at exactly one time. </summary>
        [Fact]
        public void MovedStar26Corners_Terminates()
        {
            var xy = new double[52];
            for (int i = 0; i < 26; ++i) {
                double q = (i & 1) == 0 ? 1.0 : 0.4, t = Math.PI * i / 13;
                xy[2 * i] = q * Math.Cos(t) + 1000.0;
                xy[2 * i + 1] = q * Math.Sin(t) - 1000.0;
            }
            StraightSkeleton2dResult r = StraightSkeleton2d.Compute(Poly(xy), new StraightSkeleton2dOptions { MaxWorkSteps = 5000 });
            Assert.NotEqual(StraightSkeleton2dStatus.BudgetExceeded, r.Status);
        }

        /// <summary> Holes and faces of more than 32 corners go through the constrained triangulation, which throws above 1e70. </summary>
        [Theory]
        [InlineData(230)]
        [InlineData(600)]
        [InlineData(890)]
        [InlineData(-600)]
        [InlineData(-890)]
        public void HoleAtExtremePowerOfTwoScale_SameBits(int k)
        {
            PolygonRoofResult r0 = PolygonRoofGenerator.GenerateFullRoof(SquareWithHole(0));
            PolygonRoofResult rk = PolygonRoofGenerator.GenerateFullRoof(SquareWithHole(k));
            Assert.True(r0.Ok, r0.FailureReason);
            Assert.True(rk.Ok, rk.FailureReason);
            Assert.Equal(r0.Mesh.TriangleCount, rk.Mesh.TriangleCount);
            Assert.Equal(r0.Mesh.VertexCount, rk.Mesh.VertexCount);
            double s = ScaleB(1.0, k);
            foreach (int v in r0.Mesh.VertexIndices()) {
                Vector3d a = r0.Mesh.GetVertex(v), b = rk.Mesh.GetVertex(v);
                Assert.True(a.x * s == b.x && a.y * s == b.y && a.z * s == b.z);
            }
            foreach (int t in r0.Mesh.TriangleIndices())
                Assert.Equal(r0.Mesh.GetTriangle(t), rk.Mesh.GetTriangle(t));
        }

        static double ScaleB(double x, int k)
        {
            double f = k < 0 ? 0.5 : 2.0;
            for (int i = 0; i < Math.Abs(k); ++i) x *= f;
            return x;
        }

        static GeneralPolygon2d SquareWithHole(int k)
        {
            double s = ScaleB(1.0, k);
            GeneralPolygon2d p = Poly(0, 0, 8 * s, 0, 8 * s, 6 * s, 0, 6 * s);
            p.AddHole(new Polygon2d(new[] { new Vector2d(2 * s, 2 * s), new Vector2d(2 * s, 3 * s), new Vector2d(4 * s, 3.5 * s), new Vector2d(3.5 * s, 2 * s) }), false, false);
            return p;
        }

        /// <summary>
        /// A reflex corner born during propagation must get its own split events: without them the wavefront of this
        /// polygon with three holes ends with active vertices.
        /// </summary>
        [Fact]
        public void ReflexCornerBornInAnEvent_StillSplits()
        {
            GeneralPolygon2d p = Poly(1, 2, 9, 4, 9, 7, 9, 8, 7, 8, 1, 9);
            AddHole(p, 2, 6, 4, 7, 3, 6, 2, 5);
            AddHole(p, 7, 4, 6, 4, 5, 4, 5, 5);
            AddHole(p, 8, 6, 6, 5, 7, 6, 6, 7);
            JudgeVerdict(p, PolygonRoofGenerator.GenerateFullRoof(p, 1.0, new StraightSkeleton2dOptions { MaxWorkSteps = 5000 }));
        }

        /// <summary> Four-fold star: the last candidate of a full split cache is an upper bound only by its interval's upper end. </summary>
        [Fact]
        public void FullSplitCache_KeepsCandidatesWithinTheIntervalOfTheLast()
        {
            JudgeVerdict(Poly(StarXy), PolygonRoofGenerator.GenerateFullRoof(Poly(StarXy), 1.0, new StraightSkeleton2dOptions { MaxWorkSteps = 5000 }));
        }

        /// <summary> A split that misses its first edge and has a second candidate at the same time joins the batch of that time. </summary>
        [Fact]
        public void MissedSplit_NextCandidateAtTheSameTimeJoinsTheBatch()
        {
            GeneralPolygon2d p = Poly(100000.3, -300000.9, 100001.3, -299998.9, 99999.3, -299997.9, 99997.3, -299996.9,
                99995.3, -299995.9, 99994.3, -299997.9, 99993.3, -299999.9, 99992.3, -300001.9, 99994.3, -300002.9,
                99996.3, -300003.9, 99997.3, -300001.9, 99999.3, -300002.9);
            JudgeVerdict(p, PolygonRoofGenerator.GenerateFullRoof(p, 1.0, new StraightSkeleton2dOptions { MaxWorkSteps = 5000 }));
        }

        /// <summary> The O(1) split filter never rejects an event whose time interval is the search window. </summary>
        [Fact]
        public void SplitFilter_NeverRejectsAnEventInsideItsWindow()
        {
            var r = new Random(1);
            int events = 0;
            for (int i = 0; i < 40000; ++i) {
                var e = new StraightSkeleton2dKernel.RoofPlane[3];
                for (int k = 0; k < 3; ++k) {
                    Vector2d a, b;
                    do {
                        a = new Vector2d(r.Next(13) - 6, r.Next(13) - 6);
                        b = new Vector2d(r.Next(13) - 6, r.Next(13) - 6);
                    } while (a.x == b.x && a.y == b.y);
                    e[k] = new StraightSkeleton2dKernel.RoofPlane(k, a, b, false);
                }
                if (StraightSkeleton2dKernel.TryCreateEventTriple(e[0], e[1], e[2], 4096, out StraightSkeleton2dKernel.EventTriple t)
                    != StraightSkeleton2dKernel.ExactSignResult.Negative || !(t.TimeInterval.Lo >= 0.0))
                    continue;
                ++events;
                var pre = new StraightSkeleton2dKernel.SplitVertexPrecomp(e[0], e[1]);
                Assert.False(pre.CanCertifyRejectSplit(e[2], t.TimeInterval.Lo, t.TimeInterval.Hi), $"case {i}");
            }
            Assert.True(events > 5000);
        }

        static readonly double[] StarXy = {
            0.5789676351959673, 0.8153505242505148, 0.16752715576064037, 0.7327568717931783, -0.16714794380693787, 0.9859318256761533,
            -0.39967776513475406, 0.6365969408772418, -0.8153505242505149, 0.5789676351959672, -0.7327568717931783, 0.16752715576064056,
            -0.9859318256761532, -0.16714794380693804, -0.6365969408772418, -0.39967776513475395, -0.5789676351959672, -0.8153505242505149,
            -0.16752715576064062, -0.7327568717931783, 0.16714794380693798, -0.9859318256761532, 0.39967776513475395, -0.6365969408772418,
            0.8153505242505149, -0.5789676351959673, 0.7327568717931783, -0.16752715576064, 0.9859318256761533, 0.16714794380693793,
            0.636596940877242, 0.3996777651347539
        };

        static void AddHole(GeneralPolygon2d p, params double[] xy)
        {
            p.AddHole(Poly(xy).Outer, false, false);
        }

        static void JudgeVerdict(GeneralPolygon2d p, PolygonRoofResult r)
        {
            Assert.True(r.Ok, r.FailureReason);
            StraightSkeletonJudge.Verdict v = StraightSkeletonJudge.JudgeRoof(p, r, PolygonRoofMode.FullRoof, 0.0, 1.0);
            Assert.True(v.Passed, v.Summary());
        }
    }
}

