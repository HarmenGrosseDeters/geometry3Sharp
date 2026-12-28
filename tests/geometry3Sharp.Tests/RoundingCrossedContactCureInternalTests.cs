using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3379: the settings of MeshRoundingRepair with which ExactMeshBoolean cures crossed contact edges (RoundingCrossedContactCureTests has the results)
    /// </summary>
    public class RoundingCrossedContactCureInternalTests
    {
        static ExactMeshBoolean Run(int seed, int step, Action<ExactMeshBoolean> set) { return RoundingCrossedContactCureTests.Run(seed, step, set); }

        /// <summary> no work left for the search: the edges are still counted, and the result is not clean </summary>
        [Fact]
        public void AtItsWorkLimit_WhatIsLeftIsReported()
        {
            ExactMeshBoolean x = Run(20612, 2, y => y.RoundingConflictSearch = false), exact = Run(20612, 2, y => y.SafeRounding = false);
            foreach ((long limit, bool cured) in new[] { (0L, false), (100L, false), (2000000L, true) }) {
                MeshRoundingRepair r = Repair(x, new DMesh3(exact.Result));
                r.CrossedContactMaxPairTests = limit;
                Assert.Equal(cured, r.Apply());
                Assert.Equal(cured ? 0 : 2, r.RemainingCrossedContacts);
                Assert.Equal(cured ? 0 : 2, ContactEdgeOrder.WrongEdges(r.Mesh));
                Assert.InRange(r.OpenEdgePairTests, 0, limit + 1000);
            }
        }

        // the repair of the exact result m with the settings of the one in x, and the cure
        static MeshRoundingRepair Repair(ExactMeshBoolean x, DMesh3 m)
        {
            MeshRoundingRepair r = ExactMeshBoolean.retry_repair(m, x.Rounding, 0, false);
            r.CureCrossedContacts = true;
            return r;
        }

        /// <summary> rounded without an edit these results are not crossed: an edit does it, in each of the edit orders, and none does with RefuseCrossingEdits </summary>
        [Fact]
        public void ARepairThatRefusesCrossingEdits_CrossesNothing()
        {
            ExactMeshBoolean x = Run(1186334, 4, y => y.RoundingConflictSearch = false), exact = Run(1186334, 4, y => y.SafeRounding = false);
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(exact.Result));
            for (int order = 0; order < 4; ++order)
                foreach (bool refuse in new[] { false, true }) {
                    MeshRoundingRepair r = ExactMeshBoolean.retry_repair(new DMesh3(exact.Result), x.Rounding, order, false);
                    r.RefuseCrossingEdits = refuse;
                    Assert.Equal(refuse, r.Apply());
                    Assert.Equal(refuse, r.InitialCrossedContacts == 0);
                    Assert.Equal(refuse, ContactEdgeOrder.WrongEdges(r.Mesh) == 0);
                }
        }

        /// <summary> what counts as crossed for the refused edits: only an edge of two or more closed sheets, none of its triangles without area </summary>
        [Fact]
        public void ACrossedEdge_NeedsTwoClosedSheets()
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.AxisZ;
            // (a triangle at the angle t around a b, in quarters of a turn; forward: it runs from a to b)
            Triangle3d at(double t, bool forward)
            {
                var far = new Vector3d(t < 1 ? 1 - t : t < 2 ? 1 - t : t < 3 ? t - 3 : t - 3, t < 1 ? t : t < 2 ? 2 - t : t < 3 ? 2 - t : t - 4, 0.5);
                return forward ? new Triangle3d(a, b, far) : new Triangle3d(b, a, far);
            }
            bool crossed(params Triangle3d[] t) => MeshRoundingRepair.is_crossed(a, b, t.Take(2).ToList(), t.Skip(2).ToList());
            for (int turn = 0; turn < 4; ++turn) {
                Triangle3d[] T(params bool[] forward) => forward.Select((f, i) => at((i + 0.25 + turn) % 4, f)).ToArray();
                Assert.False(crossed(T(true, false, true, false)));
                Assert.True(crossed(T(true, true, false, false)));
                Assert.True(crossed(T(true, false, false, true)));
                Assert.False(crossed(T(true, true, false)));                                  // the rim of an open sheet
                Assert.False(crossed(T(true, false)));
                Triangle3d[] flat = T(true, true, false, false);
                flat[turn] = turn < 2 ? new Triangle3d(a, b, 0.5 * b) : new Triangle3d(b, a, 0.5 * b);
                Assert.False(crossed(flat));
                // (two sheets on each other cross nowhere)
                Assert.False(crossed(at(turn + 0.5, true), at(turn + 0.5, false), at((turn + 2.5) % 4, true), at((turn + 2.5) % 4, false)));
            }
        }

        /// <summary> a point at an open edge stays where it is, as in every repair without RoundingLeftoverCure, also with the longer walk </summary>
        [Theory]
        [InlineData(20612, 2, false)]
        [InlineData(1007356, 7, true)]
        public void PointsAtOpenEdges_Stay(int seed, int step, bool walk)
        {
            ExactMeshBoolean x = Run(seed, step, y => y.RoundingConflictSearch = false), exact = Run(seed, step, y => y.SafeRounding = false);
            Func<int, int> ids = x.Rounding.PointIdF;
            MeshRoundingRepair free = Repair(x, new DMesh3(exact.Result));
            free.CrossedContactWalk = free.CureCrossedBesideDegenerate = walk;
            Assert.True(free.Apply());
            int moved = 0;
            foreach (int v in exact.Result.VertexIndices().Where(v => free.Mesh.IsVertex(v) && free.Mesh.GetVertex(v) != exact.Result.GetVertex(v))) {
                // (a loose triangle that has this point as a corner and leaves the solid there)
                var with = new DMesh3(exact.Result);
                Vector3d p = with.GetVertex(v), away = (p - with.CachedBounds.Center).Normalized;
                int c = with.AppendVertex(p);
                with.AppendTriangle(c, with.AppendVertex(p + 3 * away), with.AppendVertex(p + 3 * away + away.UnitCross(Vector3d.AxisZ)));
                Vector3d place(bool withWalk)
                {
                    MeshRoundingRepair r = Repair(x, new DMesh3(with));
                    r.CrossedContactWalk = r.CureCrossedBesideDegenerate = withWalk;
                    r.CureCrossedContacts = withWalk || walk == false;
                    r.PointIdF = w => w == c ? ids(v) : w > c ? -1 : ids(w);
                    r.Apply();
                    return r.Mesh.GetVertex(c);
                }
                // (an older stage of the repair can move a copy of the point that no longer is at the open edge; the walk adds none)
                if (walk && place(false) != p)
                    continue;
                ++moved;
                Assert.Equal(p, place(walk));
            }
            Assert.True(moved > 0);
        }
    }
}
