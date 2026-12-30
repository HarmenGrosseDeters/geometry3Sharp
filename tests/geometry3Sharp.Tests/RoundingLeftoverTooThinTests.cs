using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshBoolean.RoundingLeftoverCure where every part of the result is thinner than the rounding (#4715): the parts are kept, as nothing else would be left, and no move of
    /// points makes the result clean. The cure leaves it alone; it took a thin triangle out there, and could turn a hollow inside out
    /// </summary>
    public class RoundingLeftoverTooThinTests
    {
        static ExactMeshBoolean Computed(ExactMeshBoolean op) { Assert.True(op.Compute(), op.Error); return op; }

        // a tetrahedron less a smaller one inside it, both stretched by 2^e along one axis
        static ExactMeshBoolean Hollow(int axis, int e, bool? cure, Similarity frame = null)
        {
            var (a, b) = ExactBooleanMetamorphicTests.TetFamilies["nested"];
            DMesh3 Part(DMesh3 m) { m = MetamorphicRelations.Stretch(m, axis, e); return frame == null ? m : Invariance.Transformed(m, frame); }
            return new ExactMeshBoolean(Part(a.Mesh(Vector3d.Zero)), Part(b.Mesh(Vector3d.Zero)), Ops.Difference) { RoundingLeftoverCure = cure };
        }

        static void SameAsWithoutTheCure(ExactMeshBoolean off, ExactMeshBoolean on)
        {
            Assert.True(off.Rounding.KeptWhenEmptied > 0 && off.Rounding.RemainingDegenerate > 0, off.Rounding.NotCleanReason);
            Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
            Assert.Equal(off.Rounding.NotCleanReason, on.Rounding.NotCleanReason);
            Assert.False(on.RoundingClean);
            Assert.Equal(0, on.Counts["rounding_leftover_pair_tests"]);
        }

        /// <summary> the hollow stays a hollow (the cure turned it inside out in the rows of axis 1 and 2 and at 2^41), and the result is the one without the cure </summary>
        [Theory]
        [InlineData(0, 23)]
        [InlineData(0, 41)]
        [InlineData(1, 23)]
        [InlineData(1, 34)]
        [InlineData(2, 23)]
        [InlineData(2, 30)]
        public void AHollowInATooThinSolid_IsLeftAlone(int axis, int e)
        {
            ExactMeshBoolean on = Computed(Hollow(axis, e, null));
            Assert.Equal(1, MetamorphicRelationTests.NegativeParts(on.Result));
            Assert.True(on.Result.IsClosed());
            SameAsWithoutTheCure(Computed(Hollow(axis, e, false)), on);
        }

        /// <summary> the same in the frames that only scale or shift by a power of two, bit for bit, and on one instance twice </summary>
        [Fact]
        public void InEveryFrame_AndTwiceOnOneInstance()
        {
            DMesh3 reference = Computed(Hollow(1, 23, null)).Result;
            foreach (Similarity frame in Similarity.All()) {
                ExactMeshBoolean off = Computed(Hollow(1, 23, false, frame)), on = Computed(Hollow(1, 23, null, frame));
                if (on.Rounding.KeptWhenEmptied > 0)
                    Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
                if (frame == Similarity.Pow2Small || frame == Similarity.Pow2Large) {
                    SameAsWithoutTheCure(off, on);
                    Assert.Equal("", BooleanFuzzCheck.SameBits(reference, on.Result, frame.Scale));
                }
            }
            ExactMeshBoolean twice = Computed(Hollow(1, 23, null));
            var first = new DMesh3(twice.Result);
            Assert.Equal("", BooleanFuzzCheck.SameBits(first, Computed(twice).Result, 1));
        }

        /// <summary> the repair of its own that follows the other steps (the solid touches itself, or the caller asks for retries) does not run there either </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        public void NoRepairOfItsOwnAfterTheOtherSteps(int retries)
        {
            ExactMeshBoolean Scene(bool? cure)
            {
                var solids = BooleanManySolidsCases.Make("hollow", 53, out _).Select(s => {
                    var flat = new DMesh3(s);
                    MeshTransforms.Scale(flat, new Vector3d(1, 1, Math.Pow(2, -33)), Vector3d.Zero);
                    return flat;
                }).ToList();
                return Computed(new ExactMeshBoolean(solids, w => w.Count(x => x > 0) % 2 == 1) { RoundingLeftoverCure = cure, RoundingRetryOrders = retries });
            }
            ExactMeshBoolean on = Scene(null);
            SameAsWithoutTheCure(Scene(false), on);
            Assert.False(on.Counts.ContainsKey("rounding_leftover_cure"));
        }

        // solids of a made scene, stretched and turned about z, then x (cosines and sines as numbers: the same bits with every math library)
        static List<DMesh3> Scene(string family, int seed, Vector3d stretch, double cosZ = 1, double sinZ = 0, double cosX = 1, double sinX = 0)
        {
            return BooleanManySolidsCases.Make(family, seed, out _).Select(s => {
                var m = new DMesh3(s);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = stretch * m.GetVertex(v), q = new Vector3d(cosZ * p.x - sinZ * p.y, sinZ * p.x + cosZ * p.y, p.z);
                    m.SetVertex(v, new Vector3d(q.x, cosX * q.y - sinX * q.z, sinX * q.y + cosX * q.z));
                }
                return m;
            }).ToList();
        }

        static ExactMeshBoolean Union(List<DMesh3> solids, bool? cure, bool? search = null)
        {
            return Computed(new ExactMeshBoolean(solids, w => w.Any(x => x > 0)) { RoundingLeftoverCure = cure, RoundingConflictSearch = search });
        }

        /// <summary> one kept part is enough </summary>
        [Fact]
        public void ASingleKeptPart_IsLeftAlone()
        {
            List<DMesh3> solids = Scene("near", 3699, new Vector3d(1, Math.Pow(2, -17), 1));
            ExactMeshBoolean off = Union(solids, false), on = Union(solids, null);
            Assert.Equal(1, on.Rounding.KeptWhenEmptied);
            Assert.Equal(1, on.Rounding.RemainingFalseContacts);
            Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
            Assert.Equal(off.Rounding.NotCleanReason, on.Rounding.NotCleanReason);
        }

        /// <summary> its last steps, for sheets crossed in an edge, don't run there either, also where no other step has them (RoundingConflictSearch = false) </summary>
        [Fact]
        public void CrossedSheetsOfATooThinPart_AreLeftAlone()
        {
            List<DMesh3> solids = Scene("touch", 4179, new Vector3d(Math.Pow(2, -19), 1, 1), 0.975429731414021, 0.22031077838719287, -0.8778838513036703, 0.4788736196745811);
            ExactMeshBoolean off = Union(solids, false, false), on = Union(solids, true, false);
            Assert.True(on.Rounding.KeptWhenEmptied > 0);
            Assert.Equal(3, on.Rounding.crossed_left());
            Assert.Equal("", BooleanFuzzCheck.SameBits(off.Result, on.Result, 1));
        }

        /// <summary>
        /// SolidBooleanPipeline accepts a result with too thin parts only if no other defect is left. The cure took the last one out, so this call succeeded with a volume 77
        /// times the exact one; it is refused, as without the cure
        /// </summary>
        [Fact]
        public void ThePipeline_RefusesATooThinResultWithADefect()
        {
            List<DMesh3> solids = Scene("near", 3837, new Vector3d(Math.Pow(2, -42), 1, 1), -0.8374889468367924, 0.5464542651733998, 0.9641870782480182, 0.26522307241179066);
            foreach (bool? cure in new bool?[] { null, false }) {
                var pipeline = new SolidBooleanPipeline(solids[0], solids[1], Ops.Difference) { ConfigureBoolean = b => b.RoundingLeftoverCure = cure };
                Assert.False(pipeline.Compute());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.BooleanFailed, pipeline.Status);
                Assert.Contains("RoundingNotClean", pipeline.Error);
                Assert.Equal(0, pipeline.Report.ThinComponentsKept);
            }
        }
    }
}
