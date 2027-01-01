// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for MeshOffset cancellation status and RefineRejectReason during
    /// RefineUncertified (#3930 Wave B: F06).
    /// </summary>
    public class MeshOffsetCancelFaultTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeTiltedBox()
        {
            DMesh3 tilted = MakeBox(-1, -1, -1, 1, 1, 1, 2);
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 0.7, 0.3).Normalized, 33.0);
            foreach (int vid in tilted.VertexIndices())
                tilted.SetVertex(vid, rot * tilted.GetVertex(vid));
            return tilted;
        }

        [Fact]
        public void MeshOffset_CancelDuringLocalRefine_ReturnsCancelledWithoutFalseTopologyReason()
        {
            DMesh3 tilted = MakeTiltedBox();
            double d = 0.25;

            int localBaselinePolls = 0;
            var localBase = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { localBaselinePolls++; return false; }
            };
            Assert.True(localBase.Compute());
            Assert.True(localBase.RefineRounds >= 1 && localBase.LocalRounds >= 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(localBase.Result, checkSelfIntersections: true));

            // Determinism check: parallel run matches serial run on uncancelled RefineUncertified.
            var localPar = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = true,
                BandTolerance = 0.02 * d,
            };
            Assert.True(localPar.Compute());
            Assert.Equal("", Invariance.Difference(localBase.Result, localPar.Result));

            // Cancel inside refine_local with CheckMissingSurface = false and default CheckMissingSurface = true.
            foreach (bool checkMissing in new[] { false, true }) {
                int cut = localBaselinePolls - 10;
                int p = 0;
                bool fired = false;
                var off = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                    RefineMissingSurface = false,
                    CheckMissingSurface = checkMissing,
                    RefineUncertified = true,
                    UseParallel = false,
                    BandTolerance = 0.02 * d,
                    CancelF = () => { if (p++ >= cut) { fired = true; return true; } return false; }
                };
                Assert.False(off.Compute());
                Assert.True(fired);
                Assert.Equal(MeshOffset.Status.Cancelled, off.ResultStatus);
                Assert.Equal("", off.RefineRejectReason);
            }

            // Reuse after cancel must succeed cleanly.
            int pReuse = 0;
            var offReuse = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => pReuse++ >= localBaselinePolls - 10
            };
            Assert.False(offReuse.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, offReuse.ResultStatus);
            offReuse.CancelF = () => false;
            Assert.True(offReuse.Compute());
            Assert.Equal(MeshOffset.Status.Success, offReuse.ResultStatus);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(offReuse.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void MeshOffset_CancelAtRefineEntryAndWholeGrid_ReturnsCancelledWithoutFalseReason()
        {
            DMesh3 tilted = MakeTiltedBox();
            double d = 0.25;

            // Cancel flipping true right at the entry guard of the RefineUncertified block (CheckMissingSurface = false).
            int bandPolls = 0;
            var bandOnly = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = false,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { bandPolls++; return false; }
            };
            Assert.True(bandOnly.Compute());
            int pEntry = 0;
            var offEntry = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => ++pEntry > bandPolls
            };
            Assert.False(offEntry.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, offEntry.ResultStatus);
            Assert.Equal("", offEntry.RefineRejectReason);

            // Whole-grid refinement path (ExtraCertifyDepth = 1 -> dc.Generate() + band_deviation).
            int wholePolls = 0;
            var wholeBase = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                ExtraCertifyDepth = 1,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { wholePolls++; return false; }
            };
            Assert.True(wholeBase.Compute());
            Assert.True(wholeBase.RefineRounds >= 1);

            foreach (int cut in new[] { bandPolls + 3, wholePolls - 5 }) {
                int pw = 0;
                bool fw = false;
                var offW = new MeshOffset(tilted, d) { FallbackToFinerCell = false,
                    RefineMissingSurface = false,
                    CheckMissingSurface = false,
                    RefineUncertified = true,
                    ExtraCertifyDepth = 1,
                    UseParallel = false,
                    BandTolerance = 0.02 * d,
                    CancelF = () => { if (pw++ >= cut) { fw = true; return true; } return false; }
                };
                Assert.False(offW.Compute());
                Assert.True(fw);
                Assert.Equal(MeshOffset.Status.Cancelled, offW.ResultStatus);
                Assert.Equal("", offW.RefineRejectReason);
            }
        }
    }
}
