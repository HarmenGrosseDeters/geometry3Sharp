using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3130: the certified distance of a part to its hull, with the early rejection from the hull's side. </summary>
    public class MeshConvexDecompositionCertifyTests
    {
        static DMesh3 HullOf(DMesh3 part)
        {
            var hull = new ConvexHull3(part) { BuildMesh = true, MergeCoplanarFaces = true };
            Assert.True(hull.Compute(), hull.Error);
            return hull.Result;
        }

        // the symmetric distance with the settings of the decomposition, computed directly
        static MeshHausdorffDistance Direct(DMesh3 part, DMesh3 hull, double tau, double diameter)
        {
            var hd = new MeshHausdorffDistance(part, hull) {
                Symmetric = true, CertifiedUpper = true, Tolerance = Math.Max(1e-7 * diameter, 0.02 * Math.Max(tau, 1e-12 * diameter)),
                RelativeTolerance = 1e-4, StopAboveLowerBound = tau, MaxSubdivisions = 500000
            };
            Assert.True(hd.Compute());
            return hd;
        }

        static (double low, double high, bool within) Certify(DMesh3 part, DMesh3 hull, double tau, double diameter)
        {
            Assert.True(MeshConvexDecomposition.VerifyConcavityCertified(part, hull, 1.0, 1.0, 1.0, tau, diameter,
                out double low, out double high, out _, out _, out bool within));
            return (low, high, within);
        }

        [Fact]
        public void Certified_EqualsTheSymmetricDistance_RejectedAndAccepted()
        {
            var shapes = new[] {
                MeshConvexDecompositionTests.BuildLBracket(), MeshConvexDecompositionTests.BuildSlottedToaster(),
                MeshConvexDecompositionTests.BuildTorus(16, 8, 2.0, 0.6),
                // thin ring: all of it is near its hull, the hull's disc over the hole is not near it (the early rejection)
                MeshConvexDecompositionTests.BuildTorus(32, 8, 2.0, 0.1)
            };
            int rejected = 0, accepted = 0;
            foreach (DMesh3 part in shapes) {
                DMesh3 hull = HullOf(part);
                double diameter = part.GetBounds().DiagonalLength;
                foreach (double relative in new[] { 0.01, 0.05, 0.6 }) {
                    double tau = relative * diameter;
                    var expected = Direct(part, hull, tau, diameter);
                    var got = Certify(part, hull, tau, diameter);
                    Assert.Equal(expected.LowerBound, got.low);
                    Assert.Equal(expected.UpperBound, got.high);
                    Assert.Equal(expected.UpperBound <= tau, got.within);
                    if (got.within) accepted++; else rejected++;
                }
            }
            Assert.True(rejected >= 3 && accepted >= 3, $"{rejected} rejected, {accepted} accepted");
        }

        // The hull's side rejects on the dent (0.2), but the wall of the cavity is 1.5 from the hull: the interval must hold that too.
        [Fact]
        public void Certified_CavityFartherThanTheDent_KeepsTheWholeDistance()
        {
            DMesh3 part = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 4, 4, 4);
            int top = part.TriangleIndices().First(t => part.GetTriNormal(t).z > 0.9);
            Assert.Equal(MeshResult.Ok, part.PokeTriangle(top, out DMesh3.PokeTriangleInfo poke));
            part.SetVertex(poke.new_vid, part.GetVertex(poke.new_vid) - new Vector3d(0, 0, 0.2));
            DMesh3 cavity = MeshConvexDecompositionTests.MakeBox(1.5, 1.5, 1.5, 2.5, 2.5, 2.5);
            cavity.ReverseOrientation();
            MeshEditor.Append(part, cavity);
            DMesh3 hull = HullOf(part);
            double diameter = part.GetBounds().DiagonalLength;

            var got = Certify(part, hull, 0.05, diameter);
            var expected = Direct(part, hull, 0.05, diameter);
            Assert.False(got.within);
            Assert.True(got.high >= 1.5, $"upper bound {got.high} below the cavity wall's distance");
            Assert.Equal(expected.LowerBound, got.low);
            Assert.Equal(expected.UpperBound, got.high);
        }
    }
}
