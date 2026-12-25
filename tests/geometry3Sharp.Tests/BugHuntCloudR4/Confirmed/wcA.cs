using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests;
using Xunit;

namespace BugHuntCloudR4.Confirmed.wcA
{
    // (DualContouring.GenerateFinished is a mutable static: tests that set it run in this non-parallel collection)
    [Collection("DualContouringDiagnostics")]
    public class WindingContouringHuntTests
    {
        static int V(DMesh3 m, double x, double y, double z) { return m.AppendVertex(new Vector3d(x, y, z)); }

        // the tetrahedron a, b, c, d without its face (a, b, c): one hole with 3 corners, filled by exactly one triangle
        static void AppendOpenTet(DMesh3 m, int a, int b, int c, int d)
        {
            m.AppendTriangle(a, d, b);
            m.AppendTriangle(b, d, c);
            m.AppendTriangle(c, d, a);
        }

        static DMesh3 Cube(Vector3d min, double size)
        {
            double h = 0.5 * size;
            return new TrivialBox3Generator() { Box = new Box3d(min + h * Vector3d.One, h * Vector3d.One) }.Generate().MakeDMesh();
        }

        // a box |x|, |y| <= 1 from z = -3 up to a saddle-shaped open top: heights 1 at (1,1), (-1,-1) and -1 at (-1,1), (1,-1); mapped by f.
        // Returns the ids of the 4 top corners
        static int[] AppendSaddleBody(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            double[] x = { 1, -1, -1, 1 }, y = { 1, 1, -1, -1 }, h = { 1, -1, 1, -1 };
            int[] b = new int[4], t = new int[4];
            for (int i = 0; i < 4; ++i) {
                b[i] = m.AppendVertex(f(new Vector3d(x[i], y[i], -3)));
                t[i] = m.AppendVertex(f(new Vector3d(x[i], y[i], h[i])));
            }
            m.AppendTriangle(b[0], b[2], b[1]);
            m.AppendTriangle(b[0], b[3], b[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(b[i], b[j], t[j]);
                m.AppendTriangle(b[i], t[j], t[i]);
            }
            return t;
        }

        // S2. Promises (MeshWindingNumberSolidify): UsedCellSize "finest cell size used (CellSize unless refined)", RefinedCells / RefineFactor
        // "number of cells (of CellSize) refined, and the refinement factor".
        // The hook reports cells around left-out polygons (as SolidifyKeepLocalAfterGrowTests does; natural cases are rare). They cover the
        // surface, more than MaxLocalFraction = 0.5 of it, so the non-manifold round is given up and nothing is refined.
        [Fact]
        public void WindingContouring_ContourRefined_ReportsRefinementThatWasGivenUp()
        {
            DMesh3 cube = Cube(Vector3d.Zero, 1);
            const double cell = 0.3;
            Func<MeshWindingNumberSolidify> make = () => new MeshWindingNumberSolidify(cube) {
                Adaptive = true, CellSize = cell, CleanupResult = false, ReduceTolerance = 0
            };
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            try {
                DualContouring.GenerateFinished = null;
                MeshWindingNumberSolidify plain = make();
                Assert.True(plain.Compute());
                Assert.Equal(1, plain.RefineFactor);
                bool injected = false;
                DualContouring.GenerateFinished = dc => {
                    if (injected || dc.CandidateCells == null) return;
                    injected = true;
                    foreach (Vector3i c in dc.CandidateCells.ToList()) dc.NonManifoldCells.Add(c);
                };
                MeshWindingNumberSolidify s = make();
                Assert.True(s.Compute());
                Assert.True(injected && s.NonManifoldRefinements == 0, "precondition: the round was given up");
                // the contour is the unrefined one, triangle by triangle
                Assert.Equal("", Invariance.Difference(plain.Result, s.Result));
                Assert.True(Math.Abs(s.UsedCellSize - cell) < 1e-12 && s.RefineFactor == 1 && s.RefinedCells == 0,
                    "expected UsedCellSize 0.3, RefineFactor 1, RefinedCells 0; actual " + s.UsedCellSize + ", " + s.RefineFactor + ", " + s.RefinedCells);
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }

    }
}
