using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Beveling all edges of a box (chamfer and circular-arc fillet) and beveling the transition seam of a boolean union.
    /// </summary>
    public static class EdgeBevelExample
    {
        public sealed class Output
        {
            public MeshEdgeBevelResult ChamferBox;
            public MeshEdgeBevelResult FilletBox;
            public MeshEdgeBevelResult BooleanSeamBevel;
        }

        public static Output Run()
        {
            var bevel = new MeshEdgeBevel();

            // 1. Flat 45-degree chamfer on all 12 sharp edges of a unit cube.
            DMesh3 cube = Box(new Vector3d(0.5, 0.5, 0.5), 0.5);
            int[] cubeEdges = MeshEdgeBevel.FindSharpEdges(cube, minDihedralDeviationDeg: 30.0);
            MeshEdgeBevelResult chamfer = bevel.Compute(cube, cubeEdges, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat
            });

            // 2. Smooth 4-segment rolling-ball circular-arc fillet on the same cube.
            MeshEdgeBevelResult fillet = bevel.Compute(cube, cubeEdges, new MeshEdgeBevelOptions {
                Width = 0.1,
                WidthMode = BevelWidthMode.RollingBallRadius,
                Profile = BevelProfile.CircularArc,
                Segments = 4
            });

            // 3. Boolean union with SourceMap tracking, then bevel its sharp operand-transition seam.
            DMesh3 a = Box(new Vector3d(1.0, 1.0, 1.0), 1.0);
            DMesh3 b = Box(new Vector3d(2.0, 1.0, 1.5), 0.6);
            var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                TrackSources = true
            };
            MeshEdgeBevelResult seamBevel = null;
            if (union.Compute() && union.Result != null && union.Sources != null) {
                int[] seamEdges = union.Sources.FindTransitionEdges(
                    union.Result,
                    TransitionEdgeMode.AnyOperandSetChange,
                    minDihedralDeviationDeg: 10.0);
                seamBevel = bevel.Compute(union.Result, seamEdges, new MeshEdgeBevelOptions {
                    Width = 0.08,
                    Profile = BevelProfile.CircularArc,
                    Segments = 2,
                    ClampOverlap = true
                });
            }

            return new Output {
                ChamferBox = chamfer,
                FilletBox = fillet,
                BooleanSeamBevel = seamBevel
            };
        }

        static DMesh3 Box(Vector3d center, double half)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(center, new Vector3d(half, half, half))
            }.Generate().MakeDMesh();
        }
    }
}
