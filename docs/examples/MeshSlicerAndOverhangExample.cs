using g3;

namespace g3.Examples
{
    /// <summary>
    /// Parallel multi-plane slicing (<see cref="MeshSlicer"/>) and overhang / unsupported local-minimum
    /// analysis (<see cref="OverhangAnalysis"/>) for additive manufacturing preparation.
    /// </summary>
    public static class MeshSlicerAndOverhangExample
    {
        /// <summary>
        /// Slice a hollow box into uniform midpoint layers and check overhang area and unsupported minima on an inverted pyramid.
        /// </summary>
        public static (MeshSlicer Slicer, OverhangAnalysis Overhangs) Run()
        {
            // Build a hollow box [0,4]^3 \ [1,3]^3 (volume 64 - 8 = 56).
            DMesh3 outer = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(2, 2, 2)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            DMesh3 inner = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(1, 1, 1)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);

            var slicer = new MeshSlicer(outer) {
                SliceDirection = Vector3d.AxisZ,
                SliceCount = 8,
                Parallel = true
            };
            slicer.Compute();

            // Build an inverted pyramid whose apex hovers at z = 1 above the build plate z = 0.
            var pyramid = new DMesh3();
            int apex = pyramid.AppendVertex(new Vector3d(0, 0, 1));
            int a = pyramid.AppendVertex(new Vector3d(-3, -3, 3));
            int b = pyramid.AppendVertex(new Vector3d(3, -3, 3));
            int c = pyramid.AppendVertex(new Vector3d(3, 3, 3));
            int d = pyramid.AppendVertex(new Vector3d(-3, 3, 3));
            pyramid.AppendTriangle(a, b, c);
            pyramid.AppendTriangle(a, c, d);
            pyramid.AppendTriangle(apex, b, a);
            pyramid.AppendTriangle(apex, c, b);
            pyramid.AppendTriangle(apex, d, c);
            pyramid.AppendTriangle(apex, a, d);

            var overhangs = new OverhangAnalysis(pyramid) {
                BuildDirection = Vector3d.AxisZ,
                MaxOverhangDegrees = 45.0,
                BuildPlateHeight = 0.0,
                ExcludeBuildPlate = true
            };
            overhangs.Compute();

            return (slicer, overhangs);
        }
    }
}
