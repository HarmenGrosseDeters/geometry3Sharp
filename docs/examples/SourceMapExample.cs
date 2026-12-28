using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Asking which input triangles the result triangles of a boolean, a plane cut and a hole fill come from (experimental).
    /// </summary>
    public static class SourceMapExample
    {
        public sealed class Output
        {
            public DMesh3 Result;
            public SourceMap Sources;
            /// <summary> per input mesh, the ids of its triangles that are still part of the result </summary>
            public HashSet<int>[] Used;
            /// <summary> the union cut by a plane, and its map over the two boxes </summary>
            public DMesh3 Cut;
            public SourceMap CutSources;
            /// <summary> a box with a hole that was filled, and its map over the box </summary>
            public DMesh3 Filled;
            public SourceMap FilledSources;
        }

        /// <summary> the union of two overlapping boxes. Returns null if Compute() fails. </summary>
        public static Output Run()
        {
            var inputs = new[] { Box(new Vector3d(1, 1, 1), 1), Box(new Vector3d(2, 2, 2), 1) };
            var boolean = new ExactMeshBoolean(inputs, ExactMeshBoolean.Operations.Union) {
                TrackSources = true         // boolean.Sources; the result is the same mesh either way
            };
            if (!boolean.Compute())
                return null;

            SourceMap map = boolean.Sources;
            var used = new[] { new HashSet<int>(), new HashSet<int>() };
            foreach (int tid in boolean.Result.TriangleIndices()) {
                // On: the triangle lies on the listed input triangles, within map.Tolerance. A merged flat triangle lists several.
                // Carried or Unknown (only where the rounding was repaired) claim no such thing
                if (map.Kind(tid) != SourceKind.On)
                    continue;
                for (int i = 0; i < map.SourceCount(tid); ++i) {
                    TriangleProvenance source = map.Source(tid, i);
                    used[source.MeshIndex].Add(source.SourceTriangle);
                }
            }
            var output = new Output { Result = boolean.Result, Sources = map, Used = used };

            // the plane cut fills KeptSources over the mesh it got; Compose chains them back to the two boxes
            var cut = new gs.SolidPlaneCut(boolean.Result, new Vector3d(1.5, 1.5, 1.5), Vector3d.AxisZ) { TrackSources = true };
            if (!cut.Compute())
                return null;
            output.Cut = cut.Kept;
            output.CutSources = cut.KeptSources.Compose(map);

            // any other operation: a tracker before it, then Trace with the ids of the triangles it made
            DMesh3 box = Box(Vector3d.Zero, 1);
            box.RemoveTriangle(0);
            var tracker = new SourceTracker(box);
            var filler = new SimpleHoleFiller(box, new MeshBoundaryLoops(box).Loops[0]);
            if (!filler.Fill())
                return null;
            output.Filled = box;
            output.FilledSources = tracker.Trace(box, filler.NewTriangles);
            return output;
        }

        static DMesh3 Box(Vector3d center, double half)
        {
            return new TrivialBox3Generator() { Box = new Box3d(center, new Vector3d(half, half, half)) }.Generate().MakeDMesh();
        }
    }
}
