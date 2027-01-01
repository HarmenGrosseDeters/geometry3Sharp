using System;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Safe-by-default solid and general mesh workflows using <see cref="SolidOps"/> and <see cref="MeshOps"/>.
    /// Inputs are never modified, failures return <see cref="GeometryResult{T}"/> statuses instead of throwing,
    /// and fallback or loss diagnostics are surfaced in <see cref="GeometryResult{T}.Warnings"/>.
    /// </summary>
    public static class SolidOpsFacadeExample
    {
        public static (DMesh3 Result, MeshSummary Summary) RunSolidWorkflow()
        {
            DMesh3 boxA = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            DMesh3 boxB = new GridBox3Generator
            {
                Box = new Box3d(new Vector3d(1, 0, 0), new Vector3d(1, 1, 1)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();

            // Union without mutating boxA or boxB; verify cleanliness automatically.
            GeometryResult<DMesh3> union = SolidOps.Union(boxA, boxB);
            if (!union.IsSuccess || union.Value == null)
                throw new InvalidOperationException(union.Status + ": " + union.Error);

            // Cut away the +X half above x = 1.5, keeping the side opposite +X.
            GeometryResult<DMesh3> cut = SolidOps.PlaneCut(union.Value, new Vector3d(1.5, 0, 0), Vector3d.AxisX);
            if (!cut.IsSuccess || cut.Value == null)
                throw new InvalidOperationException(cut.Status + ": " + cut.Error);

            // Simplify while preventing self-intersections by default.
            var simplifyOptions = new SolidSimplifyFacadeOptions { TargetTriangleCount = 48 };
            GeometryResult<DMesh3> simplified = SolidOps.Simplify(cut.Value, simplifyOptions);
            if (!simplified.IsSuccess || simplified.Value == null)
                throw new InvalidOperationException(simplified.Status + ": " + simplified.Error);

            // Compute scale-safe normals on a fresh copy and inspect summary metrics.
            GeometryResult<DMesh3> withNormals = MeshOps.ComputeNormals(simplified.Value);
            if (!withNormals.IsSuccess || withNormals.Value == null)
                throw new InvalidOperationException(withNormals.Status + ": " + withNormals.Error);

            GeometryResult<MeshSummary> measured = MeshOps.Measure(withNormals.Value);
            if (!measured.IsSuccess || measured.Value == null)
                throw new InvalidOperationException(measured.Status + ": " + measured.Error);

            return (withNormals.Value, measured.Value);
        }

        /// <summary>
        /// The solid of a defective file, for a volume or a boolean. A file that cannot be repaired comes back as a rough shell around its surfaces, which is a success too: ask for it.
        /// </summary>
        public static DMesh3 RepairToSolid(DMesh3 file)
        {
            GeometryResult<DMesh3> repaired = SolidOps.Repair(file);
            if (!repaired.IsSuccess || repaired.Value == null)
                throw new InvalidOperationException(repaired.Status + ": " + repaired.Error);
            // Good enough for a picture, a preview or a rough print, but not the solid of the file.
            if (repaired.IsRoughShell)
                throw new InvalidOperationException("no repair, only a rough shell: " + string.Join(" ", repaired.Warnings));
            return repaired.Value;
        }
    }
}
