using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// MeshProjectionTarget provides an IProjectionTarget interface to a mesh + spatial data structure.
    /// Use to project points to mesh surface.
    /// </summary>
    public class MeshProjectionTarget : IOrientedProjectionTarget
    {
        public DMesh3 Mesh { get; set; }
        public ISpatial Spatial { get; set; }

        public MeshProjectionTarget() { }
        public MeshProjectionTarget(DMesh3 mesh, ISpatial spatial)
        {
            Mesh = mesh;
            Spatial = spatial;
            if ( Spatial == null )
                Spatial = new DMeshAABBTree3(mesh, true);
        }

        public MeshProjectionTarget(DMesh3 mesh)
        {
            Mesh = mesh;
            Spatial = new DMeshAABBTree3(mesh, true);
        }

        public virtual Vector3d Project(Vector3d vPoint, int identifier = -1)
        {
            int tNearestID = Spatial.FindNearestTriangle(vPoint);
            if (tNearestID == DMesh3.InvalidID)     // no triangle (eg a NaN point or target): the point stays
                return vPoint;
            Triangle3d triangle = new Triangle3d();
            Mesh.GetTriVertices(tNearestID, ref triangle.V0, ref triangle.V1, ref triangle.V2);
            Vector3d nearPt, bary;
            DistPoint3Triangle3.DistanceSqr(ref vPoint, ref triangle, out nearPt, out bary);
            return nearPt;
        }

        public virtual Vector3d Project(Vector3d vPoint, out Vector3d vProjectNormal, int identifier = -1)
        {
            int tNearestID = Spatial.FindNearestTriangle(vPoint);
            if (tNearestID == DMesh3.InvalidID) {
                vProjectNormal = Vector3d.Zero;
                return vPoint;
            }
            Triangle3d triangle = new Triangle3d();
            Mesh.GetTriVertices(tNearestID, ref triangle.V0, ref triangle.V1, ref triangle.V2);
            Vector3d nearPt, bary;
            DistPoint3Triangle3.DistanceSqr(ref vPoint, ref triangle, out nearPt, out bary);
            vProjectNormal = triangle.Normal;
            return nearPt;
        }

        /// <summary>
        /// Automatically construct fastest projection target for mesh
        /// </summary>
        public static MeshProjectionTarget Auto(DMesh3 mesh, bool bForceCopy = true)
        {
            if ( bForceCopy )
                return new MeshProjectionTarget(new DMesh3(mesh, false, MeshComponents.None));
            else
                return new MeshProjectionTarget(mesh);
        }


        /// <summary>
        /// Automatically construct fastest projection target for region of mesh
        /// </summary>
        public static MeshProjectionTarget Auto(DMesh3 mesh, IEnumerable<int> triangles, int nExpandRings = 5)
        {
            MeshFaceSelection targetRegion = new MeshFaceSelection(mesh);
            targetRegion.Select(triangles);
            targetRegion.ExpandToOneRingNeighbours(nExpandRings);
            DSubmesh3 submesh = new DSubmesh3(mesh, targetRegion);
            return new MeshProjectionTarget(submesh.SubMesh); 
        }
    }




    /// <summary>
    /// Extension of MeshProjectionTarget that allows the target to have a transformation
    /// relative to it's internal space. Call SetTransform(), or initialize the transforms yourself.
    /// The result is the nearest point in the source space, also under a scale that differs by axis. Under such a scale, a
    /// Spatial that is not a DMeshAABBTree3 is only asked whether there is a triangle, and every triangle of Mesh is looked at.
    /// </summary>
    public class TransformedMeshProjectionTarget : MeshProjectionTarget
    {
        public TransformSequence SourceToTargetXForm;
        public TransformSequence TargetToSourceXForm;

        public TransformedMeshProjectionTarget() { }
        public TransformedMeshProjectionTarget(DMesh3 mesh, ISpatial spatial) : base(mesh, spatial)
        {
        }
        public TransformedMeshProjectionTarget(DMesh3 mesh) : base(mesh)
        {
        }

        public void SetTransform(TransformSequence sourceToTargetX)
        {
            SourceToTargetXForm = sourceToTargetX;
            TargetToSourceXForm = SourceToTargetXForm.MakeInverse();
        }

        public override Vector3d Project(Vector3d vPoint, int identifier = -1)
        {
            if (IsStretched())
                return ProjectStretched(vPoint, out _);
            Vector3d vTargetPt = SourceToTargetXForm.TransformP(vPoint);
            Vector3d vTargetProj = base.Project(vTargetPt, identifier);
            return TargetToSourceXForm.TransformP(vTargetProj);
        }


        public override Vector3d Project(Vector3d vPoint, out Vector3d vProjectNormal, int identifier = -1)
        {
            Vector3d vTargetPt = SourceToTargetXForm.TransformP(vPoint);
            Vector3d vTargetProjNormal;
            if (IsStretched()) {
                Vector3d nearest = ProjectStretched(vPoint, out int tid);
                vTargetProjNormal = (tid == DMesh3.InvalidID) ? Vector3d.Zero : Mesh.GetTriNormal(tid);
                vProjectNormal = TargetToSourceXForm.TransformNormal(vTargetProjNormal).Normalized;
                return nearest;
            }
            Vector3d vTargetProj = base.Project(vTargetPt, out vTargetProjNormal, identifier);
            vProjectNormal = TargetToSourceXForm.TransformNormal(vTargetProjNormal).Normalized;
            return TargetToSourceXForm.TransformP(vTargetProj);
        }

        // True if the transforms change the shape, so that the nearest point of the target space is not the nearest one of the
        // source space: the images of the axes differ in length or are not perpendicular (by more than the rounding of the float
        // rotations). False for a flat or non-finite transform too, which keeps the search in the target space.
        bool IsStretched()
        {
            if (TargetToSourceXForm.HasScale == false)
                return false;
            Vector3d x = TargetToSourceXForm.TransformV(Vector3d.AxisX);
            Vector3d y = TargetToSourceXForm.TransformV(Vector3d.AxisY);
            Vector3d z = TargetToSourceXForm.TransformV(Vector3d.AxisZ);
            double mean = (x.LengthSquared + y.LengthSquared + z.LengthSquared) / 3;
            if (!(mean > 0 && mean <= double.MaxValue))
                return false;
            double tolerance = 1e-6 * mean;
            return Math.Abs(x.LengthSquared - mean) > tolerance || Math.Abs(y.LengthSquared - mean) > tolerance ||
                Math.Abs(z.LengthSquared - mean) > tolerance || Math.Abs(x.Dot(y)) > tolerance ||
                Math.Abs(x.Dot(z)) > tolerance || Math.Abs(y.Dot(z)) > tolerance;
        }

        // the nearest point of the mesh as it lies in the source space; vPoint itself and InvalidID if there is none
        Vector3d ProjectStretched(Vector3d vPoint, out int tNearestID)
        {
            // the nearest triangle of the target space: a first bound
            int nearest = Spatial.FindNearestTriangle(SourceToTargetXForm.TransformP(vPoint));
            tNearestID = nearest;
            if (nearest == DMesh3.InvalidID)
                return vPoint;
            Vector3d result = vPoint;
            double best = double.MaxValue;
            void look_at(int tid)
            {
                Triangle3d triangle = new Triangle3d();
                Mesh.GetTriVertices(tid, ref triangle.V0, ref triangle.V1, ref triangle.V2);
                triangle.V0 = TargetToSourceXForm.TransformP(triangle.V0);
                triangle.V1 = TargetToSourceXForm.TransformP(triangle.V1);
                triangle.V2 = TargetToSourceXForm.TransformP(triangle.V2);
                double d = DistPoint3Triangle3.DistanceSqr(ref vPoint, ref triangle, out Vector3d nearPt, out _);
                if (d < best) {
                    best = d;
                    result = nearPt;
                    nearest = tid;
                }
            }
            look_at(nearest);

            if (Spatial is DMeshAABBTree3 tree) {
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    // the transforms are affine, so the box around the eight transformed corners holds the transformed triangles
                    NextBoxDF = (box, depth) => {
                        AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
                        for (int i = 0; i < 8; ++i)
                            bounds.Contain(TargetToSourceXForm.TransformP(box.Corner(i)));
                        return bounds.DistanceSquared(vPoint) < best;
                    },
                    NextTriangleF = look_at
                });
            } else {
                foreach (int tid in Mesh.TriangleIndices())
                    look_at(tid);
            }
            tNearestID = nearest;
            return result;
        }
    }









    public class PlaneProjectionTarget : IProjectionTarget
    {
        public Vector3d Origin;
        public Vector3d Normal;

        public Vector3d Project(Vector3d vPoint, int identifier = -1)
        {
            Vector3d d = vPoint - Origin;
            return Origin + (d - d.Dot(Normal) * Normal);
        }
    }




    public class CircleProjectionTarget : IProjectionTarget
    {
        public Circle3d Circle;

        public Vector3d Project(Vector3d vPoint, int identifier = -1)
        {
            DistPoint3Circle3 d = new DistPoint3Circle3(vPoint, Circle);
            d.GetSquared();
            return d.CircleClosest;
        }
    }



    public class CylinderProjectionTarget : IProjectionTarget
    {
        public Cylinder3d Cylinder;

        public Vector3d Project(Vector3d vPoint, int identifer = -1)
        {
            DistPoint3Cylinder3 d = new DistPoint3Cylinder3(vPoint, Cylinder);
            d.GetSquared();
            return d.CylinderClosest;
        }
    }




    public class SequentialProjectionTarget : IProjectionTarget
    {
        public IProjectionTarget[] Targets { get; set; }

        public SequentialProjectionTarget() { }
        public SequentialProjectionTarget(params IProjectionTarget[] targets)
        {
            Targets = targets;
        }

        public Vector3d Project(Vector3d vPoint, int identifier = -1)
        {
            Vector3d vCur = vPoint;
            for ( int i = 0; i < Targets.Length; ++i ) {
                vCur = Targets[i].Project(vCur, identifier);
            }
            return vCur;
        }
    }

}
