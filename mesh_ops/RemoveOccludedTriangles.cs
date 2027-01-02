// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
	/// <summary>
	/// Remove "occluded" triangles, ie triangles on the "inside" of the mesh. 
    /// This is a fuzzy definition, current implementation is basically computing
    /// something akin to ambient occlusion, and if face is fully occluded, then
    /// we classify it as inside and remove it.
    ///
    /// Each triangle (centroid) or vertex (PerVertex) is tested at a point nudged out along its normal by
    /// NormalOffset, with the test chosen by InsideMode. So the directions of the triangles have to be right: a part
    /// that is inside out loses its outer faces (MeshAutoRepair asks a copy with every part turned the right way). Triangles classified inside are removed from the
    /// mesh in place (vertices left unused are removed too); their ids are in RemovedT. Used by
    /// MeshAutoRepair.RemoveMode.
	/// </summary>
	public class RemoveOccludedTriangles
	{
		public DMesh3 Mesh;
        /// <summary> optional prebuilt AABB tree of Mesh (not used in RayParity mode if the mesh has holes) </summary>
        public DMeshAABBTree3 Spatial;

        /// <summary> ids of the removed triangles (unordered). Empty if nothing was removed. Not meaningful if Apply() returned false </summary>
        public List<int> RemovedT = null;

        /// <summary> true if removing some of the triangles failed </summary>
        public bool RemoveFailed = false;

        /// <summary>
        /// RayParity: holes of the last Apply() that could not be filled in the copy the inside test runs on. Not 0: what
        /// counts as inside near them may be wrong
        /// </summary>
        public int UnfilledHoles { get; private set; }

        /// <summary> (tests) every hole fill counts as failed </summary>
        internal bool FailHoleFills;

        /// <summary>
        /// if true, then we discard tris if any vertex is occluded.
        /// Otherwise we discard based on tri centroids
        /// </summary>
        public bool PerVertex = false;

        /// <summary>
        /// with PerVertex: a corner that is inside counts for a triangle only if the point in front of the triangle itself beside this corner is inside too. In front of a corner, along the mean
        /// normal of its triangles, there can be another body that only touches this one along an edge. And a triangle goes if it is inside beside all three corners, whatever its corners are
        /// </summary>
        internal bool AskEachCorner = false;

        /// <summary>
        /// we nudge points out along the normal by this amount to try to counteract numerical issues. A finite
        /// value is an absolute distance. NaN (default): relative to the mesh, MathUtil.ZeroTolerance times the
        /// diagonal of the bounds of its triangles (the 1.0.324 value 1e-8 for a mesh of diagonal 1), at least 16
        /// rounding units of the largest coordinate; see EffectiveNormalOffset
        /// </summary>
        public double NormalOffset = double.NaN;

        /// <summary> the normal offset the last Apply() used (model units) </summary>
        public double EffectiveNormalOffset { get; private set; }

        /// <summary> a point is inside if its winding number is above this (winding number modes) </summary>
        public double WindingIsoValue = 0.5;

        /// <summary>
        /// Inside test. RayParity: ray-crossing parity against the mesh (holes are filled with a fan in a copy
        /// first). AnalyticWindingNumber / FastWindingNumber: exact or fast generalized winding number above
        /// WindingIsoValue (robust for open meshes and soups). SimpleOcclusionTest: occluded if rays along all six
        /// axis directions hit the mesh.
        /// </summary>
        public enum CalculationMode
        {
            RayParity = 0,
            AnalyticWindingNumber = 1,
            FastWindingNumber = 2,
            SimpleOcclusionTest = 3
        }
        /// <summary> inside test, see CalculationMode; default RayParity </summary>
        public CalculationMode InsideMode = CalculationMode.RayParity;


        /// <summary>
        /// Set this to be able to cancel the running computation
        /// </summary>
        public ProgressCancel Progress = null;

        /// <summary>
        /// if this returns true, abort computation. 
        /// </summary>
        protected virtual bool Cancelled() {
            return (Progress == null) ? false : Progress.Cancelled();
        }



        public RemoveOccludedTriangles(DMesh3 mesh)
		{
			Mesh = mesh;
		}

        public RemoveOccludedTriangles(DMesh3 mesh, DMeshAABBTree3 spatial)
        {
            Mesh = mesh;
            Spatial = spatial;
        }


        /// <summary>
        /// Classify and remove the inside triangles.
        /// </summary>
        /// <returns>false if cancelled (nothing is removed then), true otherwise</returns>
        public virtual bool Apply()
        {
            EffectiveNormalOffset = double.IsNaN(NormalOffset)
                ? MeshScaleTolerance.Relative(Mesh, MathUtil.ZeroTolerance) : NormalOffset;
            DMesh3 testAgainstMesh = Mesh;
            UnfilledHoles = 0;
            RemoveFailed = false;
            if (InsideMode == CalculationMode.RayParity) {
                MeshBoundaryLoops loops = new MeshBoundaryLoops(testAgainstMesh);
                if (loops.Count > 0) {
                    testAgainstMesh = new DMesh3(Mesh);
                    foreach (var loop in loops) {
                        if (Cancelled())
                            return false;
                        SimpleHoleFiller filler = new SimpleHoleFiller(testAgainstMesh, loop);
                        if (FailHoleFills || !filler.Fill())
                            UnfilledHoles++;
                    }
                }
            }

            // a given tree only if it is of this mesh as it is now (Mesh reassigned, or triangles removed by an earlier call)
            DMeshAABBTree3 spatial = (Spatial != null && testAgainstMesh == Mesh && Spatial.Mesh == Mesh && Spatial.IsValid) ?
                Spatial : new DMeshAABBTree3(testAgainstMesh, true);
            if (InsideMode == CalculationMode.AnalyticWindingNumber)
                spatial.WindingNumber(Vector3d.Zero);
            else if (InsideMode == CalculationMode.FastWindingNumber )
                spatial.FastWindingNumber(Vector3d.Zero);

            if (Cancelled())
                return false;

            // ray directions
            List<Vector3d> ray_dirs = null; int NR = 0;
            if (InsideMode == CalculationMode.SimpleOcclusionTest) {
                ray_dirs = new List<Vector3d>();
                ray_dirs.Add(Vector3d.AxisX); ray_dirs.Add(-Vector3d.AxisX);
                ray_dirs.Add(Vector3d.AxisY); ray_dirs.Add(-Vector3d.AxisY);
                ray_dirs.Add(Vector3d.AxisZ); ray_dirs.Add(-Vector3d.AxisZ);
                NR = ray_dirs.Count;
            }

            Func<Vector3d, bool> isOccludedF = (pt) => {
                // a test point of a non-finite vertex is not occluded (its rays threw deep inside the tree query,
                // eg MeshAutoRepair on a mesh with an infinite vertex, docs/ROBUSTNESS_SWEEP.md R11)
                if (pt.IsFinite == false)
                    return false;

                if (InsideMode == CalculationMode.RayParity) {
                    return spatial.IsInside(pt);
                } else if (InsideMode == CalculationMode.AnalyticWindingNumber) {
                    return spatial.WindingNumber(pt) > WindingIsoValue;
                } else if (InsideMode == CalculationMode.FastWindingNumber) {
                    return spatial.FastWindingNumber(pt) > WindingIsoValue;
                } else {
                    for (int k = 0; k < NR; ++k) {
                        int hit_tid = spatial.FindNearestHitTriangle(new Ray3d(pt, ray_dirs[k]));
                        if (hit_tid == DMesh3.InvalidID)
                            return false;
                    }
                    return true;
                }
            };

            bool cancel = false;

            // bool[] rather than BitArray, which loses updates when written from the parallel loop below
            bool[] vertices = null;
            if ( PerVertex ) {
                vertices = new bool[Mesh.MaxVertexID];

                // (not the normals stored in the mesh: a reader gives a vertex without one the default (0, 1, 0), which can point inwards)
                MeshNormals normals = new MeshNormals(Mesh);
                normals.Compute();

                gParallel.ForEach(Mesh.VertexIndices(), (vid) => {
                    if (cancel) return;
                    if (vid % 10 == 0) cancel = Cancelled();

                    Vector3d c = Mesh.GetVertex(vid);
                    Vector3d n = normals[vid];
                    c += n * EffectiveNormalOffset;
                    vertices[vid] = isOccludedF(c);
                });
            }
            if (Cancelled())
                return false;

            bool insideBeside(int tid, int vid, double iso)
            {
                Vector3d n = Mesh.GetTriNormal(tid), c = Mesh.GetVertex(vid);
                if (n.LengthSquared == 0)
                    return true;
                Vector3d pt = c + (Mesh.GetTriCentroid(tid) - c) / 64 + n * EffectiveNormalOffset;
                // (a triangle that is stored a second time the other way round takes about a half off the winding number in front of itself; in front of an outer face it is about 0)
                if (InsideMode == CalculationMode.FastWindingNumber && pt.IsFinite)
                    return spatial.FastWindingNumber(pt) > iso;
                return isOccludedF(pt);
            }

            RemovedT = new List<int>();
            SpinLock removeLock = new SpinLock();

            gParallel.ForEach(Mesh.TriangleIndices(), (tid) => {
                if (cancel) return;
                if (tid % 10 == 0) cancel = Cancelled();

                bool inside = false;
                if (PerVertex) {
                    Index3i tri = Mesh.GetTriangle(tid);
                    inside = false;
                    for (int k = 0; k < 3 && inside == false; ++k)
                        inside = vertices[tri[k]] && (AskEachCorner == false || insideBeside(tid, tri[k], WindingIsoValue / 2));
                    // (at the rim of a face that two boxes have in common the normals of the vertices point out of both. A triangle without area has no side in front.
                    // Clearly inside: in front of an outer face that is stored a second time the other way round it is about a half)
                    if (AskEachCorner && inside == false && Mesh.GetTriNormal(tid).LengthSquared > 0)
                        {
                        double clear = (1 + WindingIsoValue) / 2;
                        inside = insideBeside(tid, tri[0], clear) && insideBeside(tid, tri[1], clear) && insideBeside(tid, tri[2], clear);
                    }

                } else {
                    Vector3d c = Mesh.GetTriCentroid(tid);
                    Vector3d n = Mesh.GetTriNormal(tid);
                    c += n * EffectiveNormalOffset;
                    inside = isOccludedF(c);
                }

                if (inside) {
                    bool taken = false;
                    removeLock.Enter(ref taken);
                    RemovedT.Add(tid);
                    removeLock.Exit();
                }
            });

            if (Cancelled())
                return false;

            // (in id order: the parallel loop adds them in thread order, which set the free-list order of the mesh and
            // so the ids of later insertions)
            RemovedT.Sort();
            if (RemovedT.Count > 0) {
                MeshEditor editor = new MeshEditor(Mesh);
                bool bOK = editor.RemoveTriangles(RemovedT, true);
                RemoveFailed = (bOK == false);
            } 

            return true;
		}


        
	}
}
