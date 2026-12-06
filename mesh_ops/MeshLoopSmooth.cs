using System;
using System.Collections.Generic;

namespace g3
{
    public class MeshLoopSmooth
    {
        public DMesh3 Mesh;
        public EdgeLoop Loop;

        public double Alpha = 0.25f;
        public int Rounds = 10;

        // reproject smoothed position to new location
        public Func<Vector3d, int, Vector3d> ProjectF;


        Vector3d[] SmoothedPostions;

        public MeshLoopSmooth(DMesh3 mesh, EdgeLoop loop)
        {
            Mesh = mesh;
            Loop = loop;

            SmoothedPostions = (loop != null && loop.Vertices != null)
                ? new Vector3d[loop.Vertices.Length]
                : Array.Empty<Vector3d>();

            ProjectF = null;
        }


        public virtual ValidationStatus Validate()
        {
            if (Mesh == null || Loop == null || Loop.Vertices == null || Loop.Vertices.Length < 3)
                return ValidationStatus.NotAVertex;
            ValidationStatus loopStatus = MeshValidation.IsEdgeLoop(Mesh, Loop);
            return loopStatus;
        }


        public virtual bool Smooth()
        {
            if (Mesh == null)
                throw new InvalidOperationException("MeshLoopSmooth.Smooth: Mesh is null.");
            if (Loop == null || Loop.Vertices == null)
                throw new InvalidOperationException("MeshLoopSmooth.Smooth: Loop is null.");
            if (!MathUtil.IsFinite(Alpha))
                return false;

            int NV = Loop.Vertices.Length;
            for (int i = 0; i < NV; ++i) {
                if (!Mesh.IsVertex(Loop.Vertices[i]))
                    throw new ArgumentOutOfRangeException(nameof(Loop), $"MeshLoopSmooth.Smooth: loop vertex {Loop.Vertices[i]} is not a valid vertex in Mesh.");
            }
            if (NV < 3)
                return true;

            if (SmoothedPostions == null || SmoothedPostions.Length < NV)
                SmoothedPostions = new Vector3d[NV];

            double a = MathUtil.Clamp(Alpha, 0, 1);
            int num_rounds = MathUtil.Clamp(Rounds, 0, 10000);

            for (int round = 0; round < num_rounds; ++round) {

                // compute
                gParallel.ForEach(Interval1i.Range(NV), (i) => {
                    int vid = Loop.Vertices[(i + 1) % NV];
                    Vector3d prev = Mesh.GetVertex(Loop.Vertices[i]);
                    Vector3d cur = Mesh.GetVertex(vid);
                    Vector3d next = Mesh.GetVertex(Loop.Vertices[(i + 2) % NV]);

                    if (!cur.IsFinite || !prev.IsFinite || !next.IsFinite) {
                        SmoothedPostions[i] = cur;
                        return;
                    }

                    Vector3d res;
                    if (cur.MaxAbs > 1e150 || prev.MaxAbs > 1e150 || next.MaxAbs > 1e150) {
                        Vector3d halfCur = 0.5 * cur;
                        Vector3d dp = (0.5 * prev) - halfCur;
                        Vector3d dn = (0.5 * next) - halfCur;
                        Vector3d halfNew = halfCur + a * (0.5 * dp + 0.5 * dn);
                        res = 2.0 * halfNew;
                    } else {
                        Vector3d centroid = (prev + next) * 0.5;
                        res = (1 - a) * cur + (a) * centroid;
                    }
                    SmoothedPostions[i] = res.IsFinite ? res : cur;
                });

                // bake
                gParallel.ForEach(Interval1i.Range(NV), (i) => {
                    int vid = Loop.Vertices[(i + 1) % NV];
                    Vector3d pos = SmoothedPostions[i];

                    if (ProjectF != null)
                        pos = ProjectF(pos, vid);

                    Mesh.SetVertex(vid, pos);
                });
            }

            return true;
        }

    }
}
