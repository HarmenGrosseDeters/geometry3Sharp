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
            if (Mesh == null || Loop == null || Loop.Vertices == null)
                return false;
            if (!MathUtil.IsFinite(Alpha) || Rounds < 0)
                return false;

            int NV = Loop.Vertices.Length;
            if (NV < 3)
                return true;

            for (int i = 0; i < NV; ++i) {
                if (!Mesh.IsVertex(Loop.Vertices[i]))
                    return false;
            }

            if (SmoothedPostions == null || SmoothedPostions.Length < NV)
                SmoothedPostions = new Vector3d[NV];

            double a = MathUtil.Clamp(Alpha, 0, 1);
            int num_rounds = MathUtil.Clamp(Rounds, 0, 10000);

            for (int round = 0; round < num_rounds; ++round) {

                // compute (pure read of Mesh, disjoint writes to SmoothedPostions)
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
                        Vector3d offset = 0.5 * (prev - cur) + 0.5 * (next - cur);
                        res = cur + a * offset;
                    }
                    SmoothedPostions[i] = res.IsFinite ? res : cur;
                });

                // bake serially so repeated vertices and non-thread-safe ProjectF delegates are race-free and deterministic
                for (int i = 0; i < NV; ++i) {
                    int vid = Loop.Vertices[(i + 1) % NV];
                    Vector3d pos = SmoothedPostions[i];

                    if (ProjectF != null && pos.IsFinite) {
                        Vector3d proj = ProjectF(pos, vid);
                        if (proj.IsFinite)
                            pos = proj;
                    }

                    Mesh.SetVertex(vid, pos);
                }
            }

            return true;
        }

    }
}
