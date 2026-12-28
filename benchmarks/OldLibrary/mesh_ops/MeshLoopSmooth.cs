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
            Loop = loop ?? throw new ArgumentNullException(nameof(loop));

            SmoothedPostions = new Vector3d[Loop.Vertices.Length];

            ProjectF = null;
        }


        public virtual ValidationStatus Validate()
        {
            ValidationStatus loopStatus = MeshValidation.IsEdgeLoop(Mesh, Loop);
            return loopStatus;
        }


        public virtual bool Smooth()
        {
            if (Mesh == null)
                throw new ArgumentNullException(nameof(Mesh));
            if (Loop == null || Loop.Vertices == null)
                throw new ArgumentNullException(nameof(Loop));
            if (!MathUtil.IsFinite(Alpha))
                return false;

            int NV = Loop.Vertices.Length;
            if (NV == 0)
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

                    Vector3d centroid = (prev + next) * 0.5;
                    Vector3d res = (1 - a) * cur + (a) * centroid;
                    if (!res.IsFinite) {
                        Vector3d halfCur = 0.5 * cur;
                        Vector3d dp = (0.5 * prev) - halfCur;
                        Vector3d dn = (0.5 * next) - halfCur;
                        Vector3d halfNew = halfCur + a * (0.5 * dp + 0.5 * dn);
                        res = 2.0 * halfNew;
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
