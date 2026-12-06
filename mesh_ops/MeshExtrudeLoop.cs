using System;
using System.Diagnostics;

namespace g3
{
    /// <summary>
    /// Assumption is that Loop is a boundary loop on Mesh.
    /// Operation makes a duplicate loop of vertices, at location defind by PositionF,
    /// then stitches input and new loops together with a ring of triangles.
    /// </summary>
    public class MeshExtrudeLoop
    {
        public DMesh3 Mesh;
        public EdgeLoop Loop;

        // arguments

        // set new position based on original loop vertex position, normal, and index
        public Func<Vector3d, Vector3f, int, Vector3d> PositionF;

        // outputs

        public int[] NewTriangles;
        public EdgeLoop NewLoop;


        public MeshExtrudeLoop(DMesh3 mesh, EdgeLoop loop)
        {
            Mesh = mesh;
            Loop = loop;

            PositionF = (pos, normal, idx) => {
                return pos + Vector3d.AxisY;
            };
        }


        public virtual ValidationStatus Validate()
        {
            if (Mesh == null || Loop == null || Loop.Vertices == null || Loop.Vertices.Length < 3)
                return ValidationStatus.NotAVertex;
            ValidationStatus loopStatus = MeshValidation.IsBoundaryLoop(Mesh, Loop);
            return loopStatus;
        }


        public virtual bool Extrude(int group_id = -1)
        {
            NewTriangles = null;
            NewLoop = null;

            if (Mesh == null)
                throw new InvalidOperationException("MeshExtrudeLoop.Extrude: Mesh is null.");
            if (Loop == null || Loop.Vertices == null)
                throw new InvalidOperationException("MeshExtrudeLoop.Extrude: Loop is null.");
            if (PositionF == null)
                throw new InvalidOperationException("MeshExtrudeLoop.Extrude: PositionF is null.");

            int NV = Loop.Vertices.Length;
            if (NV < 3)
                return false;

            for (int i = 0; i < NV; ++i) {
                if (!Mesh.IsVertex(Loop.Vertices[i]))
                    return false;
            }

            // compute offset positions first so an exception in PositionF leaves Mesh unmodified
            Vector3d[] newPositions = new Vector3d[NV];
            for (int i = 0; i < NV; ++i) {
                int vid = Loop.Vertices[i];
                Vector3d v = Mesh.GetVertex(vid);
                Vector3f n = Mesh.GetVertexNormal(vid);
                newPositions[i] = PositionF(v, n, i);
            }

            // duplicate loop vertices and set offset positions
            EdgeLoop newLoop = new EdgeLoop(Mesh);
            newLoop.Vertices = new int[NV];
            for (int i = 0; i < NV; ++i) {
                int vid = Loop.Vertices[i];
                int newVid = Mesh.AppendVertex(Mesh, vid);
                Mesh.SetVertex(newVid, newPositions[i]);
                newLoop.Vertices[i] = newVid;
            }

            // stitch interior
            MeshEditor edit = new MeshEditor(Mesh);
            int[] newTris = edit.StitchLoop(Loop.Vertices, newLoop.Vertices, group_id);
            if (newTris == null) {
                // stitch failed (and was backed out), remove the duplicated vertices again
                foreach (int vid in newLoop.Vertices)
                    Mesh.RemoveVertex(vid, false);
                return false;
            }

            newLoop.Edges = EdgeLoop.VertexLoopToEdgeLoop(Mesh, newLoop.Vertices);
            NewTriangles = newTris;
            NewLoop = newLoop;
            return true;
        }


    }
}
