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
            ValidationStatus loopStatus = MeshValidation.IsBoundaryLoop(Mesh, Loop);
            return loopStatus;
        }


        // true if every edge of the loop is a boundary edge that runs against the loop direction. (A loop on an
        // inconsistently oriented boundary, with edges in both directions, is stitched as before.)
        bool IsReversedBoundaryLoop()
        {
            int NV = Loop.Vertices.Length;
            for (int i = 0; i < NV; ++i) {
                int a = Loop.Vertices[i], b = Loop.Vertices[(i + 1) % NV];
                int eid = Mesh.FindEdge(a, b);
                if (eid == DMesh3.InvalidID || Mesh.IsBoundaryEdge(eid) == false || Mesh.GetOrientedBoundaryEdgeV(eid).a != b)
                    return false;
            }
            return NV > 0;
        }


        public virtual bool Extrude(int group_id = -1)
        {
            NewTriangles = null;
            NewLoop = null;

            if (Mesh == null)
                throw new ArgumentNullException(nameof(Mesh));
            if (Loop == null || Loop.Vertices == null)
                throw new ArgumentNullException(nameof(Loop));
            if (PositionF == null)
                throw new ArgumentNullException(nameof(PositionF));

            int NV = Loop.Vertices.Length;

            // Validate vertex IDs before checking/mutating Mesh so out-of-range IDs throw ArgumentOutOfRangeException as upstream.
            for (int i = 0; i < NV; ++i) {
                int vid = Loop.Vertices[i];
                if (vid < 0 || vid >= Mesh.MaxVertexID)
                    throw new ArgumentOutOfRangeException(nameof(Loop), vid, "MeshExtrudeLoop.Extrude: vertex id is out of range.");
            }

            // a loop given entirely against the boundary orientation would be stitched with flipped triangles
            if (IsReversedBoundaryLoop())
                return false;

            // compute offset positions first so an invalid vertex or throwing PositionF leaves Mesh unmodified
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
