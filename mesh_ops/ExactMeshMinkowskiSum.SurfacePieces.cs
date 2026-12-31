// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using ExactInt3 = g3.ConvexHull3.ExactInt3;

namespace g3
{
    public sealed partial class ExactMeshMinkowskiSum
    {
        /// <summary> A flat convex part of the surface of a solid: its corners and its outward unit normal (rounded). </summary>
        internal struct SurfaceFace
        {
            public Vector3d[] Corners;
            public Vector3d Normal;
        }

        /// <summary> A part of the surface of a solid whose convex hull lies in the solid. The faces lie in the hull of the corners. </summary>
        internal sealed class SurfacePiece
        {
            public Vector3d[] Corners;
            public readonly List<SurfaceFace> Faces = new List<SurfaceFace>();
        }

        // tests: the limit that ConvexSurfacePieces gives to the joining (int.MaxValue: none)
        [ThreadStatic] internal static int SurfacePieceLimitForTests;

        /// <summary>
        /// The surface of a closed, outward solid as convex pieces: every triangle with an area lies in one of them, and the hull of each lies in the solid. The joining has no limit
        /// on their number, because a list cut off there lacks surface. The solid's corners, bit for bit. null: a triangle is in no piece (then no caller may go on).
        /// </summary>
        internal static List<SurfacePiece> ConvexSurfacePieces(DMesh3 solid, CancellationToken cancellation)
        {
            GridMesh grid = BuildCommonGrid(solid, DMesh3.WithoutNormals()).MeshA;
            var operand = new OperandData { LocalVertices = grid.UniqueLocalVertices, Triangles = grid.Triangles };
            List<CoplanarPatch> patches = PartitionCoplanarConvexPatches(operand);
            var joiner = new ConvexPatchJoiner(patches, operand.LocalVertices, grid, 8, cancellation);
            List<CoplanarPatch> joined = joiner.Join(SurfacePieceLimitForTests > 0 ? SurfacePieceLimitForTests : int.MaxValue - 1);

            var inPatches = new List<Index3i>();
            foreach (CoplanarPatch patch in patches)
                inPatches.AddRange(patch.Triangles);
            if (!holds_all_with_area(operand, inPatches))
                return null;

            var position = new Dictionary<ExactInt3, Vector3d>(operand.LocalVertices.Length);
            foreach (KeyValuePair<int, ExactInt3> v in grid.VertexLocalByVid)
                position[v.Value] = solid.GetVertex(v.Key);

            var pieces = new List<SurfacePiece>(joined.Count);
            foreach (CoplanarPatch patch in joined)
                pieces.Add(new SurfacePiece { Corners = corners_of(patch, position) });
            for (int i = 0; i < patches.Count; ++i) {
                int piece = joiner.ClusterOfPatch[i];
                if (piece < 0)
                    return null;
                Index3i t = patches[i].Triangles[0];
                ExactInt3 n = ExactInt3.Cross(operand.LocalVertices[t.b] - operand.LocalVertices[t.a], operand.LocalVertices[t.c] - operand.LocalVertices[t.a]);
                pieces[piece].Faces.Add(new SurfaceFace { Corners = corners_of(patches[i], position), Normal = unit_vector(n) });
            }
            return pieces;
        }

        // as many triangles as the operand has with an area
        internal static bool holds_all_with_area(OperandData operand, List<Index3i> found)
        {
            int withArea = 0;
            foreach (Index3i t in operand.Triangles) {
                if (!ExactInt3.Cross(operand.LocalVertices[t.b] - operand.LocalVertices[t.a], operand.LocalVertices[t.c] - operand.LocalVertices[t.a]).IsZero)
                    withArea++;
            }
            return found.Count == withArea;
        }

        static Vector3d[] corners_of(CoplanarPatch patch, Dictionary<ExactInt3, Vector3d> position)
        {
            var corners = new Vector3d[patch.LoopPoints.Length];
            for (int i = 0; i < corners.Length; ++i)
                corners[i] = position[patch.LoopPoints[i]];
            return corners;
        }

        // the direction of a vector that is not zero, to the last digits: its size does not matter
        static Vector3d unit_vector(ExactInt3 v)
        {
            long bits = Math.Max(ExactPoint3.BitLength(v.X), Math.Max(ExactPoint3.BitLength(v.Y), ExactPoint3.BitLength(v.Z)));
            int shift = (int)Math.Max(0, bits - 200);
            var d = new Vector3d(ExactPoint3.ToDoubleNearest(v.X >> shift), ExactPoint3.ToDoubleNearest(v.Y >> shift), ExactPoint3.ToDoubleNearest(v.Z >> shift));
            return d / d.Length;
        }
    }
}
