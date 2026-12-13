using System;
using System.Collections.Generic;
using g3;
using Godot;

namespace Cleavestone.Godot.Scripts;

public static class MeshConverter
{
    /// <summary>
    /// Converts a g3.DMesh3 (CCW outward triangles) into a Godot ArrayMesh (CW front-facing triangles)
    /// with crisp flat-shaded per-triangle outward normals and baked crevice AO / convex edge wear in COLOR.
    /// </summary>
    public static ArrayMesh ToGodotArrayMesh(DMesh3 dmesh)
    {
        var arrayMesh = new ArrayMesh();
        if (dmesh == null || dmesh.TriangleCount == 0)
            return arrayMesh;

        int maxVid = dmesh.MaxVertexID;
        var vertAoWear = new Color[maxVid];
        for (int vid = 0; vid < maxVid; vid++)
        {
            if (!dmesh.IsVertex(vid))
                continue;

            Vector3d vPos = dmesh.GetVertex(vid);
            Vector3d avgN = Vector3d.Zero;
            int triN = 0;
            foreach (int tid in dmesh.VtxTrianglesItr(vid))
            {
                avgN += dmesh.GetTriNormal(tid);
                triN++;
            }

            if (triN == 0 || avgN.LengthSquared < 1e-12)
            {
                vertAoWear[vid] = new Color(1f, 0f, 0f, 1f);
                continue;
            }

            avgN.Normalize();
            double concavitySum = 0.0;
            foreach (int tid in dmesh.VtxTrianglesItr(vid))
            {
                Vector3d toTri = dmesh.GetTriCentroid(tid) - vPos;
                double len = toTri.Length;
                if (len > 1e-8)
                    concavitySum += (toTri / len).Dot(avgN);
            }

            double meanFold = concavitySum / triN;
            float ao = Math.Clamp(1.0f - (float)Math.Max(0.0, meanFold) * 0.85f, 0.52f, 1.0f);
            float wear = Math.Clamp((float)Math.Max(0.0, -meanFold) * 1.45f, 0.0f, 1.0f);
            vertAoWear[vid] = new Color(ao, wear, 0f, 1f);
        }

        int triCount = dmesh.TriangleCount;
        var vertices = new Vector3[triCount * 3];
        var normals = new Vector3[triCount * 3];
        var colors = new Color[triCount * 3];
        var uvs = new Vector2[triCount * 3];
        var indices = new int[triCount * 3];

        int idx = 0;
        foreach (int tid in dmesh.TriangleIndices())
        {
            Index3i tri = dmesh.GetTriangle(tid);
            Vector3d va = dmesh.GetVertex(tri.a);
            Vector3d vb = dmesh.GetVertex(tri.b);
            Vector3d vc = dmesh.GetVertex(tri.c);

            // Outward normal from g3 CCW winding: (vb - va) x (vc - va)
            Vector3d n = (vb - va).Cross(vc - va);
            double len = n.Length;
            Vector3 fn = len > 1e-12
                ? new Vector3((float)(n.x / len), (float)(n.y / len), (float)(n.z / len))
                : Vector3.Up;

            // Reverse winding (a, c, b) for Godot CW front-face convention
            var ga = new Vector3((float)va.x, (float)va.y, (float)va.z);
            var gc = new Vector3((float)vc.x, (float)vc.y, (float)vc.z);
            var gb = new Vector3((float)vb.x, (float)vb.y, (float)vb.z);

            vertices[idx] = ga;
            vertices[idx + 1] = gc;
            vertices[idx + 2] = gb;

            normals[idx] = fn;
            normals[idx + 1] = fn;
            normals[idx + 2] = fn;

            colors[idx] = vertAoWear[tri.a];
            colors[idx + 1] = vertAoWear[tri.c];
            colors[idx + 2] = vertAoWear[tri.b];

            // Simple world-space triplanar-ish UV for visual grid/noise variation if needed
            uvs[idx] = new Vector2(ga.X + ga.Y, ga.Z + ga.Y);
            uvs[idx + 1] = new Vector2(gc.X + gc.Y, gc.Z + gc.Y);
            uvs[idx + 2] = new Vector2(gb.X + gb.Y, gb.Z + gb.Y);

            indices[idx] = idx;
            indices[idx + 1] = idx + 1;
            indices[idx + 2] = idx + 2;
            idx += 3;
        }

        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = vertices;
        arrays[(int)Mesh.ArrayType.Normal] = normals;
        arrays[(int)Mesh.ArrayType.Color] = colors;
        arrays[(int)Mesh.ArrayType.TexUV] = uvs;
        arrays[(int)Mesh.ArrayType.Index] = indices;

        arrayMesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
        return arrayMesh;
    }

    public static ArrayMesh ToGodotArrayMeshWithAtlasUvs(
        DMesh3 atlasMesh,
        Vector2d[] uvs,
        int[]? triangleCharts = null,
        bool colorByChart = false,
        float normalLift = 0.0f)
    {
        var arrayMesh = new ArrayMesh();
        if (atlasMesh == null || atlasMesh.TriangleCount == 0)
            return arrayMesh;

        int triCount = atlasMesh.TriangleCount;
        var vertices = new Vector3[triCount * 3];
        var normals = new Vector3[triCount * 3];
        var colors = new Color[triCount * 3];
        var texUvs = new Vector2[triCount * 3];
        var indices = new int[triCount * 3];

        int idx = 0;
        foreach (int tid in atlasMesh.TriangleIndices())
        {
            Index3i tri = atlasMesh.GetTriangle(tid);
            Vector3d va = atlasMesh.GetVertex(tri.a);
            Vector3d vb = atlasMesh.GetVertex(tri.b);
            Vector3d vc = atlasMesh.GetVertex(tri.c);

            Vector3d n = (vb - va).Cross(vc - va);
            double len = n.Length;
            Vector3 fn = len > 1e-12
                ? new Vector3((float)(n.x / len), (float)(n.y / len), (float)(n.z / len))
                : Vector3.Up;
            Vector3 lift = fn * normalLift;

            vertices[idx] = new Vector3((float)va.x, (float)va.y, (float)va.z) + lift;
            vertices[idx + 1] = new Vector3((float)vc.x, (float)vc.y, (float)vc.z) + lift;
            vertices[idx + 2] = new Vector3((float)vb.x, (float)vb.y, (float)vb.z) + lift;

            normals[idx] = fn;
            normals[idx + 1] = fn;
            normals[idx + 2] = fn;

            Vector2d ua = tri.a < uvs.Length ? uvs[tri.a] : Vector2d.Zero;
            Vector2d uc = tri.c < uvs.Length ? uvs[tri.c] : Vector2d.Zero;
            Vector2d ub = tri.b < uvs.Length ? uvs[tri.b] : Vector2d.Zero;
            texUvs[idx] = new Vector2((float)ua.x, (float)ua.y);
            texUvs[idx + 1] = new Vector2((float)uc.x, (float)uc.y);
            texUvs[idx + 2] = new Vector2((float)ub.x, (float)ub.y);

            Color col = Colors.White;
            if (colorByChart && triangleCharts != null && tid < triangleCharts.Length)
            {
                int chartId = Math.Abs(triangleCharts[tid]);
                float hue = (chartId * 0.6180339887f) % 1.0f;
                col = Color.FromHsv(hue, 0.72f, 0.94f, 0.52f);
            }
            colors[idx] = col;
            colors[idx + 1] = col;
            colors[idx + 2] = col;

            indices[idx] = idx;
            indices[idx + 1] = idx + 1;
            indices[idx + 2] = idx + 2;
            idx += 3;
        }

        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = vertices;
        arrays[(int)Mesh.ArrayType.Normal] = normals;
        arrays[(int)Mesh.ArrayType.Color] = colors;
        arrays[(int)Mesh.ArrayType.TexUV] = texUvs;
        arrays[(int)Mesh.ArrayType.Index] = indices;

        arrayMesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
        return arrayMesh;
    }

    public static void AppendUvSeamLines(
        DMesh3 atlasMesh,
        List<Vector3> verts,
        List<Color> colors,
        Color seamColor,
        float lift = 0.035f)
    {
        if (atlasMesh == null || atlasMesh.TriangleCount == 0)
            return;

        foreach (int eid in atlasMesh.EdgeIndices())
        {
            if (!atlasMesh.IsBoundaryEdge(eid))
                continue;

            Index2i ev = atlasMesh.GetEdgeV(eid);
            Index2i et = atlasMesh.GetEdgeT(eid);
            Vector3d fn = et.a != DMesh3.InvalidID ? atlasMesh.GetTriNormal(et.a) : Vector3d.AxisY;
            Vector3 nLift = new((float)fn.x * lift, (float)fn.y * lift, (float)fn.z * lift);

            Vector3d va = atlasMesh.GetVertex(ev.a);
            Vector3d vb = atlasMesh.GetVertex(ev.b);
            verts.Add(new Vector3((float)va.x, (float)va.y, (float)va.z) + nLift);
            verts.Add(new Vector3((float)vb.x, (float)vb.y, (float)vb.z) + nLift);
            colors.Add(seamColor);
            colors.Add(seamColor);
        }
    }
}
