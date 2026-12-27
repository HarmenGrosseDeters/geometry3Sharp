using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Generate an open cylinder (or cone section if BaseRadius != TopRadius) without caps: a single ring of
    /// 2*Slices triangles between y = 0 (BaseRadius) and y = Height (TopRadius), around the Y axis.
    /// StartAngleDeg / EndAngleDeg give a partial (wedge) surface. The result has boundary loops at both ends.
    /// Side normals follow the slope. Descending angles give the same surface, also facing outward.
    /// </summary>
    public class OpenCylinderGenerator : MeshGenerator
    {
        public float BaseRadius = 1.0f;
        public float TopRadius = 1.0f;
        public float Height = 1.0f;
        public float StartAngleDeg = 0.0f;
        public float EndAngleDeg = 360.0f;
        public int Slices = 16;

        /// <summary>
        /// Set to true if you are going to texture this cylinder, otherwise
        /// last panel will not have UVs going from 1 to 0
        /// </summary>
        public bool NoSharedVertices = false;

        override public MeshGenerator Generate()
        {
            // the triangles below are listed clockwise as seen from outside, so they are reversed
            // by default to get the counter-clockwise (outward-facing) convention of the other generators
            // (descending angles list them the other way round, so they are reversed again)
            bool bDescending = EndAngleDeg < StartAngleDeg;
            bool cycle = (Clockwise == false) != bDescending;

            bool bClosed = (Math.Abs(EndAngleDeg - StartAngleDeg) > 359.99f);
            int nRingSize = (NoSharedVertices && bClosed) ? Slices + 1 : Slices;
            vertices = new VectorArray3d(2 * nRingSize);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);
            int nPanels = (bClosed) ? Slices : Slices - 1;     // a wedge has one panel less than slices
            triangles = new IndexArray3i(2 * nPanels);

            float fTotalRange = (EndAngleDeg - StartAngleDeg) * MathUtil.Deg2Radf;
            float fStartRad = StartAngleDeg * MathUtil.Deg2Radf;
            float fDelta = (bClosed) ? fTotalRange / Slices : fTotalRange / (Slices - 1);
            for (int k = 0; k < nRingSize; ++k) {
                float angle = fStartRad + (float)k * fDelta;
                double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                vertices[k] = new Vector3d(BaseRadius * cosa, 0, BaseRadius * sina);
                vertices[nRingSize + k] = new Vector3d(TopRadius * cosa, Height, TopRadius * sina);
                float t = (float)k / (float)Slices;
                uv[k] = new Vector2f(t, 0.0f);
                uv[nRingSize + k] = new Vector2f(t, 1.0f);
                normals[k] = normals[nRingSize + k] = side_normal(cosa, sina, BaseRadius, TopRadius, Height);
            }

            int ti = 0;
            for (int k = 0; k < nRingSize - 1; ++k) {
                triangles.Set(ti++, k, k + 1, nRingSize + k + 1, cycle);
                triangles.Set(ti++, k, nRingSize + k + 1, nRingSize + k, cycle);
            }
            if (bClosed && NoSharedVertices == false) {      // close disc if we went all the way
                triangles.Set(ti++, nRingSize - 1, 0, nRingSize, cycle);
                triangles.Set(ti++, nRingSize - 1, nRingSize, 2 * nRingSize - 1, cycle);
            }

            return this;
        }
    }




    /// <summary>
    /// Generate a Cylinder with caps. Supports sections of cylinder as well (eg wedges).
    /// Curently UV islands are overlapping for different mesh components, if NoSharedVertices
    /// Positioned along Y axis such that base-center is at Origin, and top is at Y=Height
    /// You get a cone unless BaseRadius = TopRadius
    /// No subdivisions along top/base rings or height steps.
    /// cylinder triangles have groupid = 1, bottom cap = 2, top cap = 3, wedge faces 4 and 5
    /// Side normals follow the slope. Descending angles give the same solid, also facing outward.
    /// With the default NoSharedVertices = false and a full 360 degree range the mesh is closed, with outward normals. A vertex
    /// shared by the side and a cap then carries the side's normal, at a right angle to the cap for equal radii, more for a cone
    /// (NoSharedVertices: one each).
    /// </summary>
    public class CappedCylinderGenerator : MeshGenerator
    {
        public float BaseRadius = 1.0f;
        public float TopRadius = 1.0f;
        public float Height = 1.0f;
        public float StartAngleDeg = 0.0f;
        public float EndAngleDeg = 360.0f;
        public int Slices = 16;

        /// <summary> set to true if you are going to texture this cylinder or want sharp edges (the mesh is then not closed) </summary>
        public bool NoSharedVertices = false;

        override public MeshGenerator Generate()
        {
            // the triangles below are listed clockwise as seen from outside, so they are reversed
            // by default to get the counter-clockwise (outward-facing) convention of the other generators
            // (descending angles list them the other way round, so they are reversed again)
            bool bDescending = EndAngleDeg < StartAngleDeg;
            bool cycle = (Clockwise == false) != bDescending;

            bool bClosed = (Math.Abs(EndAngleDeg - StartAngleDeg) > 359.99f);
            int nRingSize = (NoSharedVertices && bClosed) ? Slices + 1 : Slices;
            int nCapVertices = (NoSharedVertices) ? Slices + 1 : 1;
            int nFaceVertices = (NoSharedVertices && bClosed == false) ? 8 : 0;
            vertices = new VectorArray3d(2 * nRingSize + 2* nCapVertices + nFaceVertices);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);

            int nPanels = (bClosed) ? Slices : Slices - 1;     // a wedge has one panel less than slices
            int nCylTris = 2 * nPanels;
            int nCapTris = 2 * nPanels;
            int nFaceTris = (bClosed == false) ? 4 : 0;
            triangles = new IndexArray3i(nCylTris + nCapTris + nFaceTris);
            groups = new int[triangles.Count];

            float fTotalRange = (EndAngleDeg - StartAngleDeg) * MathUtil.Deg2Radf;
            float fStartRad = StartAngleDeg * MathUtil.Deg2Radf;
            float fDelta = (bClosed) ? fTotalRange / Slices : fTotalRange / (Slices - 1);

            // generate top and bottom rings for cylinder
            for (int k = 0; k < nRingSize; ++k) {
                float angle = fStartRad + (float)k * fDelta;
                double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                vertices[k] = new Vector3d(BaseRadius * cosa, 0, BaseRadius * sina);
                vertices[nRingSize + k] = new Vector3d(TopRadius * cosa, Height, TopRadius * sina);
                float t = (float)k / (float)Slices;
                uv[k] = new Vector2f(t, 0.0f);
                uv[nRingSize + k] = new Vector2f(t, 1.0f);
                normals[k] = normals[nRingSize + k] = side_normal(cosa, sina, BaseRadius, TopRadius, Height);
            }

            // generate cylinder panels
            int ti = 0;
            for (int k = 0; k < nRingSize - 1; ++k) {
                groups[ti] = 1;
                triangles.Set(ti++, k, k + 1, nRingSize + k + 1, cycle);
                groups[ti] = 1;
                triangles.Set(ti++, k, nRingSize + k + 1, nRingSize + k, cycle);
            }
            if (bClosed && NoSharedVertices == false) {      // close disc if we went all the way
                groups[ti] = 1;
                triangles.Set(ti++, nRingSize - 1, 0, nRingSize, cycle);
                groups[ti] = 1;
                triangles.Set(ti++, nRingSize - 1, nRingSize, 2 * nRingSize - 1, cycle);
            }

            int nBottomC = 2 * nRingSize;
            vertices[nBottomC] = new Vector3d(0, 0, 0);
            uv[nBottomC] = new Vector2f(0.5f, 0.5f);
            normals[nBottomC] = new Vector3f(0, -1, 0);

            int nTopC = 2 * nRingSize + 1;
            vertices[nTopC] = new Vector3d(0, Height, 0);
            uv[nTopC] = new Vector2f(0.5f, 0.5f);
            normals[nTopC] = new Vector3f(0, 1, 0);

            if (NoSharedVertices) {
                int nStartB = 2 * nRingSize + 2;
                for (int k = 0; k < Slices; ++k) {
                    float a = fStartRad + (float)k * fDelta;
                    double cosa = Math.Cos(a), sina = Math.Sin(a);
                    vertices[nStartB + k] = new Vector3d(BaseRadius * cosa, 0, BaseRadius * sina);
                    uv[nStartB + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));
                    normals[nStartB + k] = -Vector3f.AxisY;
                }
                append_disc(Slices, nBottomC, nStartB, bClosed, cycle, ref ti, 2);

                int nStartT = 2 * nRingSize + 2 + Slices;
                for (int k = 0; k < Slices; ++k) {
                    float a = fStartRad + (float)k * fDelta;
                    double cosa = Math.Cos(a), sina = Math.Sin(a);
                    vertices[nStartT + k] = new Vector3d(TopRadius * cosa, Height, TopRadius * sina);
                    uv[nStartT + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));
                    normals[nStartT + k] = Vector3f.AxisY;
                }
                append_disc(Slices, nTopC, nStartT, bClosed, !cycle, ref ti, 3);

                // ugh this is very ugly but hard to see the pattern...
                if (bClosed == false) {
                    int nStartF = 2 * nRingSize + 2 + 2 * Slices;
                    vertices[nStartF] = vertices[nStartF + 5] = vertices[nBottomC];
                    vertices[nStartF + 1] = vertices[nStartF + 4] = vertices[nTopC];
                    vertices[nStartF + 2] = vertices[nRingSize];
                    vertices[nStartF + 3] = vertices[0];
                    vertices[nStartF + 6] = vertices[nRingSize - 1];
                    vertices[nStartF + 7] = vertices[2 * nRingSize - 1];
                    normals[nStartF] = normals[nStartF + 1] = normals[nStartF + 2] = normals[nStartF + 3]
                        = wedge_normal(fStartRad, false, bDescending);
                    normals[nStartF + 4] = normals[nStartF + 5] = normals[nStartF + 6] = normals[nStartF + 7]
                        = wedge_normal(fStartRad + (float)(Slices - 1) * fDelta, true, bDescending);

                    uv[nStartF] = uv[nStartF + 5] = new Vector2f(0, 0);
                    uv[nStartF + 1] = uv[nStartF + 4] = new Vector2f(0, 1);
                    uv[nStartF + 2] = uv[nStartF + 7] = new Vector2f(1, 1);
                    uv[nStartF + 3] = uv[nStartF + 6] = new Vector2f(1, 0);

                    append_rectangle(nStartF + 0, nStartF + 1, nStartF + 2, nStartF + 3, !cycle, ref ti, 4);
                    append_rectangle(nStartF + 4, nStartF + 5, nStartF + 6, nStartF + 7, !cycle, ref ti, 5);
                }

            } else {
                append_disc(Slices, nBottomC, 0, bClosed, cycle, ref ti, 2);
                append_disc(Slices, nTopC, nRingSize, bClosed, !cycle, ref ti, 3);
                if (bClosed == false) {
                    append_rectangle(nBottomC, 0, nRingSize, nTopC, cycle, ref ti, 4);
                    append_rectangle(nRingSize - 1, nBottomC, nTopC, 2 * nRingSize - 1, cycle, ref ti, 5);
                }
            }

            return this;
        }
    }




    /// <summary>
    /// Generate a cone with base caps. Supports sections of cone as well (eg wedges).
    /// The base circle (BaseRadius) is at y = 0 and the tip at y = Height, around the Y axis.
    /// Curently UV islands are overlapping for different mesh components, if NoSharedVertices
    /// Also, if NoSharedVertices, then the 'tip' vertex is duplicated (once per panel).
    /// For the conical region, we use the planar disc parameterization (ie tip at .5,.5) rather than
    /// a cylinder-like projection
    /// Descending angles give the same solid as ascending ones, also facing outward.
    /// With the default NoSharedVertices = false a vertex of the base rim carries the side's normal, which points away from the
    /// base cap's faces (more than a right angle to them); set NoSharedVertices for one normal per face.
    /// </summary>
    public class ConeGenerator : MeshGenerator
    {
        public float BaseRadius = 1.0f;
        public float Height = 1.0f;
        public float StartAngleDeg = 0.0f;
        public float EndAngleDeg = 360.0f;
        public int Slices = 16;

        /// <summary> set to true if you are going to texture this cone or want sharp edges (the mesh is then not closed) </summary>
        public bool NoSharedVertices = false;


        override public MeshGenerator Generate()
        {
            // the triangles below are listed clockwise as seen from outside, so they are reversed
            // by default to get the counter-clockwise (outward-facing) convention of the other generators
            // (descending angles list them the other way round, so they are reversed again)
            bool bDescending = EndAngleDeg < StartAngleDeg;
            bool cycle = (Clockwise == false) != bDescending;

            bool bClosed = (Math.Abs(EndAngleDeg - StartAngleDeg) > 359.99f);
            int nRingSize = (NoSharedVertices && bClosed) ? Slices + 1 : Slices;
            int nPanels = (bClosed) ? Slices : Slices - 1;     // a wedge has one panel less than slices
            int nTipVertices = (NoSharedVertices) ? nPanels : 1;
            int nCapVertices = (NoSharedVertices) ? Slices + 1 : 1;
            int nFaceVertices = (NoSharedVertices && bClosed == false) ? 6 : 0;
            vertices = new VectorArray3d(nRingSize + nTipVertices + nCapVertices + nFaceVertices);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);

            int nConeTris = nPanels;
            int nCapTris = nPanels;
            int nFaceTris = (bClosed == false) ? 2 : 0;
            triangles = new IndexArray3i(nConeTris + nCapTris + nFaceTris );

            float fTotalRange = (EndAngleDeg - StartAngleDeg) * MathUtil.Deg2Radf;
            float fStartRad = StartAngleDeg * MathUtil.Deg2Radf;
            float fDelta = (bClosed) ? fTotalRange / Slices : fTotalRange / (Slices - 1);

            // generate rings
            for (int k = 0; k < nRingSize; ++k) {
                float angle = fStartRad + (float)k * fDelta;
                double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                vertices[k] = new Vector3d(BaseRadius * cosa, 0, BaseRadius * sina);
                uv[k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));
                normals[k] = cone_normal(angle);

                // one tip vertex per panel, with the normal of the panel's middle
                if (NoSharedVertices && k < nPanels) {
                    vertices[nRingSize + k] = new Vector3d(0, Height, 0);
                    uv[nRingSize + k] = new Vector2f(0.5f, 0.5f);
                    normals[nRingSize + k] = cone_normal(angle + 0.5f * fDelta);
                }
            }
            if ( NoSharedVertices == false ) {
                vertices[nRingSize] = new Vector3d(0, Height, 0);
                normals[nRingSize] = Vector3f.AxisY;
                uv[nRingSize] = new Vector2f(0.5f, 0.5f);
            }

            // generate cylinder panels
            int ti = 0;
            if (NoSharedVertices) {
                for (int k = 0; k < nPanels; ++k)
                    triangles.Set(ti++, k, k + 1, nRingSize + k, cycle);

            } else
                append_disc(Slices, nRingSize, 0, bClosed, !cycle, ref ti);

            int nBottomC = nRingSize + nTipVertices;
            vertices[nBottomC] = new Vector3d(0, 0, 0);
            uv[nBottomC] = new Vector2f(0.5f, 0.5f);
            normals[nBottomC] = new Vector3f(0, -1, 0);

            if (NoSharedVertices) {
                int nStartB = nBottomC + 1;
                for (int k = 0; k < Slices; ++k) {
                    float a = fStartRad + (float)k * fDelta;
                    double cosa = Math.Cos(a), sina = Math.Sin(a);
                    vertices[nStartB + k] = new Vector3d(BaseRadius * cosa, 0, BaseRadius * sina);
                    uv[nStartB + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));
                    normals[nStartB + k] = -Vector3f.AxisY;
                }
                append_disc(Slices, nBottomC, nStartB, bClosed, cycle, ref ti);

                // ugh this is very ugly but hard to see the pattern...
                if (bClosed == false) {
                    int nStartF = nStartB + Slices;
                    vertices[nStartF] = vertices[nStartF + 4] = vertices[nBottomC];
                    vertices[nStartF + 1] = vertices[nStartF + 3] = new Vector3d(0, Height, 0); ;
                    vertices[nStartF + 2] = vertices[0]; ;
                    vertices[nStartF + 5] = vertices[nRingSize-1];
                    normals[nStartF] = normals[nStartF + 1] = normals[nStartF + 2]
                        = wedge_normal(fStartRad, false, bDescending);
                    normals[nStartF + 3] = normals[nStartF + 4] = normals[nStartF + 5]
                        = wedge_normal(fStartRad + (float)(Slices - 1) * fDelta, true, bDescending);

                    uv[nStartF] = uv[nStartF + 4] = new Vector2f(0, 0);
                    uv[nStartF + 1] = uv[nStartF + 3] = new Vector2f(0, 1);
                    uv[nStartF + 2] = uv[nStartF + 5] = new Vector2f(1, 0);

                    triangles.Set(ti++, nStartF + 0, nStartF + 1, nStartF + 2, !cycle);
                    triangles.Set(ti++, nStartF + 3, nStartF + 4, nStartF + 5, !cycle);
                }

            } else {
                append_disc(Slices, nBottomC, 0, bClosed, cycle, ref ti);
                if (bClosed == false) {
                    triangles.Set(ti++, nBottomC, nRingSize, 0, !cycle);
                    triangles.Set(ti++, nBottomC, nRingSize, nRingSize - 1, cycle);
                }
            }

            return this;
        }

        // outward normal of the cone surface at the given angle: (H cos a, R, H sin a), normalized
        Vector3f cone_normal(float angle)
        {
            Vector3f n = new Vector3f(Math.Cos(angle) * Height, BaseRadius, Math.Sin(angle) * Height);
            n.Normalize();
            return n;
        }
    }



    /// <summary>
    /// Generate a surface of revolution around the Y axis through a list of circular Sections (radius at height y),
    /// eg a vase or a stepped cylinder, optionally with flat caps at the first and last section.
    /// Sections must be set before Generate() and ordered by SectionY. Note that NoSharedVertices defaults to true
    /// here, so the default result is not a closed mesh.
    /// Side normals follow the slope of the profile (a flat step has vertical normals); a shared ring gets the
    /// normal halfway between its two bands. With NoSharedVertices false, a vertex of a band and a cap carries the band's
    /// normal, not the cap's.
    /// </summary>
    public class VerticalGeneralizedCylinderGenerator : MeshGenerator
    {
        /// <summary> circular sections, ordered along +Y (required) </summary>
        public CircularSection[] Sections;
        /// <summary> number of segments around the circle </summary>
        public int Slices = 16;
        /// <summary> add flat caps at the first and last section </summary>
        public bool Capped = true;

        /// <summary> set to true if you are going to texture this or want sharp edges (default true; the mesh is then not closed) </summary>
        public bool NoSharedVertices = true;

        /// <summary> output: vertex index of the center of the start (bottom) cap, -1 if not Capped </summary>
        public int startCapCenterIndex = -1;
        /// <summary> output: vertex index of the center of the end (top) cap, -1 if not Capped </summary>
        public int endCapCenterIndex = -1;

        override public MeshGenerator Generate()
        {
            // the triangles below are listed clockwise as seen from outside, so they are reversed
            // by default to get the counter-clockwise (outward-facing) convention of the other generators
            bool cycle = (Clockwise == false);
            startCapCenterIndex = endCapCenterIndex = -1;

            int nRings = (NoSharedVertices) ? 2 * (Sections.Length-1) : Sections.Length;
            int nRingSize = (NoSharedVertices) ? Slices + 1 : Slices;
            int nCapVertices = (NoSharedVertices) ? Slices + 1 : 1;
            if (Capped == false)
                nCapVertices = 0;
            vertices = new VectorArray3d(nRings * nRingSize + 2 * nCapVertices);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);

            int nSpanTris = (Sections.Length - 1) * (2 * Slices);
            int nCapTris = (Capped) ? 2 * Slices : 0;
            triangles = new IndexArray3i(nSpanTris + nCapTris);

            float fDelta = (float)((Math.PI * 2.0) / Slices);

            float fYSpan = Sections.Last().SectionY - Sections[0].SectionY;
            if (fYSpan == 0)
                fYSpan = 1.0f;

            // generate top and bottom rings for cylinder
            int ri = 0;
            for (int si = 0; si < Sections.Length; ++si) {
                int nStartR = ri * nRingSize;
                float y = Sections[si].SectionY;
                float yt = (y - Sections[0].SectionY) / fYSpan;
                for (int j = 0; j < nRingSize; ++j) {
                    int k = nStartR + j;
                    float angle = (float)j * fDelta;
                    double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                    vertices[k] = new Vector3d(Sections[si].Radius * cosa, y, Sections[si].Radius * sina);
                    float t = (float)j / (float)Slices;
                    uv[k] = new Vector2f(t, yt);
                }
                ri++;
                if (NoSharedVertices && si != 0 && si != Sections.Length - 1) {
                    duplicate_vertex_span(nStartR, nRingSize);
                    ri++;
                }
            }

            // side normals follow the slope of the profile
            for (int j = 0; j < nRingSize; ++j) {
                float angle = (float)j * fDelta;
                double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                if (NoSharedVertices) {     // rings 2b and 2b+1 belong to the band from section b to b+1 alone
                    for (int b = 0; b < Sections.Length - 1; ++b)
                        normals[2 * b * nRingSize + j] = normals[(2 * b + 1) * nRingSize + j] = band_normal(b, cosa, sina);
                } else {
                    for (int si = 0; si < Sections.Length; ++si)
                        normals[si * nRingSize + j] = shared_ring_normal(si, cosa, sina);
                }
            }

            // generate triangles
            int ti = 0;
            ri = 0;
            for (int si = 0; si < Sections.Length - 1; ++si) {
                int r0 = ri * nRingSize;
                int r1 = r0 + nRingSize;
                ri += (NoSharedVertices) ? 2 : 1;
                for (int k = 0; k < nRingSize - 1; ++k) {
                    triangles.Set(ti++, r0 + k, r0 + k + 1, r1 + k + 1, cycle);
                    triangles.Set(ti++, r0 + k, r1 + k + 1, r1 + k, cycle);
                }
                if (NoSharedVertices == false) {      // close disc if we went all the way
                    triangles.Set(ti++, r1 - 1, r0, r1, cycle);
                    triangles.Set(ti++, r1 - 1, r1, r1 + nRingSize - 1, cycle);
                }
            }

            if (Capped) {
                // add endcap verts
                var s0 = Sections[0];
                var sN = Sections.Last();
                int nBottomC = nRings * nRingSize;
                vertices[nBottomC] = new Vector3d(0, s0.SectionY, 0);
                uv[nBottomC] = new Vector2f(0.5f, 0.5f);
                normals[nBottomC] = new Vector3f(0, -1, 0);
                startCapCenterIndex = nBottomC;

                int nTopC = nBottomC + 1;
                vertices[nTopC] = new Vector3d(0, sN.SectionY, 0);
                uv[nTopC] = new Vector2f(0.5f, 0.5f);
                normals[nTopC] = new Vector3f(0, 1, 0);
                endCapCenterIndex = nTopC;

                if (NoSharedVertices) {
                    int nStartB = nTopC + 1;
                    for (int k = 0; k < Slices; ++k) {
                        float a = (float)k * fDelta;
                        double cosa = Math.Cos(a), sina = Math.Sin(a);
                        vertices[nStartB + k] = new Vector3d(s0.Radius * cosa, s0.SectionY, s0.Radius * sina);
                        uv[nStartB + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));
                        normals[nStartB + k] = -Vector3f.AxisY;
                    }
                    append_disc(Slices, nBottomC, nStartB, true, cycle, ref ti);

                    int nStartT = nStartB + Slices;
                    for (int k = 0; k < Slices; ++k) {
                        float a = (float)k * fDelta;
                        double cosa = Math.Cos(a), sina = Math.Sin(a);
                        vertices[nStartT + k] = new Vector3d(sN.Radius * cosa, sN.SectionY, sN.Radius * sina);
                        uv[nStartT + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));
                        normals[nStartT + k] = Vector3f.AxisY;
                    }
                    append_disc(Slices, nTopC, nStartT, true, !cycle, ref ti);

                } else {
                    append_disc(Slices, nBottomC, 0, true, cycle, ref ti);
                    append_disc(Slices, nTopC, nRingSize * (Sections.Length - 1), true, !cycle, ref ti);
                }
            }

            return this;
        }

        Vector3f band_normal(int b, double cosa, double sina)
        {
            CircularSection s0 = Sections[b], s1 = Sections[b + 1];
            return side_normal(cosa, sina, s0.Radius, s1.Radius, (double)s1.SectionY - s0.SectionY);
        }

        // false for a band without extent (a repeated section), which has no direction
        bool is_band(int b)
        {
            return b >= 0 && b < Sections.Length - 1
                && (Sections[b].Radius != Sections[b + 1].Radius || Sections[b].SectionY != Sections[b + 1].SectionY);
        }

        // normal of a ring that the bands below and above section si share: halfway between theirs
        Vector3f shared_ring_normal(int si, double cosa, double sina)
        {
            bool bBelow = is_band(si - 1), bAbove = is_band(si);
            Vector3f radial = side_normal(cosa, sina, 0, 0, 0);
            if (bBelow == false)
                return bAbove ? band_normal(si, cosa, sina) : radial;
            Vector3f below = band_normal(si - 1, cosa, sina);
            if (bAbove == false)
                return below;
            Vector3f above = band_normal(si, cosa, sina);
            if (below == above)
                return below;
            Vector3f sum = below + above;
            if (sum.LengthSquared < 1e-6f)      // the profile turns straight back
                return radial;
            sum.Normalize();
            return sum;
        }
    }



}
