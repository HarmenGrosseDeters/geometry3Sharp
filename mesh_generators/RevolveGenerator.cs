using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Revolves a profile about one axis of a frame. The normals are those of the revolved surface, and the triangles
    /// face outward for either direction of the profile (by the sign of the enclosed volume, the open ends closed by discs).
    /// </summary>
    public class Curve3Axis3RevolveGenerator : MeshGenerator
    {
        public Vector3d[] Curve;

        public Frame3f Axis = Frame3f.Identity;
        /// <summary> the axis of the Axis frame to revolve about: 0, 1 or 2 </summary>
        public int RevolveAxis = 1;
        public bool Capped = true;
        public int Slices = 16;
        public bool NoSharedVertices = true;

        public int startCapCenterIndex = -1;
        public int endCapCenterIndex = -1;

        public override MeshGenerator Generate()
        {
            if (RevolveAxis < 0 || RevolveAxis > 2)
                throw new ArgumentOutOfRangeException(nameof(RevolveAxis), "Curve3Axis3RevolveGenerator: RevolveAxis is 0, 1 or 2");
            startCapCenterIndex = endCapCenterIndex = -1;

            int nRings = Curve.Length;
            int nRingSize = (NoSharedVertices) ? Slices + 1 : Slices;
            int nCapVertices = (NoSharedVertices) ? Slices + 1 : 1;
            if (Capped == false)
                nCapVertices = 0;

            vertices = new VectorArray3d(nRingSize*nRings + 2*nCapVertices);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);

            int nSpanTris = (nRings - 1) * (2 * Slices);
            int nCapTris = (Capped) ? 2 * Slices : 0;
            triangles = new IndexArray3i(nSpanTris + nCapTris);

            float fDelta = (float)((Math.PI * 2.0) / Slices);

            Frame3f f = Axis;
            Vector3f local_axis = (RevolveAxis == 0) ? Vector3f.AxisX : (RevolveAxis == 1) ? Vector3f.AxisY : Vector3f.AxisZ;
            var origins = new Vector3d[nRings];
            var directions = new Vector3d[nRings];

            // generate tube
            for (int ri = 0; ri < nRings; ++ri) {

                Vector3d v_along = Curve[ri];
                Vector3f v_frame = f.ToFrameP((Vector3f)v_along);
                origins[ri] = f.Origin;
                directions[ri] = f.GetAxis(RevolveAxis);
                float uv_along = (float)ri / (float)(nRings - 1);

                // generate vertices
                int nStartR = ri * nRingSize;
                for (int j = 0; j < nRingSize; ++j) {
                    float angle = (float)j * fDelta;

                    // [TODO] this is not efficient...use Matrix3f?
                    Vector3f v_rot = Quaternionf.AxisAngleR(local_axis, angle) * v_frame;
                    Vector3d v_new = f.FromFrameP(v_rot);
                    int k = nStartR + j;
                    vertices[k] = v_new;

                    float uv_around = (float)j / (float)Slices;
                    uv[k] = new Vector2f(uv_along, uv_around);
                }
            }


            // generate triangles
            int ti = 0;
            for (int ri = 0; ri < nRings - 1; ++ri) {
                int r0 = ri * nRingSize;
                int r1 = r0 + nRingSize;
                for (int k = 0; k < nRingSize - 1; ++k) {
                    triangles.Set(ti++, r0 + k, r0 + k + 1, r1 + k + 1, Clockwise);
                    triangles.Set(ti++, r0 + k, r1 + k + 1, r1 + k, Clockwise);
                }
                if (NoSharedVertices == false) {      // close disc if we went all the way
                    triangles.Set(ti++, r1 - 1, r0, r1, Clockwise);
                    triangles.Set(ti++, r1 - 1, r1, r1 + nRingSize - 1, Clockwise);
                }
            }



            if (Capped) {

                // find avg start loop size
                Vector3d vAvgStart = Vector3d.Zero, vAvgEnd = Vector3d.Zero;
                for (int k = 0; k < Slices; ++k) {
                    vAvgStart += vertices[k];
                    vAvgEnd += vertices[(nRings - 1) * nRingSize + k];
                }
                vAvgStart /= (double)Slices;
                vAvgEnd /= (double)Slices;

                Frame3f fStart = f;
                fStart.Origin = (Vector3f)vAvgStart;
                Frame3f fEnd = f;
                fEnd.Origin = (Vector3f)vAvgEnd;
                Vector3f nStart = -(Vector3f)directions[0], nEnd = (Vector3f)directions[nRings - 1];



                // add endcap verts
                int nBottomC = nRings * nRingSize;
                vertices[nBottomC] = fStart.Origin;
                uv[nBottomC] = new Vector2f(0.5f, 0.5f);
                normals[nBottomC] = nStart;
                startCapCenterIndex = nBottomC;

                int nTopC = nBottomC + 1;
                vertices[nTopC] = fEnd.Origin;
                uv[nTopC] = new Vector2f(0.5f, 0.5f);
                normals[nTopC] = nEnd;
                endCapCenterIndex = nTopC;

                if (NoSharedVertices) {
                    // duplicate first loop and make a fan w/ bottom-center
                    int nExistingB = 0;
                    int nStartB = nTopC + 1;
                    for (int k = 0; k < Slices; ++k) {
                        vertices[nStartB + k] = vertices[nExistingB + k];
                        //uv[nStartB + k] = (Vector2f)Polygon.Vertices[k].Normalized;

                        float angle = (float)k * fDelta;
                        double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                        uv[nStartB + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));

                        normals[nStartB + k] = normals[nBottomC];
                    }
                    append_disc(Slices, nBottomC, nStartB, true, Clockwise, ref ti);

                    // duplicate second loop and make fan
                    int nExistingT = nRingSize * (nRings - 1);
                    int nStartT = nStartB + Slices;
                    for (int k = 0; k < Slices; ++k) {
                        vertices[nStartT + k] = vertices[nExistingT + k];
                        //uv[nStartT + k] = (Vector2f)Polygon.Vertices[k].Normalized;

                        float angle = (float)k * fDelta;
                        double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                        uv[nStartT + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));


                        normals[nStartT + k] = normals[nTopC];
                    }
                    append_disc(Slices, nTopC, nStartT, true, !Clockwise, ref ti);

                } else {
                    append_disc(Slices, nBottomC, 0, true, Clockwise, ref ti);
                    append_disc(Slices, nTopC, nRingSize * (nRings - 1), true, !Clockwise, ref ti);
                }
            }

            RevolveSurface.Finish(this, Curve, Slices, nRingSize, origins, directions, startCapCenterIndex);
            return this;
        }
    }





    public class Curve3Curve3RevolveGenerator : MeshGenerator
    {
        public Vector3d[] Curve;
        public Vector3d[] Axis;

        public bool Capped = true;
        public int Slices = 16;
        public bool NoSharedVertices = true;

        public int startCapCenterIndex = -1;
        public int endCapCenterIndex = -1;

        public override MeshGenerator Generate()
        {
            startCapCenterIndex = endCapCenterIndex = -1;

            double tCurveLen = CurveUtils.ArcLength(Curve);
            // (a point given twice in a row has no tangent)
            var axis = new List<Vector3d>();
            foreach (Vector3d p in Axis) {
                if (axis.Count == 0 || axis[axis.Count - 1] != p)
                    axis.Add(p);
            }
            if (Axis.Length < 2)
                throw new ArgumentException("Curve3Curve3RevolveGenerator: the axis needs at least two points");
            SampledArcLengthParam pAxis = axis.Count > 1 ?
                new SampledArcLengthParam(axis, axis.Count) : new SampledArcLengthParam(Axis, Axis.Length);
            double tAxisLen = pAxis.ArcLength;
            double tScale = tAxisLen / tCurveLen;

            int nRings = Curve.Length;
            int nRingSize = (NoSharedVertices) ? Slices + 1 : Slices;
            int nCapVertices = (NoSharedVertices) ? Slices + 1 : 1;
            if (Capped == false)
                nCapVertices = 0;

            vertices = new VectorArray3d(nRingSize * nRings + 2 * nCapVertices);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);

            int nSpanTris = (nRings - 1) * (2 * Slices);
            int nCapTris = (Capped) ? 2 * Slices : 0;
            triangles = new IndexArray3i(nSpanTris + nCapTris);

            float fDelta = (float)((Math.PI * 2.0) / Slices);

            double tCur = 0;
            CurveSample s = pAxis.Sample(tCur);
            Frame3f f0 = new Frame3f((Vector3f)s.position, (Vector3f)s.tangent, 1);
            Frame3f fCur = f0;
            var origins = new Vector3d[nRings];
            var directions = new Vector3d[nRings];

            // generate tube
            for (int ri = 0; ri < nRings; ++ri) {

                if ( ri > 0 ) {
                    tCur += (Curve[ri] - Curve[ri - 1]).Length;
                    s = pAxis.Sample(tCur * tScale);
                    fCur.Origin = (Vector3f)s.position;
                    fCur.AlignAxis(1, (Vector3f)s.tangent);
                }

                Vector3d v_along = Curve[ri];
                Vector3f v_frame = fCur.ToFrameP((Vector3f)v_along);
                origins[ri] = fCur.Origin;
                directions[ri] = fCur.Y;
                float uv_along = (float)ri / (float)(nRings - 1);

                // generate vertices
                int nStartR = ri * nRingSize;
                for (int j = 0; j < nRingSize; ++j) {
                    float angle = (float)j * fDelta;

                    // [TODO] this is not efficient...use Matrix3f?
                    Vector3f v_rot = Quaternionf.AxisAngleR(Vector3f.AxisY, angle) * v_frame;
                    Vector3d v_new = fCur.FromFrameP(v_rot);
                    int k = nStartR + j;
                    vertices[k] = v_new;

                    float uv_around = (float)j / (float)Slices;
                    uv[k] = new Vector2f(uv_along, uv_around);
                }
            }


            // generate triangles
            int ti = 0;
            for (int ri = 0; ri < nRings - 1; ++ri) {
                int r0 = ri * nRingSize;
                int r1 = r0 + nRingSize;
                for (int k = 0; k < nRingSize - 1; ++k) {
                    triangles.Set(ti++, r0 + k, r0 + k + 1, r1 + k + 1, Clockwise);
                    triangles.Set(ti++, r0 + k, r1 + k + 1, r1 + k, Clockwise);
                }
                if (NoSharedVertices == false) {      // close disc if we went all the way
                    triangles.Set(ti++, r1 - 1, r0, r1, Clockwise);
                    triangles.Set(ti++, r1 - 1, r1, r1 + nRingSize - 1, Clockwise);
                }
            }



            if (Capped) {

                // find avg start loop size
                Vector3d vAvgStart = Vector3d.Zero, vAvgEnd = Vector3d.Zero;
                for (int k = 0; k < Slices; ++k) {
                    vAvgStart += vertices[k];
                    vAvgEnd += vertices[(nRings - 1) * nRingSize + k];
                }
                vAvgStart /= (double)Slices;
                vAvgEnd /= (double)Slices;

                Frame3f fStart = f0;
                fStart.Origin = (Vector3f)vAvgStart;
                Frame3f fEnd = fCur;
                fEnd.Origin = (Vector3f)vAvgEnd;
                Vector3f nStart = -f0.Y, nEnd = fCur.Y;



                // add endcap verts
                int nBottomC = nRings * nRingSize;
                vertices[nBottomC] = fStart.Origin;
                uv[nBottomC] = new Vector2f(0.5f, 0.5f);
                normals[nBottomC] = nStart;
                startCapCenterIndex = nBottomC;

                int nTopC = nBottomC + 1;
                vertices[nTopC] = fEnd.Origin;
                uv[nTopC] = new Vector2f(0.5f, 0.5f);
                normals[nTopC] = nEnd;
                endCapCenterIndex = nTopC;

                if (NoSharedVertices) {
                    // duplicate first loop and make a fan w/ bottom-center
                    int nExistingB = 0;
                    int nStartB = nTopC + 1;
                    for (int k = 0; k < Slices; ++k) {
                        vertices[nStartB + k] = vertices[nExistingB + k];
                        //uv[nStartB + k] = (Vector2f)Polygon.Vertices[k].Normalized;

                        float angle = (float)k * fDelta;
                        double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                        uv[nStartB + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));

                        normals[nStartB + k] = normals[nBottomC];
                    }
                    append_disc(Slices, nBottomC, nStartB, true, Clockwise, ref ti);

                    // duplicate second loop and make fan
                    int nExistingT = nRingSize * (nRings - 1);
                    int nStartT = nStartB + Slices;
                    for (int k = 0; k < Slices; ++k) {
                        vertices[nStartT + k] = vertices[nExistingT + k];
                        //uv[nStartT + k] = (Vector2f)Polygon.Vertices[k].Normalized;

                        float angle = (float)k * fDelta;
                        double cosa = Math.Cos(angle), sina = Math.Sin(angle);
                        uv[nStartT + k] = new Vector2f(0.5f * (1.0f + cosa), 0.5f * (1 + sina));


                        normals[nStartT + k] = normals[nTopC];
                    }
                    append_disc(Slices, nTopC, nStartT, true, !Clockwise, ref ti);

                } else {
                    append_disc(Slices, nBottomC, 0, true, Clockwise, ref ti);
                    append_disc(Slices, nTopC, nRingSize * (nRings - 1), true, !Clockwise, ref ti);
                }
            }

            RevolveSurface.Finish(this, Curve, Slices, nRingSize, origins, directions, startCapCenterIndex);
            return this;
        }


    }


    // normals and orientation of a revolved surface, from its vertices: ring ri turns about the line through origins[ri]
    // along directions[ri]
    static class RevolveSurface
    {
        public static void Finish(MeshGenerator gen, Vector3d[] curve, int slices, int ringSize,
            Vector3d[] origins, Vector3d[] directions, int startCenter)
        {
            VectorArray3d v = gen.vertices;
            int rings = curve.Length;
            double extent = 0, magnitude = 0;
            for (int k = 0; k < rings * ringSize; ++k) {
                extent = Math.Max(extent, v[k].Distance(origins[0]));
                magnitude = Math.Max(magnitude, v[k].MaxAbs);
            }

            // the volume enclosed by the side and a disc over each end, with the triangles as built above
            double volume = 0, area = 0;
            Vector3d o = origins[0], first = Vector3d.Zero, last = Vector3d.Zero;
            for (int j = 0; j < slices; ++j) {
                first += v[j];
                last += v[(rings - 1) * ringSize + j];
            }
            first /= slices;
            last /= slices;
            Func<Vector3d, Vector3d, Vector3d, double> part = (a, b, c) => (a - o).Dot((b - o).Cross(c - o)) / 6;
            for (int j = 0; j < slices; ++j) {
                int j1 = (j + 1) % ringSize;
                for (int ri = 0; ri < rings - 1; ++ri) {
                    int r0 = ri * ringSize, r1 = r0 + ringSize;
                    volume += part(v[r0 + j], v[r0 + j1], v[r1 + j1]) + part(v[r0 + j], v[r1 + j1], v[r1 + j]);
                    area += v[r0 + j].Distance(v[r1 + j1]) * (v[r0 + j].Distance(v[r0 + j1]) + v[r1 + j].Distance(v[r1 + j1]));
                }
                volume += part(first, v[j1], v[j]);
                int end = (rings - 1) * ringSize;
                volume += part(last, v[end + j], v[end + j1]);
            }
            // (a flat surface has none: what is left of it is the rounding of positions worked out in float)
            bool inward = volume < -1e-6 * magnitude * area;
            if (inward) {
                for (int t = 0; t < gen.triangles.Count; ++t) {
                    Index3i tri = gen.triangles[t];
                    gen.triangles.Set(t, tri.a, tri.c, tri.b);
                }
            }
            float sign = inward ? -1 : 1;

            bool loop = curve.Length > 2 && curve[0] == curve[curve.Length - 1];
            // (positions are worked out in float, so what counts as on the axis follows the coordinates too)
            double on_axis = 1e-5 * Math.Max(extent, magnitude);
            for (int ri = 0; ri < rings; ++ri) {
                int before = ri > 0 ? ri - 1 : (loop ? rings - 2 : 0);
                int after = ri < rings - 1 ? ri + 1 : (loop ? 1 : ri);
                Vector3d axis = directions[ri].Normalized;
                for (int j = 0; j < ringSize; ++j) {
                    int k = ri * ringSize + j;
                    Vector3d radial = off_axis(v[k], origins[ri], axis);
                    // on the axis the neighbor on the profile says which way the meridian plane lies
                    if (radial.Length <= on_axis)
                        radial = off_axis(v[after * ringSize + j], origins[ri], axis);
                    if (radial.Length <= on_axis)
                        radial = off_axis(v[before * ringSize + j], origins[ri], axis);
                    Vector3d along = v[after * ringSize + j] - v[before * ringSize + j];
                    Vector3d n = axis.Cross(radial.Normalized).Cross(along.Normalized);
                    if (n.Length <= 1e-6)
                        n = radial;
                    gen.normals[k] = sign * (Vector3f)n.Normalized;
                }
            }

            // the caps, their centers and the copies of the end rings that they have of their own
            if (startCenter >= 0) {
                for (int k = rings * ringSize; k < gen.normals.Count; ++k)
                    gen.normals[k] = sign * gen.normals[k];
            }
        }


        static Vector3d off_axis(Vector3d p, Vector3d origin, Vector3d axis)
        {
            Vector3d d = p - origin;
            return d - axis * d.Dot(axis);
        }
    }

}
