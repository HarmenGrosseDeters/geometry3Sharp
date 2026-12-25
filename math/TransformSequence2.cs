using System;
using System.Collections.Generic;
using System.IO;

namespace g3
{
    public interface ITransform2
    {
        Vector2d TransformP(Vector2d p);
        Vector2d TransformN(Vector2d n);
        double TransformScalar(double s);
    }


    /// <summary>
    /// The linear part of an ITransform2 at a curve: the images of the two axis directions, with their lengths.
    /// </summary>
    internal readonly struct LinearTransform2
    {
        public readonly Vector2d AxisX, AxisY;

        /// <summary>
        /// The transform keeps shapes: it only moves, turns, mirrors and scales by the same factor in all directions (up to 1e-6 of that
        /// factor). Also true for a curve of size 0: a point stays a point.
        /// </summary>
        public readonly bool IsSimilarity;

        // the same factor in all directions, measured near and far; far is NaN if the transform is not affine
        readonly double scale, farScale, rounding;

        /// <summary> For a curve of this size at this place </summary>
        public LinearTransform2(ITransform2 xform, Vector2d center, double size)
        {
            // Measure over the size of the curve (or 1/4096 of the coordinates, if that is longer: their rounding, also in a transform that
            // calculates in float). A transform need not be affine, eg a map correction.
            Vector2d moved = xform.TransformP(center);
            double coordinates = Math.Max(Math.Max(Math.Abs(center.x), Math.Abs(center.y)), Math.Max(Math.Abs(moved.x), Math.Abs(moved.y)));
            size = Math.Abs(size);
            double step = Math.Max(size, coordinates / 4096);
            measure(xform, center, moved, step, out AxisX, out AxisY);
            scale = Math.Max(AxisX.Length, AxisY.Length);
            rounding = 16 * MathUtil.Epsilon * coordinates / step;

            // Rounding can make this look like a stretch: if the transform calculates in float, goes through large coordinates on the way, or
            // scales down and then moves far. An affine transform shows its true factors over a long distance; it is one if both agree but
            // for the rounding. So a stretch that is only local is not seen if it is below 1e-3, or 3e-3 for small curves far out.
            measure(xform, center, moved, (1 << 20) * Math.Max(size, coordinates), out Vector2d farX, out Vector2d farY);
            farScale = Math.Max(farX.Length, farY.Length);
            double tolerance = 1e-3 * farScale + 4 * MathUtil.Epsilonf * coordinates / step;
            if (!(farX.Distance(AxisX) <= tolerance && farY.Distance(AxisY) <= tolerance))
                farScale = double.NaN;

            IsSimilarity = size == 0 || is_similarity(AxisX, AxisY) || (double.IsNaN(farScale) == false && is_similarity(farX, farY));
        }

        static void measure(ITransform2 xform, Vector2d center, Vector2d moved, double step, out Vector2d x, out Vector2d y)
        {
            x = (xform.TransformP(new Vector2d(center.x + step, center.y)) - moved) / step;
            y = (xform.TransformP(new Vector2d(center.x, center.y + step)) - moved) / step;
        }

        // (written so that NaN, from a transform that is not finite, counts as a similarity and goes on into the result)
        static bool is_similarity(Vector2d axisX, Vector2d axisY)
        {
            double x = axisX.Length, y = axisY.Length, scale = Math.Max(x, y);
            return !(Math.Abs(x - y) > 1e-6 * scale || Math.Abs(axisX.Dot(axisY)) > 1e-6 * scale * scale);
        }

        public Vector2d Transform(Vector2d v)
        {
            return v.x * AxisX + v.y * AxisY;
        }

        /// <summary>
        /// A length under a similarity. TransformScalar() is wrong if the similarity is made of parts that are none, eg twice (scale by (2,1),
        /// turn by 90 degrees): it uses the x scale of each part.
        /// </summary>
        public double TransformLength(ITransform2 xform, double length)
        {
            double s = xform.TransformScalar(length), near = scale * length, far = farScale * length;
            return Math.Abs(s - near) > 1e-6 * Math.Abs(near) + rounding * Math.Abs(length) && !(Math.Abs(s - far) <= 1e-6 * Math.Abs(far)) ? near : s;
        }
    }



    /// <summary>
    /// TransformSequence stores an ordered list of basic transformations.
    /// This can be useful if you need to construct some modifications and want
    /// to use the same set later. For example, if you have a hierarchy of objects
    /// with relative transformations and want to "save" the nested transform sequence
    /// without having to hold references to the original objects.
    /// 
    /// Use the Append() functions to add different transform types, and the TransformX()
    /// to apply the sequence
    /// </summary>
    public class TransformSequence2 : ITransform2
    {
        enum XFormType
        {
            Translation = 0,
            Rotation = 1,
            RotateAroundPoint = 2,
            Scale = 3,
            ScaleAroundPoint = 4,

            NestedITransform2 = 10
        }

        struct XForm
        {
            public XFormType type;
            public Vector2dTuple2 data;
            public object xform;

            // may need to update these to handle other types...
            public Vector2d Translation {
                get { return data.V0; }
            }
            public Vector2d Scale {
                get { return data.V0; }
            }
            public Matrix2d Rotation {
                get { return new Matrix2d(data.V0.x); }
            }
            public Vector2d RotateOrigin {
                get { return data.V1; }
            }

            public bool ScaleIsUniform {
                // compare the two scale factors (data.V1 is the pivot of ScaleAroundPoint); a mirror image (-s,s) is uniform too
                get { return Math.Abs(Math.Abs(data.V0.x) - Math.Abs(data.V0.y)) < MathUtil.Epsilonf; }
            }

            public ITransform2 NestedITransform2 {
                get { return xform as ITransform2; }
            }
        }

        List<XForm> Operations;



        public TransformSequence2()
        {
            Operations = new List<XForm>();
        }

        public TransformSequence2(TransformSequence2 copy)
        {
            Operations = new List<XForm>(copy.Operations);
        }



        public TransformSequence2 Translation(Vector2d dv)
        {
            Operations.Add(new XForm() {
                type = XFormType.Translation,
                data = new Vector2dTuple2(dv, Vector2d.Zero)
            });
            return this;
        }
        public TransformSequence2 Translation(double dx, double dy)
        {
            Operations.Add(new XForm() {
                type = XFormType.Translation,
                data = new Vector2dTuple2(new Vector2d(dx,dy), Vector2d.Zero)
            });
            return this;
        }

        public TransformSequence2 RotationRad(double angle)
        {
            Operations.Add(new XForm() {
                type = XFormType.Rotation,
                data = new Vector2dTuple2(new Vector2d(angle, 0), Vector2d.Zero)
            });
            return this;
        }
        public TransformSequence2 RotationDeg(double angle) {
            return RotationRad(angle * MathUtil.Deg2Rad);
        }


        public TransformSequence2 RotationRad(double angle, Vector2d aroundPt)
        {
            Operations.Add(new XForm() {
                type = XFormType.RotateAroundPoint,
                data = new Vector2dTuple2(new Vector2d(angle, 0), aroundPt)
            });
            return this;
        }
        public TransformSequence2 RotationDeg(double angle, Vector2d aroundPt) {
            return RotationRad(angle * MathUtil.Deg2Rad, aroundPt);
        }

        public TransformSequence2 Scale(Vector2d s)
        {
            Operations.Add(new XForm() {
                type = XFormType.Scale,
                data = new Vector2dTuple2(s, Vector2d.Zero)
            });
            return this;
        }

        public TransformSequence2 Scale(Vector2d s, Vector2d aroundPt)
        {
            Operations.Add(new XForm() {
                type = XFormType.ScaleAroundPoint,
                data = new Vector2dTuple2(s, aroundPt)
            });
            return this;
        }

        /// <summary>
        /// Apply t2 after the transforms so far. Of a TransformSequence2 the present transforms are copied: later changes of it have no
        /// effect here. Any other ITransform2 is held by reference.
        /// </summary>
        public TransformSequence2 Append(ITransform2 t2)
        {
            Operations.Add(new XForm() {
                type = XFormType.NestedITransform2,
                xform = (t2 is TransformSequence2 sequence) ? new TransformSequence2(sequence) : t2
            });
            return this;
        }



        /// <summary>
        /// Apply transforms to point
        /// </summary>
        public Vector2d TransformP(Vector2d p)
        {
            int N = Operations.Count;
            for ( int i = 0; i < N; ++i ) {
                switch ( Operations[i].type ) {
                    case XFormType.Translation:
                        p += Operations[i].Translation;
                        break;

                    case XFormType.Rotation:
                        p = Operations[i].Rotation * p;
                        break;

                    case XFormType.RotateAroundPoint:
                        p -= Operations[i].RotateOrigin;
                        p = Operations[i].Rotation * p;
                        p += Operations[i].RotateOrigin;
                        break;

                    case XFormType.Scale:
                        p *= Operations[i].Scale;
                        break;

                    case XFormType.ScaleAroundPoint:
                        p -= Operations[i].RotateOrigin;
                        p *= Operations[i].Scale;
                        p += Operations[i].RotateOrigin;
                        break;

                    case XFormType.NestedITransform2:
                        p = Operations[i].NestedITransform2.TransformP(p);
                        break;

                    default:
                        throw new NotImplementedException("TransformSequence.TransformP: unhandled type!");
                }
            }

            return p;
        }



        /// <summary>
        /// Apply transforms to normalized vector
        /// </summary>
        public Vector2d TransformN(Vector2d n)
        {
            int N = Operations.Count;
            for (int i = 0; i < N; ++i) {
                switch (Operations[i].type) {
                    case XFormType.Translation:
                        break;

                    case XFormType.Rotation:
                        n= Operations[i].Rotation * n;
                        break;

                    case XFormType.RotateAroundPoint:
                        n = Operations[i].Rotation * n;
                        break;

                    case XFormType.Scale:
                        Util.gDevAssert(Operations[i].ScaleIsUniform);
                        n *= Operations[i].Scale;
                        break;

                    case XFormType.ScaleAroundPoint:
                        Util.gDevAssert(Operations[i].ScaleIsUniform);
                        n *= Operations[i].Scale;
                        break;

                    case XFormType.NestedITransform2:
                        n = Operations[i].NestedITransform2.TransformN(n);
                        break;

                    default:
                        throw new NotImplementedException("TransformSequence.TransformN: unhandled type!");
                }
            }

            // a direction stays a unit vector; the scale goes into TransformScalar() (scaling the direction
            // too made a segment grow with the square of the scale)
            n.Normalize();
            return n;
        }





        /// <summary>
        /// Apply transforms to scalar dimension, eg a length or radius. Only for scales that are the same in x and y (the x scale is used;
        /// the Transform() of the curves handles other scales). It keeps its sign: a negative scale (a mirror image or
        /// a half turn) changes points and directions, not the size.
        /// </summary>
        public double TransformScalar(double s)
        {
            int N = Operations.Count;
            for (int i = 0; i < N; ++i) {
                switch (Operations[i].type) {
                    case XFormType.Translation:
                        break;

                    case XFormType.Rotation:
                        break;

                    case XFormType.RotateAroundPoint:
                        break;

                    case XFormType.Scale:
                        Util.gDevAssert(Operations[i].ScaleIsUniform);
                        s *= Math.Abs(Operations[i].Scale.x);
                        break;

                    case XFormType.ScaleAroundPoint:
                        Util.gDevAssert(Operations[i].ScaleIsUniform);
                        s *= Math.Abs(Operations[i].Scale.x);
                        break;

                    case XFormType.NestedITransform2:
                        s = Operations[i].NestedITransform2.TransformScalar(s);
                        break;

                    default:
                        throw new NotImplementedException("TransformSequence.TransformScalar: unhandled type!");
                }
            }

            return s;
        }





        // [RMS] need to store nested sequence?
        //public void Store(BinaryWriter writer)
        //{
        //    writer.Write((int)1);      // version number

        //    writer.Write((int)Operations.Count);
        //    for ( int i = 0; i < Operations.Count; ++i ) {
        //        writer.Write((int)Operations[i].type);
        //        gSerialization.Store(Operations[i].data.V0, writer);
        //        gSerialization.Store(Operations[i].data.V1, writer);
        //    }
        //}

        //public void Restore(BinaryReader reader)
        //{
        //    int version = reader.ReadInt32();
        //    if (version != 1)
        //        throw new Exception("TransformSequence.Restore: unknown version number!");

        //    int N = reader.ReadInt32();
        //    Operations = new List<XForm>();
        //    for ( int i = 0; i < N; ++i ) {
        //        int type = reader.ReadInt32();
        //        XForm x = new XForm() { type = (XFormType)type };
        //        gSerialization.Restore(ref x.data.V0, reader);
        //        gSerialization.Restore(ref x.data.V1, reader);
        //        Operations.Add(x);
        //    }
        //}



    }
}
