using System;
using System.Collections.Generic;
using System.IO;

namespace g3
{
    /// <summary>
    /// A transform of the plane. Segment2d, Circle2d, Ellipse2d and EllipseArc2d take the results of TransformN and TransformScalar for
    /// their directions and sizes, so a self-written transform has to keep shapes near such a curve. Scales that differ in x and y
    /// are known to these curves only from a TransformSequence2 that holds no self-written transform.
    /// </summary>
    public interface ITransform2
    {
        Vector2d TransformP(Vector2d p);
        Vector2d TransformN(Vector2d n);
        double TransformScalar(double s);
    }


    /// <summary>
    /// The linear part of a TransformSequence2: what it does to directions and lengths. Of a self-written ITransform2, also inside a
    /// sequence, only the methods are known: IsSimilarity is true then, and TransformN() and TransformScalar() are taken as they are.
    /// </summary>
    internal readonly struct LinearTransform2
    {
        readonly Vector2d axisX, axisY;     // the images of (1,0) and (0,1)
        readonly bool known;

        /// <summary>
        /// The transform keeps shapes: it only moves, turns, mirrors and scales by the same factor in all directions (up to 1.2e-7 of that
        /// factor)
        /// </summary>
        public readonly bool IsSimilarity;

        public LinearTransform2(ITransform2 xform)
        {
            axisX = Vector2d.AxisX;
            axisY = Vector2d.AxisY;
            known = xform is TransformSequence2 sequence && sequence.TransformLinear(ref axisX) && sequence.TransformLinear(ref axisY);
            double x = axisX.Length, y = axisY.Length, scale = Math.Max(x, y);
            // (written so that NaN counts as a similarity and goes on into the result)
            IsSimilarity = known == false
                || !(Math.Abs(x - y) > MathUtil.Epsilonf * scale || Math.Abs(axisX.Dot(axisY)) > MathUtil.Epsilonf * scale * scale);
        }

        /// <summary> Everything ends on one line, eg a scale of 0 in x. (After a turn the rounding leaves a width of about 1e-17.) </summary>
        public bool IsFlat {
            get {
                double scale = Math.Max(axisX.Length, axisY.Length);
                return known && Math.Abs(axisX.x * axisY.y - axisX.y * axisY.x) <= 1e-14 * scale * scale;
            }
        }

        public Vector2d Transform(Vector2d v)
        {
            return v.x * axisX + v.y * axisY;
        }

        /// <summary>
        /// A length under a similarity. TransformScalar() is wrong if the similarity is made of parts that are none, eg twice (scale by (2,1),
        /// turn by 90 degrees): it uses the x scale of each part.
        /// </summary>
        public double TransformLength(ITransform2 xform, double length)
        {
            double s = xform.TransformScalar(length);
            if (known == false)
                return s;
            double exact = Math.Max(axisX.Length, axisY.Length) * length;
            return Math.Abs(s - exact) > 1e-6 * Math.Abs(exact) ? exact : s;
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
        /// Apply the linear part of the transforms to a vector, with its length. False if a transform that is not a TransformSequence2 was
        /// appended: its linear part is not known.
        /// </summary>
        internal bool TransformLinear(ref Vector2d v)
        {
            foreach (XForm op in Operations) {
                switch (op.type) {
                    case XFormType.Translation:
                        break;

                    case XFormType.Rotation:
                    case XFormType.RotateAroundPoint:
                        v = op.Rotation * v;
                        break;

                    case XFormType.Scale:
                    case XFormType.ScaleAroundPoint:
                        v *= op.Scale;
                        break;

                    case XFormType.NestedITransform2:
                        if (!(op.xform is TransformSequence2 nested) || nested.TransformLinear(ref v) == false)
                            return false;
                        break;

                    default:
                        throw new NotImplementedException("TransformSequence.TransformLinear: unhandled type!");
                }
            }
            return true;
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
