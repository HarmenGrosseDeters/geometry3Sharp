using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// One instance of an intersection query used for several inputs: every public output is that of a new instance, also after a query
    /// that finds nothing or is invalid (IntrLine2Line2 kept Quantity and Point of the query before, #3916, B83)
    /// </summary>
    public class IntersectionReuseTests
    {
        static readonly Triangle2d tri2 = new Triangle2d(new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(0, 2));
        static readonly Triangle3d tri3 = new Triangle3d(Vector3d.Zero, new Vector3d(2, 0, 0), new Vector3d(0, 2, 0));
        static readonly Vector3d inside = new Vector3d(0.5, 0.5, 0);

        // the lines, segments and rays: through the object, along its side, past it, far away, and invalid (no direction, not finite)
        static readonly (Vector3d o, Vector3d d)[] lines = {
            (inside - Vector3d.AxisX, Vector3d.AxisX), (inside - 3 * Vector3d.AxisZ, Vector3d.AxisZ), (Vector3d.Zero, Vector3d.AxisX), (new Vector3d(0, 7, 0), Vector3d.AxisX),
            (inside, Vector3d.AxisY), (inside - 2 * Vector3d.AxisY, Vector3d.AxisY), (50 * Vector3d.One, Vector3d.AxisZ), (Vector3d.Zero, Vector3d.Zero), (new Vector3d(double.NaN, 0, 0), Vector3d.AxisX) };

        public static IEnumerable<object[]> Classes()
        {
            IEnumerable<object> L2 = lines.Select(l => (object)new Line2d(l.o.xy, l.d.xy)), S2 = lines.Select(l => (object)new Segment2d(l.o.xy, l.d.xy, 1));
            IEnumerable<object> L3 = lines.Select(l => (object)new Line3d(l.o, l.d)), S3 = lines.Select(l => (object)new Segment3d(l.o, l.d, 3)), R3 = lines.Select(l => (object)new Ray3d(l.o, l.d, true));
            object[] T3 = { new Triangle3d(inside - Vector3d.AxisZ, inside + Vector3d.AxisZ, inside + 5 * Vector3d.AxisX), new Triangle3d(new Vector3d(0.1, 0.1, 0), new Vector3d(1, 0.1, 0), new Vector3d(0.1, 1, 0)),
                new Triangle3d(new Vector3d(0, 0, 5), new Vector3d(2, 0, 5), new Vector3d(0, 2, 5)), new Triangle3d(Vector3d.Zero, Vector3d.AxisZ, new Vector3d(0, -1, 1)) };
            var box = new Box3d(inside, Vector3d.One); var aab = new AxisAlignedBox3d(inside, 1);
            object[] C(string property, IEnumerable<object> inputs, Func<object, object> make) => new object[] { make(inputs.First()).GetType().Name, property, inputs.ToArray(), make };
            yield return C("Line1", L2, l => new IntrLine2Line2((Line2d)l, new Line2d(inside.xy, Vector2d.AxisX)));
            yield return C("Line", L2, l => new IntrLine2Segment2((Line2d)l, new Segment2d(inside.xy, Vector2d.AxisX, 2)));
            yield return C("Segment1", S2, s => new IntrSegment2Segment2((Segment2d)s, new Segment2d(inside.xy, Vector2d.AxisX, 2)));
            yield return C("Line", L2, l => new IntrLine2Triangle2((Line2d)l, tri2));
            yield return C("Segment", S2, s => new IntrSegment2Triangle2((Segment2d)s, tri2));
            yield return C("Line", L3, l => new IntrLine3Box3((Line3d)l, box));
            yield return C("Line", L3, l => new IntrLine3AxisAlignedBox3((Line3d)l, aab));
            yield return C("Segment", S3, s => new IntrSegment3Box3((Segment3d)s, box, true));
            yield return C("Segment", S3, s => new IntrSegment3Box3((Segment3d)s, box, false));
            yield return C("Ray", R3, r => new IntrRay3Box3((Ray3d)r, box));
            yield return C("Ray", R3, r => new IntrRay3AxisAlignedBox3((Ray3d)r, aab));
            yield return C("Ray", R3.Take(7), r => new IntrRay3Triangle3((Ray3d)r, tri3));
            yield return C("Triangle1", T3, t => new IntrTriangle3Triangle3(tri3, (Triangle3d)t) { ReportCoplanarIntersection = true });
        }

        [Theory]
        [MemberData(nameof(Classes))]
        public void EveryOutput_IsThatOfANewInstance(string name, string property, object[] inputs, Func<object, object> make)
        {
            Type type = make(inputs[0]).GetType();
            MethodInfo find = type.GetMethod("Find", Type.EmptyTypes);
            FieldInfo[] outputs = type.GetFields(BindingFlags.Public | BindingFlags.Instance);
            Assert.Contains(outputs, f => f.Name == "Quantity");
            string State(object q) => string.Join("; ", outputs.Select(f => f.Name + " = " + Text(f.GetValue(q))));
            var results = new HashSet<string>();
            foreach (object first in inputs)
                foreach (object second in inputs) {
                    object fresh = make(second), reused = make(first);
                    find.Invoke(fresh, null);
                    find.Invoke(reused, null);
                    type.GetProperty(property).SetValue(reused, second);
                    Assert.Equal(find.Invoke(fresh, null), find.Invoke(reused, null));
                    Assert.True(State(fresh) == State(reused), $"{name}, {first} and then {second}:\n{State(reused)}\ninstead of\n{State(fresh)}");
                    results.Add(type.GetField("Result").GetValue(fresh).ToString());
                }
            Assert.True(results.Contains("Intersects") && results.Contains("NoIntersection"), string.Join(", ", results));
        }

        static string Text(object v)
        {
            if (v is Vector3d[] a) return string.Join(" ", a.Select(p => Text(p)));
            if (v is Vector3dTuple3 t) return Text(t.V0) + " " + Text(t.V1) + " " + Text(t.V2);
            if (v is Vector3d p3) return $"({p3.x:R} {p3.y:R} {p3.z:R})";
            if (v is Vector2d p2) return $"({p2.x:R} {p2.y:R})";
            return v == null ? "null" : v is double d ? d.ToString("R") : v.ToString();
        }
    }
}
