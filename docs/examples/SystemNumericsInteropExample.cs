using System;
using g3;
#if NET8_0_OR_GREATER
using System.Numerics;
#endif

namespace g3.Examples
{
    /// <summary>
    /// Interoperability with <c>System.Numerics</c> on .NET 8+: UTM origin-offset vector conversion,
    /// plane sign-convention alignment (<c>D = -Constant</c>), row- vs. column-vector frame/matrix transforms,
    /// and zero-copy <see cref="Span{T}"/> views.
    /// </summary>
    public static class SystemNumericsInteropExample
    {
#if NET8_0_OR_GREATER
        /// <summary>Summary returned by <see cref="Run"/> for verification in <c>DocExamplesTests</c>.</summary>
        public readonly struct Summary
        {
            public readonly Vector3d UtmExpected;
            public readonly Vector3d UtmRoundTripped;
            public readonly double DirectFloatError;
            public readonly double OffsetFloatError;
            public readonly float PlaneDotCoordinate;
            public readonly float PlaneG3Distance;
            public readonly Vector3 FrameTransformedByMatrix4x4;
            public readonly Vector3d FrameTransformedByG3;
            public readonly Vector3f SpanMutatedVertex;

            public Summary(
                Vector3d utmExpected,
                Vector3d utmRoundTripped,
                double directFloatError,
                double offsetFloatError,
                float planeDotCoordinate,
                float planeG3Distance,
                Vector3 frameTransformedByMatrix4x4,
                Vector3d frameTransformedByG3,
                Vector3f spanMutatedVertex)
            {
                UtmExpected = utmExpected;
                UtmRoundTripped = utmRoundTripped;
                DirectFloatError = directFloatError;
                OffsetFloatError = offsetFloatError;
                PlaneDotCoordinate = planeDotCoordinate;
                PlaneG3Distance = planeG3Distance;
                FrameTransformedByMatrix4x4 = frameTransformedByMatrix4x4;
                FrameTransformedByG3 = frameTransformedByG3;
                SpanMutatedVertex = spanMutatedVertex;
            }
        }

        /// <summary>Demonstrates System.Numerics conversions, origin offsets, planes, frames, and zero-copy spans.</summary>
        public static Summary Run()
        {
            // 1. Shift large (UTM) coordinates in double precision before narrowing to float32.
            Vector3d utmPoint = new Vector3d(1e8 + 0.125, 2e8 - 0.375, 512.625);
            Vector3d utmOrigin = new Vector3d(1e8, 2e8, 500.0);

            Vector3d directBack = utmPoint.ToNumerics().ToG3Double();
            Vector3d offsetBack = utmPoint.ToNumerics(utmOrigin).ToG3Double(utmOrigin);

            // 2. Plane sign convention: g3 stores Dot(Normal, P) - Constant = 0; System.Numerics stores + D = 0.
            Vector3f normal = new Vector3f(2f, -3f, 6f).Normalized;
            Plane3f g3Plane = new Plane3f(normal, 5.25f);
            Plane numPlane = g3Plane.ToNumerics();
            Vector3f probe = new Vector3f(1f, 2f, -1f);
            float g3Dist = g3Plane.DistanceTo(probe);
            float numDist = Plane.DotCoordinate(numPlane, probe.ToNumerics());

            // 3. Frame3f -> Matrix4x4 transposes the 3x3 basis into row-vector layout with Origin in M41..M43.
            Quaternionf rot = new Quaternionf(1f, 2f, -1f, 4f).Normalized;
            Frame3f frame = new Frame3f(new Vector3f(10f, -4f, 6f), rot);
            Vector3f localPt = new Vector3f(1.5f, -2.0f, 3.0f);
            Vector3 numTransformed = Vector3.Transform(localPt.ToNumerics(), frame.ToMatrix4x4());
            Vector3d g3Transformed = frame.FromFrameP((Vector3d)localPt);

            // 4. Zero-copy Span<Vector3f> -> Span<System.Numerics.Vector3> view mutates the backing array in place.
            Vector3f[] vertices = new[] { new Vector3f(1f, 2f, 3f), new Vector3f(4f, 5f, 6f) };
            Span<Vector3> simdView = vertices.AsSpan().AsNumericsSpan();
            simdView[1] += new Vector3(10f, 20f, 30f);

            return new Summary(
                utmPoint,
                offsetBack,
                utmPoint.Distance(directBack),
                utmPoint.Distance(offsetBack),
                numDist,
                g3Dist,
                numTransformed,
                g3Transformed,
                vertices[1]);
        }
#endif
    }
}
