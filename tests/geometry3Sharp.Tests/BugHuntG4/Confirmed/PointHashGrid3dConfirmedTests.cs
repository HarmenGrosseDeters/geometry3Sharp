using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class PointHashGrid3dConfirmedTests
    {
        private sealed class ThrowingKey : IEquatable<ThrowingKey>
        {
            public readonly int Id;
            public bool ThrowOnEquals;

            public ThrowingKey(int id)
            {
                Id = id;
            }

            public bool Equals(ThrowingKey other)
            {
                if (ThrowOnEquals || (other != null && other.ThrowOnEquals))
                    throw new InvalidOperationException("Simulated Equals failure");
                return other != null && Id == other.Id;
            }

            public override bool Equals(object obj)
            {
                return Equals(obj as ThrowingKey);
            }

            public override int GetHashCode()
            {
                return Id;
            }
        }

        private static double SafeEuclideanDistance(Vector3d a, Vector3d b)
        {
            double dx = Math.Abs(a.x - b.x);
            double dy = Math.Abs(a.y - b.y);
            double dz = Math.Abs(a.z - b.z);
            double m = Math.Max(dx, Math.Max(dy, dz));
            if (m == 0.0 || double.IsInfinity(m) || double.IsNaN(m))
                return m;
            double sx = dx / m;
            double sy = dy / m;
            double sz = dz / m;
            return m * Math.Sqrt(sx * sx + sy * sy + sz * sz);
        }

        // spatial/PointHashGrid3d.cs:194-209 (remove_point): SpinLock.Enter has no try/finally around
        // values.Remove(value). If T.Equals throws during RemovePoint, spinlock.Exit() is skipped and the
        // lock remains permanently held, causing LockRecursionException on subsequent thread-safe calls.
        [Fact]
        public void S01_RemovePoint_ThrowingEquals_LeaksSpinLock()
        {
            ThrowingKey invalid = new ThrowingKey(-1);
            PointHashGrid3d<ThrowingKey> grid = new PointHashGrid3d<ThrowingKey>(1.0, invalid);
            ThrowingKey a = new ThrowingKey(1);
            ThrowingKey probe = new ThrowingKey(2);
            ThrowingKey c = new ThrowingKey(3);
            Vector3d p0 = new Vector3d(0.25, 0.25, 0.25);

            grid.InsertPoint(a, p0);
            a.ThrowOnEquals = true;
            Assert.Throws<InvalidOperationException>(() => grid.RemovePoint(probe, p0));
            a.ThrowOnEquals = false;

            // Subsequent thread-safe operations on the grid must still succeed.
            grid.InsertPoint(c, new Vector3d(2.0, 0.0, 0.0));
            Assert.True(grid.RemovePoint(a, p0));
            Assert.True(grid.RemovePoint(c, new Vector3d(2.0, 0.0, 0.0)));
        }

        // spatial/PointHashGrid3d.cs:96-106 & 194-209 (UpdatePoint -> remove_point): throwing T.Equals
        // inside remove_point skips spinlock.Exit(), permanently wedging the grid's SpinLock.
        [Fact]
        public void S02_UpdatePoint_ThrowingEquals_LeaksSpinLock()
        {
            ThrowingKey invalid = new ThrowingKey(-1);
            PointHashGrid3d<ThrowingKey> grid = new PointHashGrid3d<ThrowingKey>(1.0, invalid);
            ThrowingKey a = new ThrowingKey(1);
            ThrowingKey probe = new ThrowingKey(2);
            ThrowingKey c = new ThrowingKey(3);
            Vector3d p0 = new Vector3d(0.25, 0.25, 0.25);
            Vector3d p1 = new Vector3d(5.25, 0.25, 0.25);

            grid.InsertPoint(a, p0);
            a.ThrowOnEquals = true;
            Assert.Throws<InvalidOperationException>(() => grid.UpdatePoint(probe, p0, p1));
            a.ThrowOnEquals = false;

            // Subsequent thread-safe operations on the grid must still succeed.
            grid.InsertPoint(c, p1);
            Assert.True(grid.RemovePoint(c, p1));
            Assert.True(grid.RemovePoint(a, p0));
        }

        // spatial/PointHashGrid3d.cs:136,148 (FindNearestInRadius): min_dist is initialized to double.MaxValue
        // and updated only when dist < radius && dist < min_dist. With radius == double.PositiveInfinity
        // (explicitly supported by spatial/HashGridCells.cs), a finite point at Euclidean distance double.MaxValue
        // satisfies dist < radius strictly, yet is silently missed and InvalidValue is returned.
        [Fact]
        public void S07_FindNearestInRadius_InfiniteRadius_MissesPointAtMaxValueDistance()
        {
            PointHashGrid3d<int> grid = new PointHashGrid3d<int>(1.0, -1);
            Vector3d pt = new Vector3d(double.MaxValue, 0.0, 0.0);
            Vector3d query = Vector3d.Zero;
            grid.InsertPoint(1, pt);

            KeyValuePair<int, double> found = grid.FindNearestInRadius(
                query,
                double.PositiveInfinity,
                id => SafeEuclideanDistance(query, pt));

            Assert.Equal(1, found.Key);
            Assert.Equal(double.MaxValue, found.Value);
        }
    }
}
