using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class DynamicPriorityQueueConfirmedTests
    {
        private sealed class TestNode : DynamicPriorityQueueNode
        {
            public int Id;
            public TestNode(int id) { Id = id; }
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: Enqueue(node, float.NaN) is silently accepted (even with EnableDebugChecks = true),
        /// and move_up breaks only on (parent.priority &lt; node.priority), which is false for NaN in both directions.
        /// Inserting a finite priority (500) under a NaN parent swaps 500 above NaN and above finite sibling 10,
        /// leaving the heap corrupted (IsValidQueue() == false, FirstPriority == 500, and Dequeue() returning 500 before 10)
        /// even after the NaN node is removed.
        /// Passes under any sound NaN policy (rejecting NaN with ArgumentException, or ordering NaN consistently).
        /// </summary>
        [Fact]
        public void Enqueue_NaN_DoesNotCorruptHeapOrderOfFiniteNodes()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            var a = new TestNode(1);
            var b = new TestNode(2);
            var c = new TestNode(3);

            q.Enqueue(a, 10.0f);

            bool acceptedNaN = true;
            try {
                q.Enqueue(b, float.NaN);
            } catch (ArgumentException) {
                acceptedNaN = false;
            }

            q.Enqueue(c, 500.0f);

            if (acceptedNaN)
                q.Remove(b);

            Assert.True(q.IsValidQueue(), "Queue containing only finite nodes {10, 500} must satisfy the min-heap invariant.");
            Assert.Equal(10.0f, q.FirstPriority);
            Assert.Same(a, q.Dequeue());
            Assert.Same(c, q.Dequeue());
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: Update(node, float.NaN) is silently accepted (even with EnableDebugChecks = true)
        /// and leaves the NaN node at the root because move_down checks (child.priority &lt; min_node.priority).
        /// A subsequent finite Enqueue(c, 500f) then swaps 500 above NaN and above finite child 10,
        /// leaving the heap corrupted (IsValidQueue() == false, FirstPriority == 500, and Dequeue() returning 500 before 10)
        /// even after the NaN node is removed.
        /// Passes under any sound NaN policy (rejecting NaN with ArgumentException, or ordering NaN consistently).
        /// </summary>
        [Fact]
        public void Update_NaN_DoesNotCorruptHeapOrderOfFiniteNodes()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            var b = new TestNode(1);
            var a = new TestNode(2);
            var c = new TestNode(3);

            q.Enqueue(b, 1.0f);
            q.Enqueue(a, 10.0f);

            bool acceptedNaN = true;
            try {
                q.Update(b, float.NaN);
            } catch (ArgumentException) {
                acceptedNaN = false;
            }

            q.Enqueue(c, 500.0f);

            if (acceptedNaN)
                q.Remove(b);

            Assert.True(q.IsValidQueue(), "Queue containing only finite nodes must satisfy the min-heap invariant.");
            float expectedFirst = acceptedNaN ? 10.0f : 1.0f;
            Assert.Equal(expectedFirst, q.FirstPriority);

            float prev = float.NegativeInfinity;
            while (q.Count > 0) {
                float p = q.Dequeue().priority;
                Assert.True(p >= prev, "Finite nodes must dequeue in non-decreasing priority order.");
                prev = p;
            }
        }
    }
}
