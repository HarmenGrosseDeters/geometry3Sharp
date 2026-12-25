using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class DynamicPriorityQueueOpenContractTests
    {
        private sealed class TestNode : DynamicPriorityQueueNode
        {
            public int Id;
            public TestNode(int id) { Id = id; }
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: First unconditionally returns nodes[1] without checking Count == 0,
        /// silently returning null on an empty queue even when EnableDebugChecks = true (unlike Dequeue).
        /// </summary>
        [Fact]
        public void First_OnEmptyQueue_WithDebugChecks_Throws()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            Assert.ThrowsAny<Exception>(() => { var _ = q.First; });
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: FirstPriority unconditionally dereferences nodes[1].priority without
        /// checking Count == 0, throwing NullReferenceException even when EnableDebugChecks = true.
        /// </summary>
        [Fact]
        public void FirstPriority_OnEmptyQueue_ThrowsInvalidOperationException()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            Assert.Throws<InvalidOperationException>(() => { var _ = q.FirstPriority; });
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: With default EnableDebugChecks = false, Dequeue() on an empty queue
        /// fetches nodes[1] (null) and passes it to Remove(null), throwing NullReferenceException instead of
        /// InvalidOperationException.
        /// </summary>
        [Fact]
        public void Dequeue_OnEmptyQueue_DefaultMode_ThrowsInvalidOperationException()
        {
            var q = new DynamicPriorityQueue<TestNode>();
            Assert.Throws<InvalidOperationException>(() => q.Dequeue());
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: Contains(null) dereferences node.index without a null guard,
        /// throwing NullReferenceException even on an empty queue instead of returning false.
        /// </summary>
        [Fact]
        public void Contains_NullNode_ReturnsFalse()
        {
            var q = new DynamicPriorityQueue<TestNode>();
            Assert.False(q.Contains(null));
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: Enqueue(null, priority) throws NullReferenceException instead of
        /// ArgumentNullException (even when EnableDebugChecks = true).
        /// </summary>
        [Fact]
        public void Enqueue_NullNode_ThrowsArgumentNullException()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            Assert.Throws<ArgumentNullException>(() => q.Enqueue(null, 1.0f));
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: Remove(null) throws NullReferenceException instead of
        /// ArgumentNullException (even when EnableDebugChecks = true).
        /// </summary>
        [Fact]
        public void Remove_NullNode_ThrowsArgumentNullException()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            Assert.Throws<ArgumentNullException>(() => q.Remove(null));
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: Update(null, priority) throws NullReferenceException instead of
        /// ArgumentNullException (even when EnableDebugChecks = true).
        /// </summary>
        [Fact]
        public void Update_NullNode_ThrowsArgumentNullException()
        {
            var q = new DynamicPriorityQueue<TestNode> { EnableDebugChecks = true };
            Assert.Throws<ArgumentNullException>(() => q.Update(null, 1.0f));
        }

        /// <summary>
        /// core/DynamicPriorityQueue.cs: GetEnumerator() has no modification version check; removing or updating
        /// nodes during foreach silently skips and/or duplicates nodes instead of throwing InvalidOperationException.
        /// </summary>
        [Fact]
        public void GetEnumerator_ModifyDuringEnumeration_ThrowsInvalidOperationException()
        {
            var q = new DynamicPriorityQueue<TestNode>();
            var a = new TestNode(1);
            var b = new TestNode(2);
            var c = new TestNode(3);
            q.Enqueue(a, 1.0f);
            q.Enqueue(b, 2.0f);
            q.Enqueue(c, 3.0f);

            Assert.Throws<InvalidOperationException>(() => {
                foreach (var n in q) {
                    if (n == a)
                        q.Remove(a);
                }
            });
        }
    }
}
