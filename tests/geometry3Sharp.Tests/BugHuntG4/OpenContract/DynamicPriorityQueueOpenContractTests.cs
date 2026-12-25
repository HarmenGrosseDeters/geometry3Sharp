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
