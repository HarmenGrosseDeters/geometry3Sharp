using System;
using System.Linq;
using System.Reflection;
using System.Threading.Tasks;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// No test method of this assembly returns a Task (#2752): the continuation of an async test queues on xunit's synchronization context
    /// behind the synchronous tests, so under the full run a test of 0.5 s was measured at 270 to 680 s. A test that needs async code runs it
    /// with <see cref="SyncAsync.Run(Func{Task})"/>, which blocks the test's own thread on a pool task.
    /// </summary>
    public class AsyncTestGuardTests
    {
        static bool IsTest(MethodInfo m) => m.GetCustomAttributes(inherit: true).Any(a => a is FactAttribute);   // (TheoryAttribute derives from FactAttribute)

        static bool IsAsync(MethodInfo m) =>
            typeof(Task).IsAssignableFrom(m.ReturnType) || m.ReturnType == typeof(void) && m.GetCustomAttribute<System.Runtime.CompilerServices.AsyncStateMachineAttribute>() != null;

        static MethodInfo[] AsyncTests() => typeof(AsyncTestGuardTests).Assembly.GetTypes()
            .SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => IsTest(m) && IsAsync(m))
            .ToArray();

        [Fact]
        public void NoTestMethodReturnsATask() =>
            Assert.True(AsyncTests().Length == 0, "async tests (use SyncAsync.Run, #2752): " + string.Join(", ", AsyncTests().Select(m => m.DeclaringType.Name + "." + m.Name)));

        // the guard's two predicates see what they must (a mutant that stopped looking would pass the test above)
        [Fact]
        public void TheGuardRecognisesTestsAndAsyncMethods()
        {
            Assert.True(IsTest(typeof(AsyncTestGuardTests).GetMethod(nameof(NoTestMethodReturnsATask))));
            Assert.False(IsTest(typeof(Probe).GetMethod(nameof(Probe.Async))));
            Assert.True(IsAsync(typeof(Probe).GetMethod(nameof(Probe.Async))));
            Assert.True(IsAsync(typeof(Probe).GetMethod(nameof(Probe.AsyncVoid))));
            Assert.False(IsAsync(typeof(Probe).GetMethod(nameof(Probe.Sync))));
        }

        public sealed class Probe
        {
            public Task Async() => Task.CompletedTask;
            public async void AsyncVoid() { await Task.Yield(); }
            public void Sync() { }
        }
    }
}
