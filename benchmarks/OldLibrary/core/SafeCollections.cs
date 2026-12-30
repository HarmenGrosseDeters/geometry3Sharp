using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading;

namespace g3
{

    /// <summary>
    /// A simple wrapper around a List&lt;T&gt; that supports multi-threaded construction.
    /// Basically intended for use within things like a Parallel.ForEach
    /// </summary>
    public class SafeListBuilder<T>
    {
        public List<T> List;
        public SpinLock spinlock;

        public SafeListBuilder()
        {
            List = new List<T>();
            spinlock = new SpinLock();
        }

        public void SafeAdd(T value)
        {
            bool lockTaken = false;
            while (lockTaken == false)
                spinlock.Enter(ref lockTaken);

            try {
                List.Add(value);
            } finally {
                spinlock.Exit();
            }
        }


        public void SafeOperation(Action<List<T>> opF)
        {
            bool lockTaken = false;
            while (lockTaken == false)
                spinlock.Enter(ref lockTaken);

            try {
                opF(List);
            } finally {
                spinlock.Exit();
            }
        }


        public List<T> Result {
            get { return List; }
        }
    }


}
