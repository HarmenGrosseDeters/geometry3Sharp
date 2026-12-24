using System;
using g3;

namespace gs
{
    // ChooseReadingFirst (#3693): which of the two readings of the input (apply_readings) gets the grid, decided before the first grid runs
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// An input with triangles stored twice or with three or more triangles at an edge has two readings (UsedFullReading). By default the second one runs only after the first one's result was refused or lacks more than 1 %,
        /// so the solidify and the wrap, the slowest steps by far, often run for both and one of them for nothing. With true, the steps before them run for both readings first: an exact result of the second reading that passes every
        /// check and lacks at most 1 % stands, else the reading whose solid is nearer to that of the input as given gets the solidify first. The other one gets it only where that result is refused, or lacks more than 1 % and the two
        /// solids differ. The result can be another one than with false, where the first reading's would lack less than 1 %
        /// </summary>
        public bool ChooseReadingFirst;

        // two solids that differ by less from the input's are the same to this measure
        const double SameSolid = 1e-3;

        // one per reading of an Apply(); the attempts of a reading share it, its clusters have none (they are read as the whole)
        sealed class ReadingChoice
        {
            public DMesh3 Given;
            public bool Repeats;
            // the caller's CancelF: that of the running attempts also stops with this reading
            public Func<bool> Cancel;
            // of the second reading: the choice of the first one, which waits at its grid
            public ReadingChoice First;
            // this reading has reached its grid / leaves it to the other one, and everything after it stops
            public bool Asked, Stopped;
            // what its solid lacks of the input's or has too much, as a share of it
            public double Wrong = double.NaN;
            // of the first reading: the second one, if it went to its end, and what it returned
            public MeshRobustRepair Other;
            public bool OtherOk;
            public double WrongOfOther = double.NaN;
        }
        ReadingChoice choice;

        /// <summary> (tests, benchmarks) ChooseReadingFirst: the solidify of the last Apply() ran for one reading only, where it would have run for both or for the other one </summary>
        internal bool GridSavedByReading { get; private set; }

        // before the solidify of an attempt from reference: is it left to the other reading?
        bool leaves_grid_to_other(DMesh3 reference)
        {
            ReadingChoice my = choice;
            if (my == null || my.Asked)
                return my != null && my.Stopped;
            my.Asked = true;
            if (my.First != null) {
                my.Wrong = MeshRobustRepairLoss.Solid(my.Given, reference);
                my.First.WrongOfOther = my.Wrong;
                my.Stopped = my.Wrong < my.First.Wrong - 0.1 * SameSolid == false;
                end_phase("choose");
                return my.Stopped;
            }
            if ((my.Repeats || inputTouching) == false || same_in_both_readings(my.Given, my.Repeats))
                return false;
            my.Wrong = MeshRobustRepairLoss.Solid(my.Given, reference);
            end_phase("choose");
            MeshRobustRepair c = second_reading(my.Given, out _);
            c.choice = new ReadingChoice() { Given = my.Given, First = my };
            Func<bool> cancel = my.Cancel;
            c.CancelF = () => c.choice.Stopped || cancel();
            bool ok = c.apply_one_reading();
            bool stopped = c.choice.Stopped;
            c.CancelF = cancel;
            c.choice = null;
            if (stopped == false && cancel() == false) {
                my.Other = c;
                my.OtherOk = ok;
                // (whether the first reading would be refused is not known: as over a refusal, closed shells that run the same way have to be solid everywhere (#2609), else the two results are compared as without the option)
                my.Stopped = ok && (c.loss_before(my.Given, MeshRobustRepairLoss.HasToBeSolid(false, null)) <= MeshRobustRepairLoss.MaxShare || Math.Abs(my.Wrong - my.WrongOfOther) < SameSolid);
            }
            phase_timer.Restart();      // (the time of the copy is in its phases)
            return my.Stopped;
        }

        // the same mesh in both readings, as far as the running one has come: the second repair would repeat it
        bool same_in_both_readings(DMesh3 given, bool repeats)
        {
            return readings != null && readings.Differ == false && (repeats == false || MeshRobustRepairRepeats.Drop(new DMesh3(given)) == 0) && MeshRobustRepairLoss.RunsInward(given) == false;
        }

        // the instance that repairs the second reading of given, outward if it runs inward throughout
        MeshRobustRepair second_reading(DMesh3 given, out bool inward)
        {
            inward = MeshRobustRepairLoss.RunsInward(given);
            var outward = new DMesh3(given);
            if (inward)
                outward.ReverseOrientation();
            MeshRobustRepair c = cluster_instance(outward);
            c.MeasureResultVolumeIoU = MeasureResultVolumeIoU;
            c.MeasureLostArea = MeasureLostArea;
            c.MarkLostSurface = marks_lost_surface;     // (the copy has no WrapInput, which asks for the mark too; apply_or_complete puts the caller's setting back)
            c.MeasureAddedSurface = MeasureAddedSurface;
            c.RepairLostSurface = RepairLostSurface;     // (its attempts run once, on the reading that is taken)
            c.ResolveLostParts = ResolveLostParts;
            c.FullReading = true;
            c.readings = null;
            return c;
        }

        // the second reading's result, which needed no comparison, becomes that of this instance
        bool take_second_reading(MeshRobustRepair c)
        {
            foreach (var kv in c.PhaseMilliseconds)
                add_phase("full_" + kv.Key, kv.Value);
            c.RetryCountedWork += counted_work();
            c.FullReading = false;
            secondRefused = null;
            take_over(c);
            UsedFullReading = GridSavedByReading = true;
            return true;
        }
    }
}
