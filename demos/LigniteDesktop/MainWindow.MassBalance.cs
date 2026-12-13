using System.Collections.Generic;
using System.Linq;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        IEnumerable<SpreaderAgent> ActiveSpreaders()
            => (_auto.IsActive || _auto.HasMachines) ? _auto.Spreaders.Select(s => s.agent) : new[] { _spreader };

        MassBalanceReport CurrentMassBalance() => MassBalanceReport.Build(_store, _conveyor, ActiveSpreaders(), _auto.HasMachines ? _auto.RunBaseline : null);
    }
}
