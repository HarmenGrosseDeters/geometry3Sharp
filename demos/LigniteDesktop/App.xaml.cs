using System;
using System.IO;
using System.Windows;

namespace LigniteDesktop
{
    public partial class App : Application
    {
        protected override void OnStartup(StartupEventArgs e)
        {
            string log = Path.Combine(AppContext.BaseDirectory, "startup_error.log");
            AppDomain.CurrentDomain.UnhandledException += (_, ex) =>
                File.WriteAllText(log, ex.ExceptionObject?.ToString() ?? "unknown");
            DispatcherUnhandledException += (_, ex) =>
                File.WriteAllText(log, ex.Exception.ToString());
            base.OnStartup(e);
        }
    }
}
