using System;
static class P {
  static void Main(string[] args){ if(args.Length==1&&args[0]=="canary") Environment.Exit(Real.Canary()); if(args.Length==1&&args[0]=="time"){ Real.Time(); return; } Real.Model(args[1],args[2]); }
}
