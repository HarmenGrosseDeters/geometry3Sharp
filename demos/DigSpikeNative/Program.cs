// usage: DigSpikeNative [dig|dig-chunks|game|tbm|geo|stab|mine|tunnel|seedpit|mineexport] <json parameters of DigParams or DigChunksParams> (the case name defaults to dig)
System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
string demo = args.Length > 1 ? args[0] : "dig";
string json = args.Length > 1 ? args[1] : args.Length > 0 ? args[0] : "{}";
Console.WriteLine(demo == "dig-chunks" ? G3Demos.Demos.DigChunks.Run(json) : demo == "game" ? G3Demos.Demos.DigGameScript.Run(json) : demo == "stab" ? G3Demos.Demos.StabilityScript.Run(json) : demo == "geo" ? G3Demos.Demos.GeologyScript.Run(json) : demo == "tbm" ? G3Demos.Demos.TunnelBoreScript.Run(json) : demo == "mine" ? G3Demos.Demos.MineScript.Run(json) : demo == "seedpit" ? G3Demos.Demos.MineScript.RunSeed(json) : demo == "mineexport" ? G3Demos.Demos.MineScript.RunExport(json) : demo == "tunnel" ? G3Demos.Demos.TunnelScript.Run(json) : G3Demos.Demos.DigSpike.Run(json));
