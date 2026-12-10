// usage: DigSpikeNative [dig|dig-chunks] <json parameters of DigParams or DigChunksParams> (the case name defaults to dig)
System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
string demo = args.Length > 1 ? args[0] : "dig";
string json = args.Length > 1 ? args[1] : args.Length > 0 ? args[0] : "{}";
Console.WriteLine(demo == "dig-chunks" ? G3Demos.Demos.DigChunks.Run(json) : G3Demos.Demos.DigSpike.Run(json));
