// usage: DigSpikeNative <json parameters of DigParams>
System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
Console.WriteLine(G3Demos.Demos.DigSpike.Run(args.Length > 0 ? args[0] : "{}"));
