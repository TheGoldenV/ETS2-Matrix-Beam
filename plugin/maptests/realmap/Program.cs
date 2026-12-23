// Runs the plugin's own MapSource + MapRule on the game's real map, at the truck positions a drive log holds.
//   RealMap.dll <matrix-beam.log> [every nth position, default 5] [first line]
// Check: every place the truck drove to moments later is on a road connected to it, so a vehicle standing there must never be
// judged Unconnected. Also: how much of the road network in the beam the rule leaves out, and how long a round takes.
// Reads the map only: starts no telemetry and touches no shared memory.
using System.Diagnostics; using System.Globalization; using System.Numerics; using System.Runtime.Loader; using System.Text.RegularExpressions;
using MatrixBeam;
static class P
{
    static readonly string Ets = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "current");
    static int Main(string[] a)
    {
        AssemblyLoadContext.Default.Resolving += (c, n) => { var p = Path.Combine(Ets, n.Name + ".dll"); return File.Exists(p) ? c.LoadFromAssemblyPath(p) : null; };
        AssemblyLoadContext.Default.ResolvingUnmanagedDll += (_, n) =>
        {
            foreach (var f in new[] { Path.Combine(Ets, n), Path.Combine(Ets, n + ".dll"), Path.Combine(Ets, "runtimes", "win-x64", "native", n + ".dll") })
                if (File.Exists(f)) return System.Runtime.InteropServices.NativeLibrary.Load(f);
            return 0;
        };
        return Run(a);
    }
    static int Run(string[] a)
    {
        var sw = Stopwatch.StartNew();
        var inst = ETS2LA.Game.GameHandler.Current.Installations.First(i => i.Type.ToString().Contains("Euro"));
        Console.WriteLine($"game: {inst.Type} {inst.Version}");
        bool ok = inst.Parse();
        var map = inst.GetMapData();
        Console.WriteLine($"map parsed: {ok}, nodes {map?.Nodes.Count}, {sw.Elapsed.TotalSeconds:F0} s");
        if (map == null) return 2;
        var files = inst.GetFileSystem(); // the app hands these out once the map is read; without them roads and junctions have no lanes
        ETS2LA.Game.SiiFiles.SiiFileHandler.Current.SetFileSystem(files);
        ETS2LA.Game.PpdFiles.PpdFileHandler.Current.SetFileSystem(files);
        int nth = a.Length > 1 ? int.Parse(a[1]) : 5, first = a.Length > 2 ? int.Parse(a[2]) : 0;
        var rx = new Regex(@"^(\d+):(\d+):(\d+).*pos=\((\S+) (\S+) (\S+)\) hdg=(\S+)");
        var pts = new List<(double T, Vector3 P, float H)>();
        using (var fs = new FileStream(a[0], FileMode.Open, FileAccess.Read, FileShare.ReadWrite))
        using (var sr = new StreamReader(fs))
            for (int ln = 0; sr.ReadLine() is { } l; ln++)
            {
                if (ln < first || !l.Contains("standalone: hi=")) continue;
                var m = rx.Match(l); if (!m.Success) continue;
                float F(int g) => float.Parse(m.Groups[g].Value, CultureInfo.InvariantCulture);
                var p = new Vector3(F(4), F(5), F(6));
                if (pts.Count > 0 && Vector3.Distance(pts[^1].P, p) < 2f) continue; // standing
                pts.Add((F(1) * 3600 + F(2) * 60 + F(3), p, F(7)));
            }
        Console.WriteLine($"positions while moving: {pts.Count}");
        var rule = new RuleParams { RangeM = 170f, NearM = 50f };
        var src = new MapSource(() => map);
        int rounds = 0, notReady = 0, cars = 0, bad = 0, sharp = 0; var counts = new int[6]; var net = new int[6]; var why = new Dictionary<string, int>();
        double msSum = 0, msMax = 0, rbMax = 0; var examples = new List<string>();
        for (int i = 0; i < pts.Count; i += nth)
        {
            var (_, at, h) = pts[i];
            float ang = h * MathF.Tau; var fwd = new Vector3(-MathF.Sin(ang), 0, -MathF.Cos(ang));
            var v = new List<(short, Vector3)>(); var along = new Dictionary<short, float>(); float path = 0;
            for (int j = i + 1; j < pts.Count && j - i < 400; j++)
            {
                float step = Vector3.Distance(pts[j - 1].P, pts[j].P);
                if (step > 90 || Math.Abs(pts[j].T - pts[j - 1].T) > 30) break; // a jump (ferry, towing, a new save)
                path += step;
                float straight = Vector3.Distance(at, pts[j].P);
                if (path > rule.BudgetM) break;
                if (path > straight * rule.Detour + rule.DetourExtraM * 0.5f) { sharp++; continue; } // really a long way round: may be left out
                v.Add(((short)(j - i), pts[j].P)); along[(short)(j - i)] = path;
            }
            var t = Stopwatch.StartNew();
            var grid = src.Around(at, rule.AreaM, out bool fresh)!; double tg = t.Elapsed.TotalMilliseconds; if (fresh) rbMax = Math.Max(rbMax, tg);
            var r = MapRule.Classify(grid, at, fwd, v, rule);
            double ms = t.Elapsed.TotalMilliseconds; msSum += ms; msMax = Math.Max(msMax, ms); rounds++;
            if (!r.Ready) { notReady++; why[r.Why] = why.GetValueOrDefault(r.Why) + 1; if (notReady <= 5) Console.WriteLine($"  not ready at {at}: {r.Why}"); continue; }
            foreach (var (id, verdict) in r.Verdicts)
            {
                cars++; counts[(int)verdict]++;
                if (verdict == Verdict.Unconnected) { bad++; if (examples.Count < 25) examples.Add($"  WRONG: truck {at}, place {v.First(x => x.Item1 == id).Item2} {Vector3.Distance(at, v.First(x => x.Item1 == id).Item2):F0} m straight, {along[id]:F0} m driven, seeds {r.Seeds} reached {r.Reached}"); }
            }
            // the network in the beam: one spot mid-lane per piece, ahead within +-20 degrees and in range
            var spots = new List<(short, Vector3)>(); short k = 0;
            foreach (var it in grid.Items)
            {
                if (it.Lanes.Count == 0) continue;
                var q = it.Lanes[0][it.Lanes[0].Length / 2]; var d = q - at; float dist = d.Length();
                if (dist < rule.NearM || dist > rule.RangeM || Vector3.Dot(d / dist, fwd) < 0.94f) continue;
                spots.Add((k++, q));
            }
            foreach (var x in MapRule.Classify(grid, at, fwd, spots, rule).Verdicts.Values) net[(int)x]++;
        }
        Console.WriteLine($"rounds {rounds}, not ready {notReady} ({string.Join("; ", why.Select(x => x.Key + " x" + x.Value))}), odd pieces: {(src.LastError == "" ? "none" : src.LastError)}");
        string Show(int[] c) => string.Join(" ", Enum.GetValues<Verdict>().Select(x => $"{x} {c[(int)x]}"));
        Console.WriteLine($"places driven to later: {cars}: {Show(counts)} (long ways round not asked: {sharp})");
        Console.WriteLine($"road pieces in the beam 50-170 m: {Show(net)}");
        Console.WriteLine($"time per round {msSum / Math.Max(rounds, 1):F1} ms avg, {msMax:F0} max; longest area read {rbMax:F0} ms");
        foreach (var e in examples) Console.WriteLine(e);
        Console.WriteLine(bad == 0 && cars > 0 ? "\nPASSED" : $"\nFAILED ({bad} of {cars} wrong)");
        return bad == 0 && cars > 0 ? 0 : 1;
    }
}
