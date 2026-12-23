using System.Diagnostics;
using System.Numerics;
using MatrixBeam;

// Offline tests for the map rule (MapRule.cs), the block for the game plugin (Blocks.cs) and the settings writer (SettingsFile.cs).
// The truck is at the origin heading -z (heading 0); +x is its right. Roads are drawn as the map would give them: pieces between
// numbered nodes, two lanes 1.75 m either side of the centre, points 4 m apart; junctions have a straight lane between each pair of nodes.
int failures = 0;
void Check(bool ok, string what) { Console.WriteLine($"{(ok ? "ok  " : "FAIL")}  {what}"); if (!ok) failures++; }

ulong uid = 1;
RoadItem Road(ulong na, Vector3 a, ulong nb, Vector3 b)
{
    Vector3 d = Vector3.Normalize(b - a), right = new(-d.Z, 0, d.X);
    int steps = Math.Max(2, (int)(Vector3.Distance(a, b) / 4f));
    Vector3[] Lane(Vector3 from, Vector3 to) => Enumerable.Range(0, steps + 1).Select(k => Vector3.Lerp(from, to, (float)k / steps)).ToArray();
    return new RoadItem { Uid = uid++, Nodes = [na, nb], NodePos = [a, b], Lanes = [Lane(a + right * 1.75f, b + right * 1.75f), Lane(b - right * 1.75f, a - right * 1.75f)] };
}
RoadItem Junction(ulong[] nodes, Vector3[] pos)
{
    var lanes = new List<Vector3[]>();
    for (int i = 0; i < pos.Length; i++)
        for (int j = i + 1; j < pos.Length; j++)
        {
            int steps = Math.Max(2, (int)(Vector3.Distance(pos[i], pos[j]) / 2f));
            lanes.Add(Enumerable.Range(0, steps + 1).Select(k => Vector3.Lerp(pos[i], pos[j], (float)k / steps)).ToArray());
        }
    return new RoadItem { Uid = uid++, Junction = true, Nodes = nodes, NodePos = pos, Lanes = lanes };
}
// a road through the given nodes, one piece between each pair
IEnumerable<RoadItem> Chain(params (ulong N, Vector3 P)[] nodes) => nodes.Zip(nodes.Skip(1), (a, b) => Road(a.N, a.P, b.N, b.P)).ToList();
Vector3 P(float x, float z, float y = 0) => new(x, y, z);

var scene = new List<RoadItem>();
// Our road: +100 to -600, with a junction at -200 to -215 where a side road leaves to the right (x 15 to 110).
scene.AddRange(Chain((100, P(0, 100)), (101, P(0, 0)), (102, P(0, -100)), (103, P(0, -200))));
scene.Add(Junction([103, 200, 201], [P(0, -200), P(0, -215), P(15, -207)]));
scene.AddRange(Chain((200, P(0, -215)), (104, P(0, -300)), (105, P(0, -400)), (106, P(0, -500)), (107, P(0, -600))));
scene.AddRange(Chain((201, P(15, -207)), (300, P(60, -207)), (301, P(110, -207))));
// A parallel road 160 m to the right, not connected anywhere near.
scene.AddRange(Chain((400, P(160, 100)), (401, P(160, 0)), (402, P(160, -100)), (403, P(160, -200)), (404, P(160, -300)), (405, P(160, -400)), (406, P(160, -500)), (407, P(160, -600))));
// The other carriageway, 20 m to the left, a road of its own joined to ours only far away (not in the area).
scene.AddRange(Chain((500, P(-20, 100)), (501, P(-20, 0)), (502, P(-20, -100)), (503, P(-20, -200)), (504, P(-20, -300)), (505, P(-20, -400))));
// A hairpin: our road turns back at -600 and climbs back parallel 80 m to the left.
scene.AddRange(Chain((107, P(0, -600)), (600, P(-80, -600)), (601, P(-80, -500)), (602, P(-80, -400)), (603, P(-80, -300)), (604, P(-80, -200)), (605, P(-80, -100))));
// A bridge 12 m up across our road at -120, joined to nothing here.
scene.AddRange(Chain((700, P(-60, -120, 12)), (701, P(60, -120, 12))));

var grid = new MapRule.LaneGrid(scene);
var rule = new RuleParams { RangeM = 250f, NearM = 60f }; // the scene was laid out for these
Vector3 fwd = new(0, 0, -1);
var cars = new List<(short, Vector3)>
{
    (1, P(1.75f, -150)),    // ahead on our road
    (2, P(160, -150)),      // on the parallel road, 219 m away
    (3, P(-20, -150)),      // on the other carriageway
    (4, P(110, -207)),      // at the end of the side road, 234 m away, 312 m by road
    (5, P(-80, -150)),      // on the hairpin, 170 m away but 1100 m by road
    (6, P(5, -120, 12)),    // on the bridge right above our road
    (7, P(60, -100)),       // in a field: no lane under it
    (8, P(0, -40)),         // 40 m ahead
    (9, P(1.75f, -330)),    // 330 m ahead on our road (beyond the range, within judging)
    (10, P(1.75f, -450)),   // 450 m ahead: beyond judging
    (11, P(160, -30)),      // the parallel road, 163 m away
};
var r = MapRule.Classify(grid, P(0, 0), fwd, cars, rule);
Verdict V(short id) => r.Verdicts.TryGetValue(id, out var v) ? v : (Verdict)(-1);
Check(r.Ready && r.Seeds == 2, $"the truck at a node between two pieces of its road: decided, standing on both (seeds {r.Seeds})");
Check(V(1) == Verdict.Connected, $"a car ahead on your road: connected ({V(1)})");
Check(V(2) == Verdict.Unconnected, $"a car on a parallel road 160 m to the side, joined nowhere near: unconnected ({V(2)})");
Check(V(11) == Verdict.Unconnected, $"...and on that road nearly level with you: unconnected ({V(11)})");
Check(V(3) == Verdict.Beside, $"the other carriageway 20 m to the left, a road of its own: beside, boxed ({V(3)})");
Check(V(4) == Verdict.Connected, $"a car on a side road past the junction ahead: connected ({V(4)})");
Check(V(5) == Verdict.Unconnected, $"the hairpin above, 170 m away but 1100 m by road: unconnected ({V(5)})");
Check(V(6) == Verdict.Unconnected, $"a car on a bridge 12 m above your road, joined to nothing: unconnected, your road under it does not count ({V(6)})");
Check(V(7) == Verdict.OffMap, $"a car in a field, no lane within 5 m: off the map, boxed ({V(7)})");
Check(V(8) == Verdict.Near, $"a car 40 m ahead: near, boxed whatever the map ({V(8)})");
Check(V(9) == Verdict.Connected, $"a car 330 m ahead on your road (judged beyond the 250 m range): connected ({V(9)})");
Check(V(10) == Verdict.Far, $"a car 450 m ahead: not judged ({V(10)})");

// The side road car again with a tighter detour allowance: 312 m by road vs 234 m straight needs x1.3 + 60.
var strict = new RuleParams { Detour = 1.0f, DetourExtraM = 0f };
var rs = MapRule.Classify(grid, P(0, 0), fwd, cars, strict);
Check(rs.Verdicts[4] == Verdict.Unconnected, $"RoadRuleDetour 1, no extra: the side road car is too far round ({rs.Verdicts[4]})");

// The truck in a field: decide nothing.
var off = MapRule.Classify(grid, P(60, -100), fwd, cars, rule);
Check(!off.Ready && off.Why.Contains("no mapped lane"), $"the truck off every lane: nothing decided ({off.Why})");
// Turning across the junction (heading +x): the junction's lanes are the seed whatever their direction.
var turning = MapRule.Classify(grid, P(5, -207), new Vector3(1, 0, 0), cars, rule);
Check(turning.Ready && turning.Verdicts[4] != Verdict.Unconnected, $"turning in the junction: decided, the side road connected ({turning.Verdicts[4]})");
// On the other carriageway itself (as if your truck were there): your old road is now the one beside.
var other = MapRule.Classify(grid, P(-20, 0), fwd, cars, rule);
Check(other.Ready && other.Verdicts[1] == Verdict.Beside && other.Verdicts[3] == Verdict.Connected, $"from the other carriageway: that car connected, ours beside ({other.Verdicts[3]}, {other.Verdicts[1]})");
// An empty map: nothing decided.
var none = MapRule.Classify(new MapRule.LaneGrid([]), P(0, 0), fwd, cars, rule);
Check(!none.Ready, "no map pieces at all: nothing decided");

// Speed: a dense area (2,000 pieces) and 39 vehicles.
{
    var dense = new List<RoadItem>();
    ulong n = 10000;
    for (int gx = -20; gx < 20; gx++)
        for (int gz = -25; gz < 25; gz++)
        {
            dense.Add(Road(n, P(gx * 25f, gz * 25f), n + 1, P(gx * 25f + 25f, gz * 25f)));
            n += 2;
        }
    var many = Enumerable.Range(0, 39).Select(i => ((short)i, P(i * 13f - 250f, -200f + i * 7f))).ToList();
    var sw = Stopwatch.StartNew();
    var dg = new MapRule.LaneGrid(dense);
    double build = sw.Elapsed.TotalMilliseconds;
    sw.Restart();
    for (int k = 0; k < 10; k++) MapRule.Classify(dg, P(0, 0), new Vector3(1, 0, 0), many, rule);
    double each = sw.Elapsed.TotalMilliseconds / 10;
    Console.WriteLine($"      2000 pieces: grid {build:F1} ms, a round {each:F2} ms");
    Check(each < 20, "a decision round over 2,000 pieces and 39 vehicles takes well under the 200 ms between rounds");
}

// ---- hysteresis ----
{
    var t = new SkipTracker();
    var U = new Dictionary<short, Verdict> { [7] = Verdict.Unconnected };
    var C = new Dictionary<short, Verdict> { [7] = Verdict.Connected };
    var F = new Dictionary<short, Verdict> { [7] = Verdict.Far };
    Check(t.Update(U, 0).Count == 0, "hysteresis: first unconnected verdict: still boxed");
    t.Update(U, 200);
    Check(t.Update(U, 400).Count == 0, "...three in a row but under a second since it was first seen: still boxed");
    Check(t.Update(U, 1000).SequenceEqual(new short[] { 7 }), "...a second of nothing but unconnected: left out");
    Check(t.Update(C, 1200).Count == 0, "one connected verdict: boxed again at once");
    t.Update(U, 1400); t.Update(U, 1600);
    Check(t.Update(U, 1800).Count == 0, "...then unconnected again: boxed for a second more (no blinking at a boundary)");
    Check(t.Update(U, 2200).SequenceEqual(new short[] { 7 }), "...and left out after that second");
    Check(t.Update(F, 2400).Count == 0, "gone beyond judging: off the list (nothing is drawn that far)");
    var t2 = new SkipTracker();
    t2.Update(F, 0); t2.Update(F, 500);
    Check(t2.Update(U, 1000).Count == 0, "a vehicle first judged on coming nearer: its 'far' rounds do not count, a second's wait starts now");
    t2.Update(U, 1200); t2.Update(U, 1400);
    Check(t2.Update(U, 2000).SequenceEqual(new short[] { 7 }), "...left out a second later (still 100 m before the range, so it never got a box)");
    var t3 = new SkipTracker();
    t3.Update(U, 0); t3.Update(U, 600); t3.Update(U, 1200);
    Check(t3.Update(new Dictionary<short, Verdict>(), 1400).Count == 0, "a left-out vehicle missing from a round: not listed in that round");
    t3.Update(new Dictionary<short, Verdict>(), 7000);
    Check(t3.Update(U, 7200).Count == 0, "...gone over 5 s and back: forgotten, starts boxed again");
}

// ---- the block, read back by the game plugin's own reader (core.h via roads_check.exe) ----
{
    string exe = Path.Combine(AppContext.BaseDirectory, "roads_check.exe");
    string name = "Local\\ETS2LA_MatrixRoads_maptests_" + Environment.ProcessId;
    string Run()
    {
        var psi = new ProcessStartInfo(exe, name) { RedirectStandardOutput = true, UseShellExecute = false };
        using var p = Process.Start(psi)!;
        string o = p.StandardOutput.ReadToEnd().Trim();
        p.WaitForExit();
        return o;
    }
    if (!File.Exists(exe)) Check(false, "roads_check.exe next to the tests (build it first)");
    else
    {
        Check(Run().StartsWith("no block"), $"no block yet: the reader says so ({Run()})");
        using (var block = new RoadsBlock(name))
        {
            block.Write(true, new short[] { 12, -3, 501 }, 17);
            var peek = RoadsBlock.Peek(name);
            Check(peek is { Decided: true, Count: 3, Judged: 17 } && peek.Value.AgeMs < 500, "the settings page's look at the block: active, 3 of 17, fresh");
            string got = Run();
            Check(got == "active judged=17 ids=-3 12 501", $"written by the plugin, read by the DLL's code: active, the three ids, sorted ({got})");
            block.Write(false, new short[] { 12 }, 17);
            got = Run();
            Check(got.StartsWith("map not ready"), $"state 0: the DLL decides nothing ({got})");
            block.Write(true, Enumerable.Range(0, 2500).Select(i => (short)i).ToList(), 2500);
            got = Run();
            Check(got.StartsWith("active") && got.Split(' ').Length == 2 + 2000, "2,500 ids: the first 2,000 fit, the block stays readable");
            block.Write(true, new short[] { 5 }, 1);
            Thread.Sleep(10200);
            got = Run();
            Check(got.StartsWith("stale"), $"not written for 10.2 s: the DLL ignores it ({got})");
        }
    }
}

// ---- settings file ----
{
    string dir = Path.Combine(AppContext.BaseDirectory, "settings_test");
    Directory.CreateDirectory(dir);
    SettingsFile.FilePath = Path.Combine(dir, "matrix-beam.json");
    File.Delete(SettingsFile.FilePath);
    Check(SettingsFile.ReadAll() == null, "settings: no file reads as none");
    Check(SettingsFile.Bool(null, "RoadRule", true) && SettingsFile.Number(null, "RangeM", 250f) == 250f, "settings: no file: the game plugin's defaults");
    SettingsFile.WriteBool("RoadRule", false);
    string fresh = File.ReadAllText(SettingsFile.FilePath);
    Check(fresh.Contains("\"RoadRule\": false") && !fresh.Contains("Mode") && !fresh.Contains("RangeM"), "settings: a change without a file writes that key alone (the DLL fills in its own defaults)");

    File.WriteAllText(SettingsFile.FilePath, """
    {
      // the user's own comment
      "Mode": "matrix",
      "rangem": 250,
      "DepthGateTestHotkey": "Ctrl+Alt+Shift+F8",
      "Lamp": { "LeftMirrored": false, "FovDeg": 65 },
      "CornerSource": "steering",
      "DemoMode": false,
    }
    """);
    SettingsFile.WriteNumber("RangeM", 180f);
    SettingsFile.WriteText("CornerSource", "turnrate");
    SettingsFile.WriteBool("demomode", true);
    var root = SettingsFile.ReadAll();
    Check(SettingsFile.Number(root, "RangeM", 0) == 180f && root!.ContainsKey("rangem") && !root.ContainsKey("RangeM"), "settings: a number is written over the key as spelled in the file (case does not matter)");
    Check(SettingsFile.Text(root, "CornerSource", "") == "turnrate" && SettingsFile.Bool(root, "DemoMode", false), "settings: text and true/false keys change");
    Check(SettingsFile.Text(root, "DepthGateTestHotkey", "") == "Ctrl+Alt+Shift+F8" && SettingsFile.Text(root, "Mode", "") == "matrix" &&
          root!["Lamp"]?["FovDeg"]?.GetValue<double>() == 65, "settings: every other key stays, the lamp block too");
    Check(SettingsFile.Number(root, "Mode", 7f) == 7f && SettingsFile.Bool(root, "RangeM", true), "settings: a key of the wrong kind reads as the default");

    // a reader holding the file (the DLL's fopen, the plugin's ReadAllText: no delete sharing) while the page saves
    using (var held = new FileStream(SettingsFile.FilePath, FileMode.Open, FileAccess.Read, FileShare.ReadWrite))
    {
        var release = Task.Run(async () => { await Task.Delay(60); held.Dispose(); });
        bool ok = true;
        try { SettingsFile.WriteNumber("RangeM", 190f); } catch { ok = false; }
        release.Wait();
        Check(ok && SettingsFile.Number(SettingsFile.ReadAll(), "RangeM", 0) == 190f, "settings: saved while another program was reading the file (tried again after it let go)");
    }
    File.WriteAllText(SettingsFile.FilePath, "{ \"RangeM\": 250, oops");
    bool threw = false;
    try { SettingsFile.WriteBool("RoadRule", true); } catch { threw = true; }
    Check(threw && File.ReadAllText(SettingsFile.FilePath) == "{ \"RangeM\": 250, oops", "settings: a file that does not parse is left alone and the page shows the error");
    Directory.Delete(dir, true);
}

// ---- the vehicle block, read as the plugin reads it (a private name, never the live one) ----
{
    string bn = "Local\\ETS2LATraffic_maptests_" + Environment.ProcessId;
    using var tb = new TrafficBlock(bn);
    Check(tb.Read() == null && tb.LastError != "", $"vehicle block: none yet: null, and it was really tried ({tb.LastError})");
    using (var f = System.IO.MemoryMappedFiles.MemoryMappedFile.CreateNew(bn, 6960))
    using (var w = f.CreateViewAccessor())
    {
        void Car(int slot, float x, float y, float z, short id) { int o = slot * 174; w.Write(o, x); w.Write(o + 4, y); w.Write(o + 8, z); w.Write(o + 50, id); }
        Car(0, 100f, 5f, -200f, 7); Car(38, -3f, 0f, 9f, 321);
        Thread.Sleep(1600);
        var got = tb.Read();
        Check(got is { Count: 2 } && got[0] == ((short)7, new Vector3(100f, 5f, -200f)) && got[1] == ((short)321, new Vector3(-3f, 0f, 9f)),
              $"vehicle block: appears later: opened, first and last slot read ({got?.Count.ToString() ?? "null"} vehicles)");
        Car(0, 101f, 5f, -200f, 7);
        Check(tb.Read() is { Count: 2 } g2 && g2[0].Pos.X == 101f, "vehicle block: the next read sees the new position");
        using var fresh = new TrafficBlock(bn);
        Check(fresh.Read() is { Count: 2 }, "vehicle block: already there at the start: open on the very first read");
    }
}

// ---- the truck lock: this plugin and the game DLL (core.h is_scania_s, via roads_check.exe) judge the same trucks the same way ----
{
    (string Brand, string Id, bool Want)[] cases =
    [
        ("scania", "vehicle.scania.s_2016", true), ("scania", "scania.s_2016", true), ("SCANIA", "Vehicle.Scania.S_2016", true),
        ("", "vehicle.scania.s_2016", true), ("scania", "vehicle.scania.r_2016", false), ("scania", "vehicle.scania.streamline", false),
        ("daf", "vehicle.daf.xf_euro6", false), ("volvo", "vehicle.volvo.fh16_2012", false), ("scania", "", false), ("", "", false),
    ];
    string exe = Path.Combine(AppContext.BaseDirectory, "roads_check.exe");
    foreach (var (brand, id, want) in cases)
    {
        bool cs = TruckCheck.IsScaniaS(brand, id);
        string cpp = "?";
        if (File.Exists(exe))
        {
            var psi = new ProcessStartInfo(exe) { RedirectStandardOutput = true, UseShellExecute = false };
            psi.ArgumentList.Add("truck"); psi.ArgumentList.Add(brand == "" ? " " : brand); psi.ArgumentList.Add(id == "" ? " " : id);
            using var p = Process.Start(psi)!;
            cpp = p.StandardOutput.ReadToEnd().Trim();
            p.WaitForExit();
        }
        Check(cs == want && cpp == (want ? "1" : "0"), $"truck lock: brand \"{brand}\" id \"{id}\": {(want ? "Scania S" : "not")} (plugin {cs}, DLL {cpp})");
    }
    Check(TruckCheck.Line("scania", "Scania", "vehicle.scania.s_2016", "S", true) == "Scania S: supported", "truck line: Scania S supported");
    Check(TruckCheck.Line("daf", "DAF", "vehicle.daf.xf_euro6", "XF", true).StartsWith("DAF XF: NOT a Scania S. The matrix beam is made for the Scania S only"), "truck line: a DAF is not supported");
    Check(TruckCheck.Line("daf", "DAF", "vehicle.daf.xf_euro6", "XF", false).Contains("ScaniaSOnly is false"), "truck line: says when the lock is off in the file");
    Check(TruckCheck.Line("", "", "", "", true).StartsWith("no truck yet"), "truck line: no truck yet");
    Check(TruckCheck.Display("", "", "vehicle.man.tgx") == "vehicle.man.tgx", "truck name: the id when the game gave no brand or name");
}

Console.WriteLine(failures == 0 ? "\nPASSED" : $"\nFAILED ({failures})");
return failures == 0 ? 0 : 1;
