using System.Diagnostics;
using System.Numerics;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;
using ETS2LA.Notifications;
using ETS2LA.Shared;

namespace MatrixBeam;

/// <summary>
///  The ETS2LA side of the matrix high beam (0.4.0, the first public version). The beam itself is drawn by the game plugin
///  matrix_standalone.dll, which works without this app. With it, two extras:
///   - the map rule: from ETS2LA's map, the vehicles on no road connected to yours (a parallel motorway, a road across a valley)
///     are listed in Local\ETS2LA_MatrixRoads_v1 and the game plugin gives them no box, so no stray rectangles from them;
///   - a settings page (Adjustments) for matrix-beam.json.
///  The work runs in the background 5 times a second, never on Tick. Log: %APPDATA%\ETS2LA\matrix-beam-plugin.log.
///  (0.2.0 drew the boxes itself into Local\ETS2LA_MatrixBeam_v1 for matrix_beam.dll; the standalone does that now, so that is gone.)
/// </summary>
public class MatrixBeamPlugin : Plugin
{
    public override PluginInformation Info => new PluginInformation
    {
        Id = "thegoldenv.matrixbeam",
        Name = "Matrix Beam",
        Description = "Helps the Matrix Standalone game plugin (matrix_standalone.dll): reads the map and leaves out the boxes of " +
                      "vehicles on roads not connected to yours, so no small rectangles appear from far-off traffic. Settings " +
                      "under Adjustments (%APPDATA%\\ETS2LA\\matrix-beam.json).",
        Version = "0.4.0",
        AuthorName = "TheGoldenV",
    };

    public override float TickRate => 10f;

    /// <summary>One line on what the map rule is doing, for the settings page (same process).</summary>
    public const string OffStatus = "the plugin is off";
    public static string Status { get; private set; } = OffStatus;
    /// <summary>The truck lock's verdict for the page (TruckCheck.Line), or OffStatus.</summary>
    public static string TruckLine { get; private set; } = OffStatus;
    private const string TruckNotificationId = "thegoldenv.matrixbeam.truck";
    private string lastTruckId = "\u0000";
    private long nextTruck;
    private volatile bool scaniaSOnly = true;
    private bool lastScaniaSOnly = true;

    private RoadsBlock? roads;
    private TrafficBlock? traffic;
    private readonly MapSource map = new();
    private readonly SkipTracker tracker = new();
    // The rule runs on a thread of its own, not in Tick or on the shared worker threads: the app's plugin loop pauses for seconds at times.
    private Thread? worker;
    private ManualResetEvent? stop;
    private readonly object stepGate = new(); // a thread still busy when the plugin goes off and on again never runs next to the new one
    private long lastRound;
    private TimeSpan lastGcPause;
    private long nextSettings, nextStatus, nextError;
    private DateTime settingsStamp = DateTime.MinValue;
    private bool roadRule = true;
    private readonly RuleParams rule = new();
    private string lastState = "";
    private List<short> lastSkip = [];
    private StreamWriter? log;
    private readonly object logGate = new();
    // since the last status line
    private int rounds, rebuilt, maxSkip;
    private double msSum, msMax;
    private readonly int[] verdictCounts = new int[6];

    public override void OnEnable()
    {
        base.OnEnable();
        OpenLog();
        try
        {
            roads = new RoadsBlock();
            roads.Write(false, [], 0);
        }
        catch (Exception e) { Note($"could not make {RoadsBlock.DefaultName}: {e.Message}; the map rule is off", warn: true); }
        traffic = new TrafficBlock();
        LoadSettings(force: true);
        Note($"on (0.4.0): map rule {(roadRule ? "on" : "off")}, {Describe()}");
        Status = "starting";
        stop?.Set(); // in case the app enables it twice
        var stopped = stop = new ManualResetEvent(false);
        worker = new Thread(() => WorkLoop(stopped)) { IsBackground = true, Name = "Matrix Beam map rule" };
        worker.Start();
        TruckLine = "waiting for the game";
        lastTruckId = "\u0000";
    }

    public override void OnDisable()
    {
        base.OnDisable();
        stop?.Set();
        worker?.Join(1000);
        worker = null;
        roads?.Dispose(); // writes "decide nothing" first: every vehicle gets its box
        roads = null;
        traffic?.Dispose();
        traffic = null;
        Status = OffStatus;
        TruckLine = OffStatus;
        try { NotificationHandler.Current.CloseNotification(TruckNotificationId); } catch { }
        Note("off: every vehicle gets its box");
        lock (logGate) { log?.Dispose(); log = null; }
    }

    public override void Tick()
    {
        if (roads == null) return;
        long now = Environment.TickCount64;
        if (now >= nextTruck) { nextTruck = now + 1000; TruckTick(); }
    }

    private void WorkLoop(ManualResetEvent stopped)
    {
        lock (stepGate)
        {
            lastRound = 0;
            while (!stopped.WaitOne(200))
            {
                long now = Environment.TickCount64;
                TimeSpan gc = GC.GetTotalPauseDuration();
                if (lastRound != 0 && now - lastRound > 1500)
                    Write($"  gap: {now - lastRound} ms between rounds (the app's memory clean-up paused it for {(gc - lastGcPause).TotalMilliseconds:F0} ms of that)");
                lastGcPause = gc;
                Work();
                lastRound = Environment.TickCount64;
            }
            map.Forget();
            tracker.Clear();
        }
    }

    private void Work()
    {
        try { Step(); }
        catch (Exception e)
        {
            long now = Environment.TickCount64;
            if (now >= nextError) { Note($"map rule failed: {e.GetType().Name}: {e.Message}", warn: true); nextError = now + 10000; }
            Publish(false, "error: " + e.Message, 0);
            map.Forget();
        }
    }

    private void Step()
    {
        var clock = Stopwatch.StartNew();
        long now = Environment.TickCount64;
        LoadSettings(force: false);
        if (!roadRule) { tracker.Clear(); Publish(false, "RoadRule is off in the settings", 0); return; }

        GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
        if (data == null || !data.sdkActive) { Publish(false, "no game", 0); return; }
        Vector3 truck = data.truckPlacement.coordinate.ToVector3();
        float angle = (float)data.truckPlacement.rotation.X * MathF.Tau;
        var forward = new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle)); // as FSD Awareness

        var vehicles = traffic?.Read();
        if (vehicles == null) { Publish(false, "no vehicle block (ETS2LA's game plugin, Local\\ETS2LATraffic)" + (traffic?.LastError is { Length: > 0 } why ? ": " + why : ""), 0); return; }

        var grid = map.Around(truck, rule.AreaM, out bool fresh);
        if (grid == null) { tracker.Clear(); Publish(false, "no map yet", vehicles.Count); return; }
        if (fresh) rebuilt++;

        RuleResult r = MapRule.Classify(grid, truck, forward, vehicles, rule);
        if (!r.Ready) { tracker.Clear(); Publish(false, r.Why, vehicles.Count); return; }
        var skip = tracker.Update(r.Verdicts, now);
        Publish(true, "active", vehicles.Count, skip);

        // what changed, for judging the rule from the log after a drive
        foreach (short id in skip.Except(lastSkip))
        {
            var v = vehicles.FirstOrDefault(x => x.Id == id);
            Write($"  left out: vehicle {id} at {Vector3.Distance(truck, v.Pos):F0} m ({Bearing(truck, forward, v.Pos)})");
        }
        foreach (short id in lastSkip.Except(skip))
        {
            var found = vehicles.Where(x => x.Id == id).ToList();
            Write(found.Count == 0 ? $"  boxed again: vehicle {id} (gone)"
                                   : $"  boxed again: vehicle {id} at {Vector3.Distance(truck, found[0].Pos):F0} m, now {(r.Verdicts.TryGetValue(id, out var vv) ? vv.ToString().ToLowerInvariant() : "unjudged")}");
        }
        lastSkip = skip;

        foreach (var v in r.Verdicts.Values) verdictCounts[(int)v]++;
        rounds++;
        maxSkip = Math.Max(maxSkip, skip.Count);
        double ms = clock.Elapsed.TotalMilliseconds;
        msSum += ms;
        msMax = Math.Max(msMax, ms);
        Status = $"active: {r.Verdicts.Count} vehicles judged, {skip.Count} left out (on roads not connected to yours)";
        if (now >= nextStatus)
        {
            nextStatus = now + 5000;
            Write($"map rule: pieces {map.Pieces} (roads {map.Roads}, junctions {map.Junctions}, {map.JunctionsWithoutLanes} without lanes), " +
                  $"truck on {r.Seeds}, nodes reached {r.Reached}, verdicts per round avg near {Avg(Verdict.Near)} off-map {Avg(Verdict.OffMap)} " +
                  $"connected {Avg(Verdict.Connected)} beside {Avg(Verdict.Beside)} unconnected {Avg(Verdict.Unconnected)} far {Avg(Verdict.Far)}, left out now {skip.Count} " +
                  $"(most {maxSkip}){(skip.Count > 0 ? " [" + string.Join(" ", skip) + "]" : "")}, {rounds} rounds {msSum / Math.Max(rounds, 1):F1}/{msMax:F1} ms, " +
                  $"area read {rebuilt}x{(map.LastError != "" ? ", last odd piece: " + map.LastError : "")}");
            rounds = rebuilt = maxSkip = 0;
            msSum = msMax = 0;
            Array.Clear(verdictCounts);
        }
    }

    /// <summary>
    ///  The truck lock (the game DLL does the work: stock high beam on anything but a Scania S). Here: the page's line, one log line
    ///  and one ETS2LA notification each time the truck changes to one that is not a Scania S.
    /// </summary>
    private void TruckTick()
    {
        try
        {
            GameTelemetryData data = GameTelemetry.Current.GetCurrentData();
            if (data == null || !data.sdkActive) { TruckLine = "no game"; return; }
            var c = data.configString;
            string id = c?.truckId ?? "";
            bool only = scaniaSOnly;
            TruckLine = TruckCheck.Line(c?.truckBrandId, c?.truckBrand, id, c?.truckName, only);
            if (id == lastTruckId && only == lastScaniaSOnly) return;
            lastTruckId = id;
            lastScaniaSOnly = only;
            Note($"truck: {TruckLine} (brand id \"{c?.truckBrandId}\", id \"{id}\")", warn: id != "" && !TruckCheck.IsScaniaS(c?.truckBrandId, id) && only);
            if (id != "" && !TruckCheck.IsScaniaS(c?.truckBrandId, id) && only)
                NotificationHandler.Current.SendNotification(new Notification
                {
                    Id = TruckNotificationId,
                    Title = "Matrix Beam: Scania S only",
                    Content = $"{TruckCheck.Display(c?.truckBrand, c?.truckName, id)} is not a Scania S, so it keeps the stock high beam. The matrix beam is made for the Scania S only.",
                    Level = NotificationLevel.Warning,
                    CloseAfter = 15,
                });
            else
                NotificationHandler.Current.CloseNotification(TruckNotificationId);
        }
        catch (Exception e) { TruckLine = "could not read the truck: " + e.Message; }
    }

    private string Avg(Verdict v) => (verdictCounts[(int)v] / (float)Math.Max(rounds, 1)).ToString("0.#");

    private static string Bearing(Vector3 truck, Vector3 forward, Vector3 at)
    {
        Vector3 d = at - truck;
        float ahead = d.X * forward.X + d.Z * forward.Z, right = d.X * -forward.Z + d.Z * forward.X;
        return $"{MathF.Atan2(right, ahead) * 180f / MathF.PI:+0;-0;0} deg, {d.Y:+0;-0;0} m up";
    }

    private void Publish(bool decided, string state, int judged, List<short>? skip = null)
    {
        try { roads?.Write(decided, skip ?? [], judged); }
        catch (Exception e) { state += $" (could not write the block: {e.Message})"; }
        if (!decided)
        {
            Status = "not deciding (" + state + "): every vehicle gets its box";
            if (lastSkip.Count > 0) { Write("  every vehicle boxed again"); lastSkip = []; }
        }
        if (state != lastState)
        {
            Note(decided ? "map rule ACTIVE: vehicles on roads not connected to yours get no box"
                         : $"map rule not deciding ({state}): every vehicle gets its box");
            lastState = state;
        }
    }

    private void LoadSettings(bool force)
    {
        long now = Environment.TickCount64;
        if (!force && now < nextSettings) return;
        nextSettings = now + 1000;
        var stamp = SettingsFile.Stamp();
        if (!force && stamp == settingsStamp) return;
        settingsStamp = stamp;
        try
        {
            var root = SettingsFile.ReadAll();
            roadRule = SettingsFile.Bool(root, "RoadRule", true);
            scaniaSOnly = SettingsFile.Bool(root, "ScaniaSOnly", true);
            rule.RangeM = Math.Clamp(SettingsFile.Number(root, "RangeM", 170f), 20f, 1000f);
            rule.NearM = Math.Clamp(SettingsFile.Number(root, "RoadRuleNearM", 50f), 0f, 500f);
            rule.LaneM = Math.Clamp(SettingsFile.Number(root, "RoadRuleLaneM", 5f), 1f, 30f);
            rule.BesideM = Math.Clamp(SettingsFile.Number(root, "RoadRuleBesideM", 35f), 0f, 200f);
            rule.Detour = Math.Clamp(SettingsFile.Number(root, "RoadRuleDetour", 1.3f), 1f, 5f);
            rule.DetourExtraM = Math.Clamp(SettingsFile.Number(root, "RoadRuleDetourExtraM", 60f), 0f, 1000f);
            if (!force) Note($"settings changed: map rule {(roadRule ? "on" : "off")}, {Describe()}");
        }
        catch (Exception e)
        {
            settingsStamp = DateTime.MinValue; // tried again in a second
            if (now >= nextError) { Note($"settings unreadable ({e.Message}), previous kept", warn: true); nextError = now + 10000; }
        }
    }

    private string Describe() =>
        $"range {SettingsFile.F(rule.RangeM)} m, always boxed within {SettingsFile.F(rule.NearM)} m, lane {SettingsFile.F(rule.LaneM)} m, " +
        $"beside {SettingsFile.F(rule.BesideM)} m, detour x{SettingsFile.F(rule.Detour)} + {SettingsFile.F(rule.DetourExtraM)} m, map read within {SettingsFile.F(rule.AreaM)} m";

    private void OpenLog()
    {
        try
        {
            string path = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "ETS2LA", "matrix-beam-plugin.log");
            Directory.CreateDirectory(Path.GetDirectoryName(path)!);
            if (new FileInfo(path) is { Exists: true, Length: > 5 << 20 }) // over 5 MB: start a new one and keep the one before
                try { File.Move(path, path + ".old", overwrite: true); } catch (IOException) { }
            lock (logGate) log = new StreamWriter(new FileStream(path, FileMode.Append, FileAccess.Write, FileShare.ReadWrite)) { AutoFlush = true };
        }
        catch (Exception e) { Logger.Warn($"Matrix Beam: log file: {e.Message}"); }
    }

    private void Write(string line)
    {
        lock (logGate) log?.WriteLine($"{DateTime.Now:HH:mm:ss.fff} {line}");
    }

    private void Note(string line, bool warn = false)
    {
        if (warn) Logger.Warn($"Matrix Beam: {line}"); else Logger.Info($"Matrix Beam: {line}");
        Write(line);
    }
}
