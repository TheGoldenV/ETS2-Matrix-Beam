using System.Reflection;
using System.Runtime.Loader;
using System.Text.Json.Nodes;
using Microsoft.AspNetCore.Components;
using Microsoft.AspNetCore.Components.Web;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Logging;
using Microsoft.JSInterop;
using MatrixBeam;

string ets2la = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "current");
AssemblyLoadContext.Default.Resolving += (_, n) =>
{
    string p = Path.Combine(ets2la, n.Name + ".dll");
    return File.Exists(p) ? AssemblyLoadContext.Default.LoadFromAssemblyPath(p) : null;
};

return await Checks.Run();

static class Checks
{
    public static async Task<int> Run()
    {
        int failures = 0;
        void Check(bool ok, string what) { Console.WriteLine($"{(ok ? "ok  " : "FAIL")}  {what}"); if (!ok) failures++; }

        // 1. The Plugin Manager's own test (ETS2LA.UI Manager.HasRoute): any type that is an IComponent and has a
        //    RouteAttribute whose Template equals "/plugins/adjustments/" + the plugin's Id, ignoring case.
        var asm = typeof(MatrixBeamPlugin).Assembly;
        string id = new MatrixBeamPlugin().Info.Id;
        string expected = "/plugins/adjustments/" + id;
        var page = asm.GetTypes().Where(t => typeof(IComponent).IsAssignableFrom(t))
                      .FirstOrDefault(t => t.GetCustomAttributes<RouteAttribute>().Any(a => string.Equals(a.Template, expected, StringComparison.OrdinalIgnoreCase)));
        Check(page != null, $"the Plugin Manager's route check finds a page for {expected}");
        Check(new MatrixBeamPlugin().Info.PluginPageButtonName == "Adjustments", "the button is labelled Adjustments");
        var comps = typeof(ETS2LA.UI.Shared.Components.Switch).Assembly;
        Check(page != null && page.Assembly.GetReferencedAssemblies().All(a => a.Name != "MatrixBeam"), "page type loaded from the plugin assembly");
        Check(typeof(ComponentBase).Assembly == typeof(ETS2LA.UI.Shared.Components.Switch).BaseType!.Assembly,
              "the page's ComponentBase and ETS2LA's Switch come from one Microsoft.AspNetCore.Components (one RouteAttribute type)");

        // 2. A real render with the real Switch, Slider and SectionTitle: a wrong parameter name or type throws here.
        string dir = Path.Combine(AppContext.BaseDirectory, "tmp-" + Environment.ProcessId);
        Directory.CreateDirectory(dir);
        SettingsFile.FilePath = Path.Combine(dir, "matrix-beam.json");
        File.WriteAllText(SettingsFile.FilePath, "{ \"Mode\": \"matrix\", \"MatrixMarginDeg\": 1.7, \"rangem\": 250, \"MinSpeedKmh\": 0, \"DepthGateTestHotkey\": \"Ctrl+Alt+Shift+F8\", \"Lamp\": { \"FovDeg\": 70 } }");

        var services = new ServiceCollection().AddLogging().AddSingleton<IJSRuntime, FakeJs>().BuildServiceProvider();
        async Task<string> Render()
        {
            await using var renderer = new HtmlRenderer(services, services.GetRequiredService<ILoggerFactory>());
            return await renderer.Dispatcher.InvokeAsync(async () => (await renderer.RenderComponentAsync(page!, ParameterView.Empty)).ToHtmlString());
        }
        string html = await Render();
        Console.WriteLine("---- html ----\n" + html + "\n--------------");
        foreach (var t in new[] { "Map rule (needs this app running)", "Beam", "High-speed cornering light", "Demonstration", "Map rule", "Always box within",
                                  "Range", "Low beam only below", "Box margin", "Depth gate", "Cornering light", "Dead zone", "Strength", "At most",
                                  "Judge the bend from the turn rate", "Demo mode" })
            Check(html.Contains(t), $"the page shows '{t}'");
        Check(html.Contains("the plugin is off"), "the page shows the map rule's status line");

        // 3. The controls' callbacks, as the Switch and the Slider call them: one key changes, every other stays as the user set it.
        var inst = (Adjustments)Activator.CreateInstance(page!)!;
        var init = typeof(ComponentBase).GetMethod("OnInitialized", BindingFlags.Instance | BindingFlags.NonPublic)!;
        init.Invoke(inst, null);
        Check(inst.Number("MatrixMarginDeg") == 1.7f && inst.Number("RangeM") == 250f && inst.Number("MinSpeedKmh") == 0f, "the page reads the user's values (margin 1.7, range 250 as 'rangem', min speed 0)");
        Check(inst.Flag("RoadRule") && inst.Number("RoadRuleNearM") == 50f && inst.Flag("Cornering") && inst.Flag("CornerTurnRate"), "keys missing from the file show the game plugin's defaults");
        inst.SetFlag("RoadRule", false);
        inst.SetNumber("RangeM", 180f);
        inst.SetNumber("CornerGain", 2.5f);
        inst.SetFlag("CornerTurnRate", true);
        var root = JsonNode.Parse(File.ReadAllText(SettingsFile.FilePath))!.AsObject();
        Check(root["RoadRule"]?.GetValue<bool>() == false, "the map rule switch writes RoadRule false");
        Check(root["rangem"]?.GetValue<double>() == 180 && !root.ContainsKey("RangeM"), "the range slider writes over 'rangem' as the file spells it");
        Check(root["CornerGain"]?.GetValue<double>() == 2.5, "the strength slider writes CornerGain 2.5");
        Check(root["CornerSource"]?.GetValue<string>() == "turnrate", "the turn-rate switch writes CornerSource turnrate");
        Check(root["MatrixMarginDeg"]?.GetValue<double>() == 1.7 && root["Mode"]?.GetValue<string>() == "matrix" && root["Lamp"]?["FovDeg"]?.GetValue<int>() == 70 &&
              root["DepthGateTestHotkey"]?.GetValue<string>() == "Ctrl+Alt+Shift+F8", "the user's other values (margin, mode, lamp FOV, a hotkey) are untouched");
        string after = await Render();
        Check(after != html, "the page renders the new values");
        inst.SetFlag("CornerTurnRate", false);
        Check(JsonNode.Parse(File.ReadAllText(SettingsFile.FilePath))!["CornerSource"]?.GetValue<string>() == "steering" && !File.Exists(SettingsFile.FilePath + ".tmp"),
              "turn-rate off writes CornerSource steering and leaves no temp file");

        // 4. No file at all: a change writes that key alone (the game plugin fills in its own defaults; nothing like 0.2's Mode calibrate).
        File.Delete(SettingsFile.FilePath);
        inst.SetFlag("DemoMode", true);
        var fresh = JsonNode.Parse(File.ReadAllText(SettingsFile.FilePath))!.AsObject();
        Check(fresh.Count == 1 && fresh["DemoMode"]?.GetValue<bool>() == true, "no file: it is created with DemoMode alone");

        // 5. A file that does not parse is left alone and the page says so instead of overwriting it.
        File.WriteAllText(SettingsFile.FilePath, "{ this is half saved");
        var before = File.ReadAllText(SettingsFile.FilePath);
        var broken = (Adjustments)Activator.CreateInstance(page!)!;
        broken.SetFlag("DemoMode", false);
        Check(File.ReadAllText(SettingsFile.FilePath) == before, "an unreadable file is never overwritten");
        string brokenHtml = await Render();
        Check(brokenHtml.Contains("Could not read matrix-beam.json"), "...and the page shows the error");

        Directory.Delete(dir, true);
        Console.WriteLine(failures == 0 ? "PASSED" : $"FAILED: {failures}");
        return failures;
    }
}

/// <summary>The real app has a browser behind this; the tooltip icon in the Switch only asks it for layout.</summary>
sealed class FakeJs : IJSRuntime
{
    public ValueTask<T> InvokeAsync<T>(string identifier, object?[]? args) => default;
    public ValueTask<T> InvokeAsync<T>(string identifier, CancellationToken cancellationToken, object?[]? args) => default;
}
