using Microsoft.AspNetCore.Components;
using Microsoft.AspNetCore.Components.Rendering;
using ETS2LA.UI.Shared.Components;

namespace MatrixBeam;

/// <summary>
///  The plugin's "Adjustments" page in ETS2LA (the plugin card shows the button for a component in the plugin's DLL whose route
///  is /plugins/adjustments/&lt;plugin id&gt;). Plain C# instead of Razor: it builds the same render tree.
///
///  Every control changes one key of %APPDATA%\ETS2LA\matrix-beam.json (SettingsFile keeps the rest). The game plugin
///  (matrix_standalone.dll) and this plugin re-read the file within a second, so a change shows while driving. Defaults shown
///  for a missing key are the game plugin's own.
/// </summary>
[Route("/plugins/adjustments/thegoldenv.matrixbeam")]
public sealed class Adjustments : ComponentBase, IDisposable
{
    private sealed record SwitchDef(string Key, bool Default, string Title, string Help);
    private sealed record SliderDef(string Key, float Default, string Title, string Help, string Suffix, float Min, float Max, float Step);

    private static readonly (string Section, string? Note, object[] Controls)[] Layout =
    [
        ("Map rule (needs this app running)",
         "Leaves out the boxes of vehicles on roads that are not connected to yours: a parallel motorway, a road across a valley, " +
         "a road behind a hill that only joins far away. Those made the small far-off rectangles. Without ETS2LA running every vehicle " +
         "gets its box, as before.",
         [
             new SwitchDef("RoadRule", true, "Map rule", "Use ETS2LA's map to leave out vehicles on roads not connected to yours."),
             new SliderDef("RoadRuleNearM", 50f, "Always box within", "Vehicles nearer than this always get their box, whatever the map says.", " m", 20f, 200f, 5f),
         ]),
        ("Beam",
         null,
         [
             new SliderDef("RangeM", 170f, "Range", "Vehicles further than this get no box (the game's high beam reaches about 220 m).", " m", 100f, 400f, 10f),
             new SliderDef("MinSpeedKmh", 0f, "Low beam only below", "Below this speed the whole high beam is covered. 0: the matrix beam works at every speed.", " km/h", 0f, 120f, 5f),
             new SliderDef("MatrixMarginDeg", 0.6f, "Box margin", "How much wider and taller than the vehicle each box is, in degrees (1 degree is about 3.5 m at 200 m).", "°", 0f, 3f, 0.1f),
             new SwitchDef("DepthGate", true, "Depth gate", "A box darkens only what is at or beyond its vehicle, so trees and walls in front of a car stay lit."),
         ]),
        ("High-speed cornering light",
         null,
         [
             new SwitchDef("Cornering", true, "Cornering light", "Above the speed below, the bright part of the high beam reaches into the bend."),
             new SliderDef("CornerMinSpeedKmh", 15f, "From", "The cornering light works from this speed (3 km/h less on the way down).", " km/h", 0f, 120f, 5f),
             new SliderDef("CornerDeadzoneDeg", 5f, "Dead zone", "While the bend ahead is less than this off straight, nothing happens.", "°", 0f, 15f, 0.5f),
             new SliderDef("CornerGain", 2f, "Strength", "Past the dead zone the beam reaches this many times the extra bend further into it.", "x", 0.5f, 4f, 0.1f),
             new SliderDef("CornerMaxDeg", 20f, "At most", "The furthest the beam reaches into a bend.", "°", 0f, 25f, 1f),
             new SwitchDef("CornerTurnRate", true, "Judge the bend from the turn rate",
                           "On (the default): from how fast the truck is turning. Off: from the steered wheels. Try the other one if the light reacts " +
                           "too little in bends."),
         ]),
        ("Demonstration",
         "For showing people that the matrix beam works. The road in front of every shaded vehicle stays dark while this is on, so turn it off for normal driving.",
         [
             new SwitchDef("DemoMode", false, "Demo mode", "Draws a dark triangle on the road from your truck up to each vehicle the matrix beam is shading, like a real matrix headlight shows in fog."),
         ]),
    ];

    private readonly Dictionary<string, bool> flags = new();
    private readonly Dictionary<string, float> numbers = new();
    private string? error;
    private string status = "";
    private string truck = "";
    private Timer? timer;

    protected override void OnInitialized()
    {
        Reload();
        status = CurrentStatus();
        truck = MatrixBeamPlugin.TruckLine;
        timer = new Timer(_ =>
        {
            string s = CurrentStatus(), t = MatrixBeamPlugin.TruckLine;
            if (s == status && t == truck) return;
            status = s;
            truck = t;
            _ = InvokeAsync(StateHasChanged);
        }, null, 1000, 1000);
    }

    public void Dispose() => timer?.Dispose();

    /// <summary>The plugin's own line when this page shares it; otherwise (a page loaded apart from the plugin) what its block says.</summary>
    private static string CurrentStatus()
    {
        string own = MatrixBeamPlugin.Status;
        if (own != MatrixBeamPlugin.OffStatus) return own;
        var b = RoadsBlock.Peek();
        if (b == null) return "the plugin is off";
        var (decided, count, judged, ageMs) = b.Value;
        if (ageMs > 10000) return "not running (its last word is " + ageMs / 1000 + " s old): every vehicle gets its box";
        return decided ? $"active: {judged} vehicles judged, {count} left out (on roads not connected to yours)" : "not deciding: every vehicle gets its box";
    }

    private void Reload()
    {
        try
        {
            var root = SettingsFile.ReadAll();
            foreach (var (_, _, controls) in Layout)
                foreach (var c in controls)
                    switch (c)
                    {
                        case SwitchDef sw when sw.Key == "CornerTurnRate":
                            flags[sw.Key] = string.Equals(SettingsFile.Text(root, "CornerSource", "turnrate"), "turnrate", StringComparison.OrdinalIgnoreCase);
                            break;
                        case SwitchDef sw: flags[sw.Key] = SettingsFile.Bool(root, sw.Key, sw.Default); break;
                        case SliderDef sl: numbers[sl.Key] = Math.Clamp(SettingsFile.Number(root, sl.Key, sl.Default), sl.Min, sl.Max); break;
                    }
            error = null;
        }
        catch (Exception e) { error = $"Could not read matrix-beam.json: {e.Message}"; }
    }

    /// <summary>Public so a test can call it the way the switch does.</summary>
    public void SetFlag(string key, bool value)
    {
        try
        {
            if (key == "CornerTurnRate") SettingsFile.WriteText("CornerSource", value ? "turnrate" : "steering");
            else SettingsFile.WriteBool(key, value);
            flags[key] = value;
            error = null;
        }
        catch (Exception e) { error = $"Could not save matrix-beam.json: {e.Message}"; }
    }

    /// <summary>Public so a test can call it the way the slider does when let go.</summary>
    public void SetNumber(string key, float value)
    {
        try
        {
            SettingsFile.WriteNumber(key, value);
            numbers[key] = value;
            error = null;
        }
        catch (Exception e) { error = $"Could not save matrix-beam.json: {e.Message}"; }
    }

    public bool Flag(string key) => flags.TryGetValue(key, out bool v) && v;
    public float Number(string key) => numbers.TryGetValue(key, out float v) ? v : float.NaN;

    protected override void BuildRenderTree(RenderTreeBuilder b)
    {
        b.OpenElement(0, "div");
        b.AddAttribute(1, "class", "flex flex-col w-full p-5 px-8 gap-3");

        b.OpenElement(2, "p");
        b.AddAttribute(3, "class", "text-sm opacity-70");
        b.AddContent(4, "Map rule: " + status + ". Changes take effect within a second, also while driving.");
        b.CloseElement();

        bool truckBad = truck.Contains("NOT a Scania S") || truck.Contains("not a Scania S");
        b.OpenElement(5, "p");
        b.AddAttribute(6, "class", truckBad ? "text-sm text-red-400" : "text-sm opacity-70");
        b.AddContent(7, "Truck: " + truck + ". The matrix beam works on the Scania S only.");
        b.CloseElement();

        foreach (var (section, note, controls) in Layout)
        {
            b.OpenRegion(10);
            b.OpenComponent<SectionTitle>(0);
            b.AddComponentParameter(1, nameof(SectionTitle.Title), section);
            b.CloseComponent();
            if (note != null)
            {
                b.OpenElement(2, "p");
                b.AddAttribute(3, "class", "text-sm opacity-70");
                b.AddContent(4, note);
                b.CloseElement();
            }
            foreach (var c in controls)
            {
                b.OpenRegion(5);
                switch (c)
                {
                    case SwitchDef sw:
                        b.OpenComponent<Switch>(0);
                        b.SetKey(sw.Key);
                        b.AddComponentParameter(1, nameof(Switch.Title), sw.Title);
                        b.AddComponentParameter(2, nameof(Switch.Description), sw.Help); // shown as a hover tooltip
                        b.AddComponentParameter(3, nameof(Switch.Value), Flag(sw.Key));
                        b.AddComponentParameter(4, nameof(Switch.ValueChanged), EventCallback.Factory.Create<bool>(this, v => SetFlag(sw.Key, v)));
                        b.CloseComponent();
                        break;
                    case SliderDef sl:
                        b.OpenComponent<Slider>(10);
                        b.SetKey(sl.Key);
                        b.AddComponentParameter(11, nameof(Slider.Title), sl.Title);
                        b.AddComponentParameter(12, nameof(Slider.Description), sl.Help);
                        b.AddComponentParameter(13, nameof(Slider.Suffix), sl.Suffix);
                        b.AddComponentParameter(14, nameof(Slider.Min), sl.Min);
                        b.AddComponentParameter(15, nameof(Slider.Max), sl.Max);
                        b.AddComponentParameter(16, nameof(Slider.Step), sl.Step);
                        b.AddComponentParameter(17, nameof(Slider.Value), Number(sl.Key));
                        // saved on every change, not only when let go: the file write is small and both readers look once a second
                        b.AddComponentParameter(18, nameof(Slider.ValueChanged), EventCallback.Factory.Create<float>(this, v => SetNumber(sl.Key, v)));
                        b.AddComponentParameter(19, nameof(Slider.ValueSubmitted), EventCallback.Factory.Create<float>(this, v => SetNumber(sl.Key, v)));
                        b.CloseComponent();
                        break;
                }
                b.CloseRegion();
            }
            b.CloseRegion();
        }

        if (error != null)
        {
            b.OpenElement(20, "p");
            b.AddAttribute(21, "class", "text-sm text-red-400");
            b.AddContent(22, error);
            b.CloseElement();
        }
        b.CloseElement();
    }
}
