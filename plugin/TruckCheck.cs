namespace MatrixBeam;

/// <summary>
///  The truck lock, as the game DLL has it (core.h is_scania_s): the lamp geometry, the defaults and the lamp-aim mod are the
///  Scania S's, so the matrix beam works only on that truck. The game names the truck in its telemetry configuration: brand id
///  "scania" and an id with "scania.s_2016" in it (with or without a "vehicle." prefix). Same rule here and in the DLL; the tests
///  check both against the same cases.
/// </summary>
public static class TruckCheck
{
    public static bool IsScaniaS(string? brandId, string? id)
    {
        string b = (brandId ?? "").Trim().ToLowerInvariant(), i = (id ?? "").Trim().ToLowerInvariant();
        if (i.Contains("scania.s_2016")) return true;
        return b == "scania" && i.Contains("s_2016");
    }

    /// <summary>The truck's name for people: "Scania S", "DAF XF", or the id when the game gave no brand or name.</summary>
    public static string Display(string? brand, string? name, string? id)
    {
        string s = $"{brand?.Trim()} {name?.Trim()}".Trim();
        return s.Length > 0 ? s : (id ?? "").Trim();
    }

    /// <summary>The line the page shows (and the plugin logs). id empty: no truck yet.</summary>
    public static string Line(string? brandId, string? brand, string? id, string? name, bool scaniaSOnly)
    {
        if (string.IsNullOrWhiteSpace(id)) return "no truck yet (the game has not named one)";
        string who = Display(brand, name, id);
        if (IsScaniaS(brandId, id)) return $"{who}: supported";
        return scaniaSOnly
            ? $"{who}: NOT a Scania S. The matrix beam is made for the Scania S only, so this truck keeps the stock high beam (it blinks 3 times when switched on)"
            : $"{who}: not a Scania S, but ScaniaSOnly is false in the settings file, so the matrix beam works with the Scania's numbers (boxes will be off)";
    }
}
