using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace MatrixBeam;

/// <summary>
///  %APPDATA%\ETS2LA\matrix-beam.json, shared with the game plugin (matrix_standalone.dll), which re-reads it within a second
///  and owns its defaults. This side only ever reads keys and changes ONE key at a time, keeping every other key (the user may
///  have edited them by hand, and most of them are the game plugin's alone). Keys match without regard to case, as in the DLL.
///  A missing file is never filled with defaults from here: a change writes a file with that one key, the DLL fills in the rest.
/// </summary>
public static class SettingsFile
{
    public static string FilePath { get; set; } = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "ETS2LA", "matrix-beam.json");

    private static readonly JsonDocumentOptions DocOptions = new() { CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true };
    private static readonly JsonSerializerOptions Indented = new() { WriteIndented = true };
    private static readonly object Gate = new();

    /// <summary>The file's keys (null without a file). Throws when the file does not parse.</summary>
    public static JsonObject? ReadAll()
    {
        lock (Gate)
        {
            if (!File.Exists(FilePath)) return null;
            return JsonNode.Parse(File.ReadAllText(FilePath), documentOptions: DocOptions)?.AsObject()
                   ?? throw new InvalidDataException("the settings file is not a JSON object");
        }
    }

    private static JsonNode? Find(JsonObject? root, string key) =>
        root?.FirstOrDefault(kv => string.Equals(kv.Key, key, StringComparison.OrdinalIgnoreCase)).Value;

    public static bool Bool(JsonObject? root, string key, bool fallback) =>
        Find(root, key) is JsonValue v && v.GetValueKind() is JsonValueKind.True or JsonValueKind.False ? v.GetValue<bool>() : fallback;

    public static float Number(JsonObject? root, string key, float fallback) =>
        Find(root, key) is JsonValue v && v.GetValueKind() == JsonValueKind.Number ? (float)v.GetValue<double>() : fallback;

    public static string Text(JsonObject? root, string key, string fallback) =>
        Find(root, key) is JsonValue v && v.GetValueKind() == JsonValueKind.String ? v.GetValue<string>() : fallback;

    public static void WriteBool(string key, bool value) => Write(key, JsonValue.Create(value));
    public static void WriteNumber(string key, float value) => Write(key, JsonValue.Create(Math.Round((double)value, 3)));
    public static void WriteText(string key, string value) => Write(key, JsonValue.Create(value));

    /// <summary>Changes one key; the rest stays. A file that does not parse is left alone and the error is thrown. Comments are lost.</summary>
    private static void Write(string key, JsonNode value)
    {
        lock (Gate)
        {
            var root = ReadAll() ?? new JsonObject();
            string existing = root.Select(kv => kv.Key).FirstOrDefault(k => string.Equals(k, key, StringComparison.OrdinalIgnoreCase)) ?? key;
            root[existing] = value;
            Directory.CreateDirectory(Path.GetDirectoryName(FilePath)!);
            string tmp = FilePath + ".tmp";
            File.WriteAllText(tmp, root.ToJsonString(Indented));
            // the game plugin and this plugin read the file without delete sharing: a replace during a read fails, so try again shortly
            for (int attempt = 1; ; attempt++)
            {
                try { File.Move(tmp, FilePath, overwrite: true); break; }
                catch (IOException) when (attempt < 5) { Thread.Sleep(25); }
                catch (UnauthorizedAccessException) when (attempt < 5) { Thread.Sleep(25); }
            }
        }
    }

    public static DateTime Stamp()
    {
        try { return File.Exists(FilePath) ? File.GetLastWriteTimeUtc(FilePath) : default; }
        catch { return default; }
    }

    public static string F(float v) => v.ToString("0.###", CultureInfo.InvariantCulture);
}
