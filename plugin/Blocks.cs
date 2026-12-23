using System.IO.MemoryMappedFiles;
using System.Numerics;

namespace MatrixBeam;

/// <summary>
///  The map rule's answer for the game plugin (matrix_standalone.dll, core.h read_roads): Local\ETS2LA_MatrixRoads_v1, 4096 bytes.
///    0 u32 magic 'MXR1'   4 u32 version 1   8 u64 writer ms (Environment.TickCount64 = the DLL's GetTickCount64)
///   16 i32 seq (odd while writing)   20 u32 state (0 = decide nothing, 1 = decided)   24 u32 count   28 u32 vehicles judged
///   32 i16 ids[count]: the vehicles to leave out.
///  The DLL ignores the block once it is 10 s old, so a killed or hung app means every vehicle gets its box again.
/// </summary>
public sealed class RoadsBlock : IDisposable
{
    public const string DefaultName = "Local\\ETS2LA_MatrixRoads_v1";
    public const int Bytes = 4096, MaxIds = 2000;
    public const uint Magic = 0x3152584D; // "MXR1"

    private readonly MemoryMappedFile file;
    private readonly MemoryMappedViewAccessor view;
    private int seq;

    public RoadsBlock(string name = DefaultName)
    {
        file = MemoryMappedFile.CreateOrOpen(name, Bytes, MemoryMappedFileAccess.ReadWrite);
        view = file.CreateViewAccessor(0, Bytes, MemoryMappedFileAccess.ReadWrite);
        seq = view.ReadInt32(16) & ~1;
    }

    public void Write(bool decided, IReadOnlyList<short> skip, int judged)
    {
        int n = Math.Min(skip.Count, MaxIds);
        seq |= 1;
        view.Write(16, seq);
        Thread.MemoryBarrier();
        view.Write(0, Magic);
        view.Write(4, 1u);
        view.Write(8, (ulong)Environment.TickCount64);
        view.Write(20, decided ? 1u : 0u);
        view.Write(24, (uint)(decided ? n : 0));
        view.Write(28, (uint)Math.Max(judged, 0));
        for (int i = 0; i < n && decided; i++) view.Write(32 + 2 * i, skip[i]);
        Thread.MemoryBarrier();
        seq += 1;
        view.Write(16, seq);
    }

    /// <summary>What the block says now (for the settings page), or null without one.</summary>
    public static (bool Decided, int Count, int Judged, long AgeMs)? Peek(string name = DefaultName)
    {
        try
        {
            using var f = MemoryMappedFile.OpenExisting(name, MemoryMappedFileRights.Read);
            using var v = f.CreateViewAccessor(0, Bytes, MemoryMappedFileAccess.Read);
            if (v.ReadUInt32(0) != Magic) return null;
            long age = Environment.TickCount64 - (long)v.ReadUInt64(8);
            return (v.ReadUInt32(20) == 1, (int)v.ReadUInt32(24), (int)v.ReadUInt32(28), age);
        }
        catch { return null; }
    }

    public void Dispose()
    {
        try { Write(false, [], 0); } catch { }
        view.Dispose();
        file.Dispose();
    }
}

/// <summary>
///  Reads the vehicles straight from ETS2LA's game plugin block (Local\ETS2LATraffic), the same bytes and the same ids the game
///  plugin reads (core.h parts_of): 39 records of 174 bytes, position = 3 floats at 0, id = int16 at 50. Only the vehicles
///  themselves (their trailers follow them in the DLL).
/// </summary>
public sealed class TrafficBlock : IDisposable
{
    public const string DefaultName = "Local\\ETS2LATraffic";
    private const int Bytes = 6800, Slots = 39, Record = 174;
    private readonly string name;
    private MemoryMappedFile? file;
    private MemoryMappedViewAccessor? view;
    // null: never. (0.3.0 and 0.3.1 used long.MinValue here: "now - MinValue" overflows to a negative number, so the block was never
    // even tried and the map rule never decided anything.)
    private long? openedAt, triedAt;
    /// <summary>Why the block could not be opened the last time, or "".</summary>
    public string LastError { get; private set; } = "";
    private readonly byte[] buf = new byte[Bytes];

    public TrafficBlock(string name = DefaultName) { this.name = name; }

    public bool Open => view != null;

    /// <summary>The vehicles with a position, or null without the block. Opened afresh every 3 s (the writer may have made a new one).</summary>
    public List<(short Id, Vector3 Pos)>? Read()
    {
        long now = Environment.TickCount64;
        if ((view == null || openedAt is not long o1 || now - o1 >= 3000) && (triedAt is not long t1 || now - t1 >= 1500))
        {
            triedAt = now;
            try
            {
                var f = MemoryMappedFile.OpenExisting(name, MemoryMappedFileRights.Read);
                var v = f.CreateViewAccessor(0, Bytes, MemoryMappedFileAccess.Read);
                Close();
                file = f;
                view = v;
                openedAt = now;
                LastError = "";
            }
            catch (Exception e) { LastError = $"{e.GetType().Name}: {e.Message}"; } // keep the old view, if any
        }
        if (view == null) return null;
        view.ReadArray(0, buf, 0, Bytes);
        var list = new List<(short, Vector3)>();
        for (int i = 0; i < Slots; i++)
        {
            int o = i * Record;
            var pos = new Vector3(BitConverter.ToSingle(buf, o), BitConverter.ToSingle(buf, o + 4), BitConverter.ToSingle(buf, o + 8));
            if (pos == Vector3.Zero || !float.IsFinite(pos.X) || !float.IsFinite(pos.Y) || !float.IsFinite(pos.Z)) continue;
            list.Add((BitConverter.ToInt16(buf, o + 50), pos));
        }
        return list;
    }

    private void Close()
    {
        view?.Dispose(); view = null;
        file?.Dispose(); file = null;
    }

    public void Dispose() => Close();
}
