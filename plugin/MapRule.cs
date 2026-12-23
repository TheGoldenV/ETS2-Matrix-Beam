using System.Numerics;

namespace MatrixBeam;

/// <summary>One road or junction piece from the map, already placed in the world (MapSource.cs makes these).</summary>
public sealed class RoadItem
{
    public ulong Uid;
    public bool Junction;
    /// <summary>The map nodes it joins (a road two, a junction any number) and where they are.</summary>
    public ulong[] Nodes = [];
    public Vector3[] NodePos = [];
    /// <summary>Its lanes as world polylines (x right, y up, z), points a few metres apart.</summary>
    public List<Vector3[]> Lanes = [];
}

public enum Verdict
{
    Near,        // close to the truck: always boxed
    OffMap,      // no lane under it (parking, a yard, a map gap): boxed, nothing is known
    Connected,   // on a road you can reach from yours about as far by road as it is in a straight line: boxed
    Beside,      // on a road running alongside one of those (the other carriageway): boxed
    Unconnected, // none of these: no box (after the hysteresis in SkipTracker)
    Far,         // beyond RangeM + JudgeExtraM: not judged (the game plugin draws no box that far anyway)
}

public sealed class RuleParams
{
    public float RangeM = 170f;    // the matrix beam's range (RangeM): only roads up to about this far matter
    public float NearM = 50f;      // RoadRuleNearM: always boxed within this
    public float LaneM = 5f;       // RoadRuleLaneM: a vehicle further than this from every lane is off the map
    public float BesideM = 35f;    // RoadRuleBesideM: a parallel road this close to a connected one counts as connected
    public float HeightM = 6f;     // lanes more than this above or below do not count (bridges, tunnels)
    public float SeedM = 8f;       // the truck's own road: a lane within this
    public float Detour = 1.3f;    // connected: by road at most Detour x the straight distance + DetourExtraM
    public float DetourExtraM = 60f;
    /// <summary>Vehicles are judged this far beyond RangeM, so one on a road not connected to yours is confirmed (SkipTracker: about a
    /// second) before it comes into range: it never gets a box for that second.</summary>
    public float JudgeExtraM = 100f;
    public float JudgeM => RangeM + JudgeExtraM;
    /// <summary>The longest road distance looked at: what a connected path to a vehicle JudgeM away may be.</summary>
    public float BudgetM => JudgeM * Detour + DetourExtraM;
    /// <summary>How far round the truck the map is read: every road such a path can use.</summary>
    public float AreaM => BudgetM + 20f;
}

public sealed class RuleResult
{
    public bool Ready;                 // false: the truck is on no mapped lane (or no map): decide nothing, every vehicle gets its box
    public string Why = "";
    public int Seeds;                  // pieces the truck is on
    public int Reached;                // map nodes reached by road within the budget
    public Dictionary<short, Verdict> Verdicts = new();
}

/// <summary>
///  The map rule. Which vehicles are on a road connected to the truck's? Not "is it on a lane": every car is. It is
///  connectivity: from the piece(s) the truck is on, walk the road network through shared map nodes, costing each step by
///  its length. A vehicle is connected when its piece can be reached by road within Detour x its straight-line distance
///  + DetourExtraM. A road across a valley, a parallel motorway, a road behind a hill that joins only far away, a hairpin
///  above: not connected. Junctions ahead are reached, so cross traffic keeps its boxes. Every doubt falls towards a box.
/// </summary>
public static class MapRule
{
    private readonly record struct Seg(int Item, Vector3 A, Vector3 B);

    /// <summary>A grid of lane segments (cells CellM wide in x and z), for nearest-lane questions.</summary>
    public sealed class LaneGrid
    {
        private const float CellM = 8f;
        private readonly Dictionary<long, List<Seg>> cells = new();
        public readonly IReadOnlyList<RoadItem> Items;

        public LaneGrid(IReadOnlyList<RoadItem> items)
        {
            Items = items;
            for (int i = 0; i < items.Count; i++)
                foreach (var lane in items[i].Lanes)
                    for (int k = 0; k + 1 < lane.Length; k++)
                    {
                        Vector3 a = lane[k], b = lane[k + 1];
                        if (!Finite(a) || !Finite(b)) continue;
                        int x0 = Cell(MathF.Min(a.X, b.X)), x1 = Cell(MathF.Max(a.X, b.X));
                        int z0 = Cell(MathF.Min(a.Z, b.Z)), z1 = Cell(MathF.Max(a.Z, b.Z));
                        if ((long)(x1 - x0 + 1) * (z1 - z0 + 1) > 64) continue; // a broken piece (a segment hundreds of metres long)
                        for (int x = x0; x <= x1; x++)
                            for (int z = z0; z <= z1; z++)
                            {
                                long key = Key(x, z);
                                if (!cells.TryGetValue(key, out var list)) cells[key] = list = new();
                                list.Add(new Seg(i, a, b));
                            }
                    }
        }

        private static int Cell(float v) => (int)MathF.Floor(v / CellM);
        private static long Key(int x, int z) => ((long)x << 32) ^ (uint)z;
        private static bool Finite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);

        /// <summary>Every lane segment whose nearest point is within radius in x/z and within height in y.</summary>
        public void Near(Vector3 p, float radius, float height, Action<int, float, Vector3> found)
        {
            int x0 = Cell(p.X - radius), x1 = Cell(p.X + radius), z0 = Cell(p.Z - radius), z1 = Cell(p.Z + radius);
            for (int x = x0; x <= x1; x++)
                for (int z = z0; z <= z1; z++)
                {
                    if (!cells.TryGetValue(Key(x, z), out var list)) continue;
                    foreach (var s in list)
                    {
                        Vector3 q = Closest(s.A, s.B, p);
                        float d = new Vector2(q.X - p.X, q.Z - p.Z).Length();
                        if (d <= radius && MathF.Abs(q.Y - p.Y) <= height) found(s.Item, d, s.B - s.A);
                    }
                }
        }

        private static Vector3 Closest(Vector3 a, Vector3 b, Vector3 p)
        {
            Vector2 ab = new(b.X - a.X, b.Z - a.Z), ap = new(p.X - a.X, p.Z - a.Z);
            float len2 = ab.LengthSquared();
            float t = len2 < 1e-6f ? 0f : Math.Clamp(Vector2.Dot(ap, ab) / len2, 0f, 1f);
            return Vector3.Lerp(a, b, t);
        }
    }

    public static RuleResult Classify(LaneGrid grid, Vector3 truck, Vector3 forward, IReadOnlyList<(short Id, Vector3 Pos)> vehicles, RuleParams p)
    {
        var r = new RuleResult();
        var items = grid.Items;
        Vector2 fwd = new(forward.X, forward.Z);
        fwd = fwd.LengthSquared() > 1e-6f ? Vector2.Normalize(fwd) : Vector2.Zero;

        // 1. The pieces the truck is on: a lane within SeedM running its way (either direction: both sides of a road are one piece).
        var seeds = new HashSet<int>();
        var anyNear = new HashSet<int>();
        grid.Near(truck, p.SeedM, p.HeightM, (item, d, dir) =>
        {
            anyNear.Add(item);
            Vector2 sd = new(dir.X, dir.Z);
            if (sd.LengthSquared() > 1e-6f && MathF.Abs(Vector2.Dot(Vector2.Normalize(sd), fwd)) > 0.5f) seeds.Add(item);
        });
        if (seeds.Count == 0) seeds = anyNear; // turning in a junction, or standing across a lane
        r.Seeds = seeds.Count;
        if (seeds.Count == 0) { r.Why = "the truck is on no mapped lane"; return r; }

        // 2. Road distance to every map node within the budget (Dijkstra). The seed pieces' own nodes start at their straight distance.
        float budget = p.BudgetM;
        var nodeItems = new Dictionary<ulong, List<int>>();
        var nodePos = new Dictionary<ulong, Vector3>();
        for (int i = 0; i < items.Count; i++)
            for (int k = 0; k < items[i].Nodes.Length && k < items[i].NodePos.Length; k++)
            {
                ulong n = items[i].Nodes[k];
                if (!nodeItems.TryGetValue(n, out var l)) nodeItems[n] = l = new();
                l.Add(i);
                nodePos[n] = items[i].NodePos[k];
            }
        var cost = new Dictionary<ulong, float>();
        var queue = new PriorityQueue<ulong, float>();
        void Offer(ulong n, float c)
        {
            if (c > budget || (cost.TryGetValue(n, out float old) && old <= c)) return;
            cost[n] = c;
            queue.Enqueue(n, c);
        }
        foreach (int s in seeds)
            for (int k = 0; k < items[s].Nodes.Length && k < items[s].NodePos.Length; k++)
                Offer(items[s].Nodes[k], Vector3.Distance(truck, items[s].NodePos[k]));
        while (queue.TryDequeue(out ulong n, out float c))
        {
            if (cost[n] < c) continue; // an older, longer entry
            if (!nodeItems.TryGetValue(n, out var through)) continue;
            Vector3 at = nodePos[n];
            foreach (int i in through)
            {
                var it = items[i];
                float len = it.Junction ? 0f : LaneLength(it);
                for (int k = 0; k < it.Nodes.Length && k < it.NodePos.Length; k++)
                {
                    if (it.Nodes[k] == n) continue;
                    // a road: its length; a junction: straight across (its ways are short and nearly straight)
                    float step = it.Junction ? Vector3.Distance(at, it.NodePos[k]) : MathF.Max(len, Vector3.Distance(at, it.NodePos[k]));
                    Offer(it.Nodes[k], c + step);
                }
            }
        }
        r.Reached = cost.Count;

        // The road distance from the truck to a point on a piece: through the nearer of its reached nodes (or straight, on a seed piece).
        float RoadTo(int item, Vector3 at)
        {
            if (seeds.Contains(item)) return Vector3.Distance(truck, at);
            var it = items[item];
            float best = float.PositiveInfinity;
            for (int k = 0; k < it.Nodes.Length && k < it.NodePos.Length; k++)
                if (cost.TryGetValue(it.Nodes[k], out float c)) best = MathF.Min(best, c + Vector3.Distance(it.NodePos[k], at));
            return best;
        }
        bool ConnectedAt(int item, Vector3 at, float straight) => RoadTo(item, at) <= straight * p.Detour + p.DetourExtraM;

        // 3. Each vehicle.
        foreach (var (id, pos) in vehicles)
        {
            float straight = Vector3.Distance(truck, pos);
            if (straight <= p.NearM) { r.Verdicts[id] = Verdict.Near; continue; }
            if (straight > p.JudgeM) { r.Verdicts[id] = Verdict.Far; continue; }
            var under = new Dictionary<int, (float D, Vector3 Dir)>();
            grid.Near(pos, p.LaneM, p.HeightM, (item, d, dir) =>
            {
                if (!under.TryGetValue(item, out var old) || d < old.D) under[item] = (d, dir);
            });
            if (under.Count == 0) { r.Verdicts[id] = Verdict.OffMap; continue; }
            if (under.Keys.Any(item => ConnectedAt(item, pos, straight))) { r.Verdicts[id] = Verdict.Connected; continue; }

            // the other carriageway (or any road alongside): a lane of a connected piece within BesideM, running the same way (either direction)
            var (_, ownDir) = under.Values.MinBy(u => u.D);
            Vector2 od = new(ownDir.X, ownDir.Z);
            od = od.LengthSquared() > 1e-6f ? Vector2.Normalize(od) : Vector2.Zero;
            bool beside = false;
            if (od != Vector2.Zero)
                grid.Near(pos, p.BesideM, p.HeightM, (item, d, dir) =>
                {
                    if (beside || under.ContainsKey(item)) return;
                    Vector2 sd = new(dir.X, dir.Z);
                    if (sd.LengthSquared() < 1e-6f || MathF.Abs(Vector2.Dot(Vector2.Normalize(sd), od)) < 0.85f) return;
                    if (ConnectedAt(item, pos, straight)) beside = true;
                });
            r.Verdicts[id] = beside ? Verdict.Beside : Verdict.Unconnected;
        }
        r.Ready = true;
        return r;
    }

    private static float LaneLength(RoadItem it)
    {
        float best = 0f;
        foreach (var lane in it.Lanes)
        {
            float len = 0f;
            for (int k = 0; k + 1 < lane.Length; k++) len += Vector3.Distance(lane[k], lane[k + 1]);
            best = MathF.Max(best, len);
        }
        return best;
    }
}

/// <summary>
///  Hysteresis per vehicle, so the boundary cases do not blink: a vehicle loses its box only after ConfirmCount unconnected
///  verdicts in a row, and only once it has had none other for KeepMs. One verdict of any other kind gives the box back at once.
/// </summary>
public sealed class SkipTracker
{
    public int ConfirmCount = 3;
    public long KeepMs = 1000;
    public long ForgetMs = 5000;

    private sealed class State { public int Bad; public long LastGood; public long LastSeen; }
    private readonly Dictionary<short, State> states = new();

    public void Clear() => states.Clear();

    /// <summary>Feeds one decision round; returns the ids to leave out, sorted.</summary>
    public List<short> Update(IReadOnlyDictionary<short, Verdict> verdicts, long nowMs)
    {
        foreach (var (id, v) in verdicts)
        {
            if (v == Verdict.Far) continue; // not judged: neither for nor against (and not in the list: the game plugin draws nothing that far)
            if (!states.TryGetValue(id, out var s)) states[id] = s = new State { LastGood = nowMs };
            s.LastSeen = nowMs;
            if (v == Verdict.Unconnected) s.Bad++;
            else { s.Bad = 0; s.LastGood = nowMs; }
        }
        foreach (var gone in states.Where(kv => nowMs - kv.Value.LastSeen > ForgetMs).Select(kv => kv.Key).ToList()) states.Remove(gone);
        return states.Where(kv => kv.Value.LastSeen == nowMs && kv.Value.Bad >= ConfirmCount && nowMs - kv.Value.LastGood >= KeepMs)
                     .Select(kv => kv.Key).OrderBy(id => id).ToList();
    }
}
